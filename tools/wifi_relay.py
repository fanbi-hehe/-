#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""wifi_relay.py - 把车的 WiFi 数据流转给逐飞助手，同时把文本日志 / 示波器 / 图像落盘。

    car --TCP--> this script :8081 --TCP--> Seekfree Assistant :8080

为什么要中转：WiFi 模块只有一个 socket（驱动里没有 socket id），而逐飞助手的
协议只有 图像/边界/矩形/示波器/调参 五类包，没有"文本"包。所以文本必须在到达
助手之前被截下来，办法就是在 PC 上插一个 TCP 中转。

车端在 TCP 流里混入自己的文本包（见 code/link_wifi.c）：

    0x30 | sum | len_lo | len_hi | payload[len]     sum = len_lo+len_hi+payload

本脚本按包长精确解析整条流，只把 0x30 包剥下来写日志，其余字节原样转发，图像路径
不受任何影响。助手协议所有包的帧头都是 0xAA，第一字节不是 0xAA 就一定是我们的
文本包，因此不会误判。

落盘（默认 logs/，相对本脚本运行时的工作目录）：
    logs/serial_YYYYmmdd_HHMMSS.log   车端 printf 文本，每行前缀 PC 毫米时间
                                      T,<车ms>,<drop>           1 Hz 心跳
                                      RSET,ms,new,old,rings,fr  相位切换
                                      R,ms,ph,rings,fr,...      环内每 4 帧
                                      RCLR,ms,ph,rings          环岛结束
    logs/osc_YYYYmmdd_HHMMSS.csv      示波器 16 通道，50 Hz：pc_ms,car_ms,drop,ch0..ch15
    frames/<车连接时间>_<序号>/       图像落成 PGM/PPM（车上真实帧，无编码无叠加；**默认开**）

用法：先打开逐飞助手并启动 TCP 服务(8080)，再运行本脚本，最后给车上电。

    python tools/wifi_relay.py                       # 默认写 logs/ + frames/，带帧
    python tools/wifi_relay.py --no-frames           # 不要图像
    python tools/wifi_relay.py --pgm-every 2         # 每 2 帧存 1 张（省一半磁盘）
    python tools/wifi_relay.py --port 8081 --assistant 127.0.0.1:8080
    python tools/wifi_relay.py --selftest            # 不连硬件，自检解析与落盘

注意：车只在初始化时连一次 socket。顺序反了（先上电车、后起中继），车会直连
8080，图传正常但没有文本/CSV 通道，必须复位重来。
"""

import argparse
import os
import socket
import struct
import sys
import threading
import time

try:                                  # 车端日志里有中文(GBK)，解不出来的字节会被替换成
    sys.stdout.reconfigure(errors="replace")   # U+FFFD，在 cp936 控制台上 print 会抛异常，
except Exception:                     # 直接把中继打死。这里统一降级成可替换。
    pass

SEND_HEAD = 0xAA          # 单片机 -> 上位机 的帧头
TEXT_HEAD = 0x30          # 我们自己的文本包

CMD_CCD = 0x01
CMD_CAMERA = 0x02
CMD_BOUNDARY = 0x03
CMD_RECTANGULAR = 0x04
CMD_OSCILLOSCOPE = 0x10

OSC_CH_MAX = 16


def header_size(cmd):
    """各包的固定头部字节数（结构体里全是 uint8，没有对齐填充）。"""
    return {
        CMD_CCD: 12,           # head sum cmd channel_index len[2] color[2] max[2] data_type reserve
        CMD_CAMERA: 12,        # head sum cmd type w[2] h[2] data_type reserve[3]
        CMD_BOUNDARY: 8,       # head sum cmd data_type len[2] color[2]
        CMD_RECTANGULAR: 14,   # head sum cmd reserve x[2] y[2] w[2] h[2] color[2]
        CMD_OSCILLOSCOPE: 8,   # head sum cmd channel_max data_type reserve[3]
    }.get(cmd)


def u16(buf, off):
    return buf[off] | (buf[off + 1] << 8)


def packet_len(buf):
    """返回整包长度；数据不够返回 None；认不出返回 -1。"""
    if len(buf) < 3:
        return None
    cmd = buf[2]
    hdr = header_size(cmd)
    if hdr is None:
        return -1
    if len(buf) < hdr:
        return None
    if cmd == CMD_CAMERA:
        w, h = u16(buf, 4), u16(buf, 6)
        ctype = buf[3]
        data = w * h
        if ctype == 0x03:       # RGB565
            data *= 2
        elif ctype == 0x01:     # BINARY（按位打包）
            data = (data + 7) // 8
    elif cmd == CMD_BOUNDARY:
        data = u16(buf, 4) * ((1 if buf[3] == 0x00 else 2) * 2)   # data_type 0=uint8, 1/2=uint16
    elif cmd == CMD_OSCILLOSCOPE:
        data = buf[3] * 4       # 每通道一个 float
    elif cmd == CMD_CCD:
        data = u16(buf, 4) * (2 if buf[10] == 0x01 else 1)        # 8/10/12bit 都是一个字节一个字
    else:
        data = 0
    return hdr + data


def packet_ok(buf, total):
    """和校验。

    逐飞库的规则：check_sum = 0xAA + sum(cmd .. config 末尾)；
    但虚拟示波器例外——seekfree_assistant_oscilloscope_send() 把 16 通道的
    float 数据也算进了校验（seekfree_assistant.c:437-443）。旧版这里只校验头，
    结果每个示波器包都被判坏，中继每秒 50 次退回逐字节扫描。
    """
    cmd = buf[2]
    hdr = header_size(cmd)
    s = SEND_HEAD
    for b in buf[2:hdr]:
        s = (s + b) & 0xFF
    if cmd == CMD_OSCILLOSCOPE:
        for b in buf[hdr:total]:
            s = (s + b) & 0xFF
    return s == buf[1]


def text_sum_ok(buf, total):
    s = 0
    for b in buf[2:total]:
        s = (s + b) & 0xFF
    return s == buf[1]


def _stamp_ms():
    t = time.time()
    return time.strftime("%H:%M:%S", time.localtime(t)) + ".%03d" % int((t % 1.0) * 1000)


class Logger:
    """车端文本 -> logs/serial_*.log，顺便从 T 心跳里取出车侧毫秒时钟和丢字节数。"""

    def __init__(self, logdir):
        os.makedirs(logdir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(logdir, "serial_%s.log" % stamp)
        self.fh = open(self.path, "w", encoding="utf-8", newline="\n")
        self.pending = bytearray()
        self.lock = threading.Lock()
        self.lines = 0
        self.car_ms = 0
        self.car_drop = 0
        self.car_hb = 0
        self.note("=== wifi_relay session %s ===" % time.strftime("%Y-%m-%d %H:%M:%S"))

    def note(self, text):
        with self.lock:
            self.fh.write("[%s] %s\n" % (_stamp_ms(), text))
            self.fh.flush()

    def _track_car(self, line):
        if line.startswith("T,"):
            f = line.split(",")
            try:
                if len(f) >= 2:
                    self.car_ms = int(f[1])
                if len(f) >= 3:
                    self.car_drop = int(f[2])
            except ValueError:
                return
            self.car_hb += 1

    def feed(self, data):
        now = _stamp_ms()
        self.pending.extend(data)
        while True:
            for sep in (b"\r\n", b"\n"):
                pos = self.pending.find(sep)
                if pos >= 0:
                    raw = bytes(self.pending[:pos])
                    del self.pending[: pos + len(sep)]
                    break
            else:
                if len(self.pending) > 8192:          # 半行太长，先吐出来
                    raw = bytes(self.pending[:8192])
                    del self.pending[:8192]
                else:
                    return
            line = raw.decode("gbk", errors="replace").rstrip("\r")
            if not line:
                continue
            self._track_car(line)
            with self.lock:
                self.fh.write("[%s] %s\n" % (now, line))
                self.fh.flush()
            self.lines += 1
            print("[%s] %s" % (now, line), flush=True)

    def close(self):
        with self.lock:
            self.fh.write("=== closed %s, %d lines, %d heartbeats, car_drop=%d ===\n"
                          % (time.strftime("%Y-%m-%d %H:%M:%S"), self.lines,
                             self.car_hb, self.car_drop))
            self.fh.close()


class DataLogger:
    """示波器 16 通道 -> CSV；图像 -> PGM/PPM（可选）。

    只在 car->assistant 线程里调用，所以不用加锁。
    """

    def __init__(self, logdir, pgm_dir=None, pgm_every=1, csv_enabled=True):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.csv_enabled = csv_enabled
        self.path = None
        self.fh = None
        if csv_enabled:
            os.makedirs(logdir, exist_ok=True)
            self.path = os.path.join(logdir, "osc_%s.csv" % stamp)
            self.fh = open(self.path, "w", encoding="utf-8", newline="\n")
            self.fh.write("pc_ms,car_ms,drop," +
                          ",".join("ch%d" % i for i in range(OSC_CH_MAX)) + "\n")
        self.rows = 0
        self.pgm_dir = pgm_dir
        self.out_dir = pgm_dir            # 每次车连接再切到 pgm_dir/<时间戳>_<序号>/
        self.session_n = 0
        self.pgm_every = max(1, int(pgm_every))
        self.img_seen = 0
        self.img_saved = 0
        if pgm_dir:
            os.makedirs(pgm_dir, exist_ok=True)

    def new_session(self):
        """一次车连接 = 一个子目录，跑一趟的数据不会和上一趟混在一起。"""
        if not self.pgm_dir:
            return None
        self.session_n += 1
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.out_dir = os.path.join(self.pgm_dir, "%s_%02d" % (stamp, self.session_n))
        os.makedirs(self.out_dir, exist_ok=True)
        return self.out_dir

    def osc(self, buf, total, log):
        """0x10 示波器包：8 字节头 + channel_max * float32(小端)。"""
        if not self.csv_enabled:
            return
        ch = buf[3]
        if ch <= 0 or ch > OSC_CH_MAX:
            return
        if len(buf) < 8 + ch * 4:
            return
        vals = struct.unpack("<%df" % ch, bytes(buf[8:8 + ch * 4]))
        self.fh.write("%d,%d,%d," % (int(time.time() * 1000), log.car_ms, log.car_drop))
        self.fh.write(",".join("%.3f" % v for v in vals))
        self.fh.write("\n")
        self.rows += 1
        if (self.rows % 500) == 0:
            self.fh.flush()

    def image(self, buf, total):
        """0x02 图像包：12 字节头 + 灰度/RGB565/二值数据。"""
        if not self.out_dir:
            return
        w, h = u16(buf, 4), u16(buf, 6)
        ctype = buf[3]
        if w <= 0 or h <= 0 or w > 1024 or h > 1024:
            return
        self.img_seen += 1
        if (self.img_seen % self.pgm_every) != 0:
            return
        payload = bytes(buf[12:total])
        ext = ".ppm" if ctype == 0x03 else ".pgm"
        path = os.path.join(self.out_dir, "%06d_%d%s"
                            % (self.img_seen, int(time.time() * 1000), ext))
        try:
            if ctype == 0x03:                     # RGB565
                need = w * h * 2
                if len(payload) < need:
                    return
                rgb = bytearray(w * h * 3)
                for i in range(w * h):
                    v = payload[2 * i] | (payload[2 * i + 1] << 8)
                    r, g, b = (v >> 11) & 0x1F, (v >> 5) & 0x3F, v & 0x1F
                    j = 3 * i
                    rgb[j] = (r << 3) | (r >> 2)
                    rgb[j + 1] = (g << 2) | (g >> 4)
                    rgb[j + 2] = (b << 3) | (b >> 2)
                with open(path, "wb") as fh:
                    fh.write(b"P6\n%d %d\n255\n" % (w, h))
                    fh.write(rgb)
            elif ctype == 0x01:                   # 二值，按位打包
                need = (w * h + 7) // 8
                if len(payload) < need:
                    return
                out = bytearray(w * h)
                for i in range(w * h):
                    out[i] = 255 if (payload[i >> 3] >> (7 - (i & 7))) & 1 else 0
                with open(path, "wb") as fh:
                    fh.write(b"P5\n%d %d\n255\n" % (w, h))
                    fh.write(out)
            else:                                 # 8bit 灰度
                if len(payload) < w * h:
                    return
                with open(path, "wb") as fh:
                    fh.write(b"P5\n%d %d\n255\n" % (w, h))
                    fh.write(payload[:w * h])
        except OSError as exc:
            print("image dump: %s" % exc, file=sys.stderr)
            return
        self.img_saved += 1

    def close(self):
        if self.fh is not None:
            self.fh.flush()
            self.fh.close()


class StreamParser:
    """把车->助手方向的 TCP 字节流拆成 0x30 文本包 + 逐飞助手包。"""

    def __init__(self, log, data, stats):
        self.buf = bytearray()
        self.log = log
        self.data = data
        self.stats = stats

    def feed(self, chunk):
        """吃进一段字节，返回要原样转发给助手的字节。"""
        out = bytearray()
        buf = self.buf
        buf.extend(chunk)
        while buf:
            head = buf[0]
            if head == TEXT_HEAD:
                if len(buf) < 4:
                    break
                total = 4 + u16(buf, 2)
                if len(buf) < total:
                    break
                if text_sum_ok(buf, total):
                    self.log.feed(bytes(buf[4:total]))
                    self.stats["text"] += 1
                else:                              # 校验不过：当数据放过去
                    out.append(buf[0])
                    del buf[0]
                    continue
                del buf[:total]
                continue
            if head != SEND_HEAD:
                out.append(head)                   # 不认识：原样转发，防卡死
                del buf[0]
                continue
            total = packet_len(buf)
            if total is None:
                break
            if total < 0:
                out.append(head)
                del buf[0]
                continue
            if len(buf) < total:
                break
            if not packet_ok(buf, total):
                self.stats["bad"] += 1
                out.append(head)                   # 校验失败：当噪声丢掉一个字节重找
                del buf[0]
                continue
            cmd = buf[2]
            if cmd == CMD_OSCILLOSCOPE:
                self.data.osc(buf, total, self.log)
            elif cmd == CMD_CAMERA:
                self.data.image(buf, total)
            out.extend(buf[:total])
            del buf[:total]
            self.stats["pkt"] += 1
        self.stats["bytes"] = self.stats.get("bytes", 0) + len(out)
        return bytes(out)


class CarLink:
    """当前这一趟车的连接。控制台线程和助手转发线程都会写它，所以要加锁。"""

    def __init__(self):
        self.sock = None
        self.lock = threading.Lock()

    def attach(self, sock):
        with self.lock:
            self.sock = sock

    def detach(self):
        with self.lock:
            self.sock = None

    def send(self, data):
        with self.lock:
            if self.sock is None:
                return False
            self.sock.sendall(data)
            return True


def pump_car_to_assistant(car, assistant, parser, stats):
    try:
        while True:
            chunk = car.recv(65536)
            if not chunk:
                break
            out = parser.feed(chunk)
            if out:
                assistant.sendall(out)
    except OSError as exc:
        print("car->assistant: %s" % exc, file=sys.stderr)
    finally:
        try:
            assistant.shutdown(socket.SHUT_WR)
        except OSError:
            pass


def pump_assistant_to_car(assistant, carlink, log, stats):
    """助手 -> 车。顺带记下助手到底发了什么：如果它的发送框其实不发字节，
    这里会一直是 0，一眼就能看出来。"""
    logged = 0
    try:
        while True:
            chunk = assistant.recv(65536)
            if not chunk:
                break
            stats["down"] += len(chunk)
            carlink.send(chunk)
            if logged < 5:
                logged += 1
                log.note("assistant->car %d B: %s" % (len(chunk), chunk[:32].hex(" ")))
                print("assistant->car %d B: %s" % (len(chunk), chunk[:32].hex(" ")), flush=True)
    except OSError as exc:
        print("assistant->car: %s" % exc, file=sys.stderr)
    finally:
        try:
            assistant.shutdown(socket.SHUT_WR)
        except OSError:
            pass


def pump_console(carlink, log):
    """在这个窗口里直接敲命令：绕开助手，保证字节真的走到车上。"""
    print("relay: 控制台就绪 —— 敲命令回车即发，例如  ?  #  b  w  x  r  s", flush=True)
    for line in sys.stdin:
        s = line.strip()
        if not s:
            continue
        data = s.encode("ascii", "ignore")
        if not data:
            continue
        ok = carlink.send(data)
        if ok:
            print(">> %s" % s, flush=True)
            log.note("console->car: %s" % s)
        else:
            print(">> %s   (车还没连上，没发出去)" % s, flush=True)


def connect_assistant(host, port, timeout=10.0):
    """连助手，最多等 timeout 秒。助手晚开几秒也还能接上，别把车的连接弄断。"""
    deadline = time.time() + timeout
    last = None
    while True:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.connect((host, port))
            return s, None
        except OSError as exc:
            last = exc
            s.close()
            if time.time() >= deadline:
                return None, last
            time.sleep(0.5)


# ================================ 自检 ================================

def _selftest_packets():
    """造一条和车上完全一致的包序列：文本、示波器、图像。"""
    def text_pkt(payload):
        body = payload.encode("gbk")
        s = (len(body) & 0xFF) + ((len(body) >> 8) & 0xFF)
        for b in body:
            s = (s + b) & 0xFF
        return bytes((TEXT_HEAD, s, len(body) & 0xFF, (len(body) >> 8) & 0xFF)) + body

    def asst_pkt(cmd, header, payload=b""):
        config = bytes((cmd,)) + bytes(header)
        s = SEND_HEAD
        for b in config:
            s = (s + b) & 0xFF
        if cmd == CMD_OSCILLOSCOPE:
            for b in payload:
                s = (s + b) & 0xFF
        return bytes((SEND_HEAD, s)) + config + payload

    w, h = 188, 120
    osc_vals = (1.5, -12.0, 100.0, 0.0, 59.0, 3.0, 1.0, 20.0, 5.0, 24.0, 7.0,
                0.0, 0.0, 12.0, 3.0, 20.0)
    osc_hdr = bytes((OSC_CH_MAX, 0x00, 0, 0, 0))
    osc_pkt = asst_pkt(CMD_OSCILLOSCOPE, osc_hdr, struct.pack("<16f", *osc_vals))
    cam_hdr = bytes((0x02, w & 0xFF, w >> 8, h & 0xFF, h >> 8, 0x01, 0, 0, 0))
    cam_pkt = asst_pkt(CMD_CAMERA, cam_hdr, bytes([10] * (w * h)))
    text_blob = (text_pkt("T,123456,7\r\n") +
                 text_pkt("R,123500,3,1,12,86,3,1,0,0,18,40,90,100,24,7\r\n"))
    return text_blob + osc_pkt + cam_pkt, osc_pkt + cam_pkt


def selftest(pgm_dir=None):
    import tempfile
    tmp = tempfile.mkdtemp(prefix="relay_selftest_")
    log = Logger(tmp)
    data = DataLogger(tmp, pgm_dir, 1)
    stats = {"pkt": 0, "text": 0, "down": 0, "bad": 0}
    parser = StreamParser(log, data, stats)
    stream, expect = _selftest_packets()

    got = bytearray()
    for i in range(0, len(stream), 7):           # 故意切成 7 字节一段，测跨段重组
        got.extend(parser.feed(stream[i:i + 7]))

    fails = []
    if bytes(got) != expect:
        fails.append("forwarded %d B, expected %d B (mismatch)" % (len(got), len(expect)))
    if stats["bad"] != 0:
        fails.append("bad packets = %d (osc checksum broken?)" % stats["bad"])
    if stats["pkt"] != 2 or stats["text"] != 2:
        fails.append("pkt=%d text=%d" % (stats["pkt"], stats["text"]))
    if log.car_ms != 123456 or log.car_drop != 7:
        fails.append("car_ms=%d car_drop=%d" % (log.car_ms, log.car_drop))
    if log.lines != 2:
        fails.append("log lines = %d" % log.lines)
    if data.rows != 1:
        fails.append("osc rows = %d" % data.rows)
    if data.fh is not None:
        data.fh.flush()
        osc_rows = open(data.path, encoding="utf-8").read().splitlines()
        if len(osc_rows) != 2 or not osc_rows[1].startswith("%d,123456,7,1.500,-12.000"
                                                            % (int(osc_rows[1].split(",")[0]))):
            fails.append("osc csv row = %r" % (osc_rows[1] if len(osc_rows) > 1 else None))
    if pgm_dir:
        files = [f for f in os.listdir(pgm_dir) if f.endswith(".pgm")]
        if len(files) != 1:
            fails.append("pgm files = %d" % len(files))
        else:
            blob = open(os.path.join(pgm_dir, files[0]), "rb").read()
            if not blob.startswith(b"P5\n188 120\n"):
                fails.append("pgm header = %r" % blob[:16])
            if len(blob) != len(b"P5\n188 120\n255\n") + 188 * 120:
                fails.append("pgm size = %d" % len(blob))
    log.close()
    data.close()

    if fails:
        print("SELFTEST FAIL")
        for f in fails:
            print("  - " + f)
        print("  files in %s" % tmp)
        return 1
    print("SELFTEST OK  (log=%s, osc=%s%s)"
          % (os.path.basename(log.path), os.path.basename(data.path),
             ", pgm=%s" % pgm_dir if pgm_dir else ""))
    print("artifacts kept in %s" % tmp)
    return 0


# ================================ main ================================

def main():
    ap = argparse.ArgumentParser(description="car wifi <-> Seekfree Assistant relay + log/CSV dump")
    ap.add_argument("--bind", default="0.0.0.0", help="listen address (default 0.0.0.0)")
    ap.add_argument("--port", type=int, default=8081, help="listen port the car connects to (default 8081)")
    ap.add_argument("--assistant", default="127.0.0.1:8080", help="Assistant host:port (default 127.0.0.1:8080)")
    ap.add_argument("--logdir", default="logs", help="log/CSV directory (default ./logs)")
    ap.add_argument("--pgm", default="frames", metavar="DIR",
                    help="dump camera frames as PGM/PPM into DIR, per car-session subfolder (default frames/)")
    ap.add_argument("--no-frames", action="store_true", help="do not dump camera frames")
    ap.add_argument("--pgm-every", type=int, default=1, metavar="N", help="save 1 of every N frames (default 1)")
    ap.add_argument("--no-csv", action="store_true", help="do not write the oscilloscope CSV")
    ap.add_argument("--selftest", action="store_true", help="parse built-in packets, write to a temp dir, exit")
    args = ap.parse_args()

    if args.selftest:
        import tempfile
        return selftest(tempfile.mkdtemp(prefix="relay_selftest_pgm_"))

    pgm_dir = None if args.no_frames else args.pgm
    ahost, _, aport = args.assistant.partition(":")
    log = Logger(args.logdir)
    data = DataLogger(args.logdir, pgm_dir, args.pgm_every, not args.no_csv)
    print("relay: log -> %s" % log.path)
    if data.path:
        print("relay: osc -> %s (50 Hz, 16 ch)" % data.path)
    if pgm_dir:
        every = max(1, args.pgm_every)
        print("relay: frames -> %s\\<车连接时间>_<序号>\\ (every %d, ~%.0f MB/min)"
              % (pgm_dir, every, 17.0 / every))
        print("relay:        不想要图就加 --no-frames")
    print("relay: waiting for the car on %s:%d, forwarding to %s:%s"
          % (args.bind, args.port, ahost, aport or "8080"))

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.bind, args.port))
    srv.listen(1)
    carlink = CarLink()
    threading.Thread(target=pump_console, args=(carlink, log), daemon=True).start()

    try:
        while True:
            car, addr = srv.accept()
            car.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print("relay: car connected from %s:%d" % addr)
            log.note("car connected from %s:%d" % addr)

            assistant, err = connect_assistant(ahost, int(aport or 8080))
            if assistant is None:
                print("relay: cannot reach Assistant at %s:%s (%s)"
                      % (ahost, aport, err), file=sys.stderr)
                log.note("assistant connect failed: %s" % err)
                car.close()
                continue
            assistant.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            carlink.attach(car)
            print("relay: assistant connected")
            log.note("assistant connected")
            pgm_sess = data.new_session()
            if pgm_sess:
                print("relay: frames -> %s" % pgm_sess)

            stats = {"pkt": 0, "text": 0, "down": 0, "bad": 0, "bytes": 0}
            parser = StreamParser(log, data, stats)
            frames_before = data.img_saved
            sess_t0 = time.time()
            t1 = threading.Thread(target=pump_car_to_assistant,
                                  args=(car, assistant, parser, stats), daemon=True)
            t2 = threading.Thread(target=pump_assistant_to_car,
                                  args=(assistant, carlink, log, stats), daemon=True)
            t1.start()
            t2.start()
            t1.join()
            t2.join()
            carlink.detach()
            for s in (car, assistant):
                try:
                    s.close()
                except OSError:
                    pass
            if data.fh is not None:
                data.fh.flush()
            dur = max(1e-3, time.time() - sess_t0)
            up_kb = stats["bytes"] / 1024.0
            print("relay: session ended (%.1f s, %d packets up, %.0f KB up = %.0f KB/s, "
                  "%d text chunks, %d osc rows, %d frames saved, %d B down, %d bad)"
                  % (dur, stats["pkt"], up_kb, up_kb / dur, stats["text"],
                     data.rows, data.img_saved - frames_before, stats["down"], stats["bad"]))
            log.note("session ended: %.1f s, %d packets up, %.0f KB = %.0f KB/s, "
                     "%d text chunks, %d osc rows, %d frames saved, %d B down, %d bad"
                     % (dur, stats["pkt"], up_kb, up_kb / dur, stats["text"],
                        data.rows, data.img_saved - frames_before, stats["down"], stats["bad"]))
    except KeyboardInterrupt:
        print("\nrelay: stopped")
    finally:
        srv.close()
        log.close()
        data.close()


if __name__ == "__main__":
    sys.exit(main())

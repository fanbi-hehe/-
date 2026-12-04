#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""frame_sheet.py -- 把抓帧目录按时间窗拼成带时间戳的联系表（contact sheet）。

为什么需要
----------
环岛/十字这类元素事件只有 1~3 s（50~150 帧@50fps），而 WiFi 中继默认按 12.5 fps
往 `frames/<会话>_NN/` 落 PGM，一次会话 1000+ 帧。手工一帧帧翻效率极低；这里按
串口日志里的时刻挑一小段，排成一张图，一次读图就能判断"车拐没拐、往哪边拐、岛在
左还是右"。和 `vid_sheet.py` 的区别：那个吃 `avi_frames.py` 解出来的 `f<idx>.png`，
这个直接吃中继的 PGM 抓帧，并且按**墙上时间**选帧、按墙上时间标注。

帧文件命名
----------
    <序号>_<时间戳>.pgm
  * 时间戳 = PC epoch 毫秒（WiFi 中继 dump：`000001_1796390499343.pgm`）
    -> `--from/--to` 用 `HH:MM:SS[.mmm]` 指定，标注也打墙上时间
  * 老会话时间戳 = 车上 system_tick_ms（`000042_60117.pgm`）
    -> 时间戳 <= 1e11 时按"原始毫秒"处理，`--from/--to` 直接给这个数

用法
----
    # 按墙上时间取 10 s，每 0.33 s 一帧，4 列 3 倍放大
    python tools/frame_sheet.py ../../frames/20261204_212139_01 ^
        --from 21:22:16 --to 21:22:26 --step 0.33 --cols 4 --scale 3 --out ../../logs/m21_right.png

    # 车上 tick 时间戳的会话
    python tools/frame_sheet.py <dir> --from 60100 --to 60600 --step 80 --out x.png

    # 指定序号
    python tools/frame_sheet.py <dir> --frames 12,13,14 --out x.png
"""
import argparse
import datetime
import glob
import os
import re
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:  # pragma: no cover
    raise SystemExit("需要 Pillow（DSH 运行时的 python 自带）")

NAME_RE = re.compile(r"^(\d+)_(\d+)\.(pgm|png|PNG|PGM)$")
LABEL_H = 14
EPOCH_MIN = 100000000000  # 1e11 ms ≈ 1973 年，比这大就当 epoch 毫秒


def load_gray(path):
    """读 PGM(P5) / PNG，返回 PIL 'L' 图。"""
    if path.lower().endswith(".pgm"):
        with open(path, "rb") as f:
            data = f.read()
        parts = data.split(b"\n", 3)
        if len(parts) < 4 or parts[0].strip() != b"P5":
            raise SystemExit("不是 P5 PGM: %s" % path)
        w, h = map(int, parts[1].split())
        px = parts[3][:w * h]
        return Image.frombytes("L", (w, h), px)
    return Image.open(path).convert("L")


def scan(folder, exts=(".pgm", ".png")):
    """返回 [(idx, stamp, path)]，按文件名第一组数字排序。"""
    out = []
    for name in os.listdir(folder):
        if not name.lower().endswith(exts):
            continue
        m = NAME_RE.match(name)
        if m:
            out.append((int(m.group(1)), int(m.group(2)), os.path.join(folder, name)))
            continue
        nums = re.findall(r"\d+", name)
        if nums:
            out.append((int(nums[0]), int(nums[-1]), os.path.join(folder, name)))
    if not out:
        raise SystemExit("目录里没有帧: %s" % folder)
    out.sort(key=lambda t: t[0])
    return out


def is_epoch(stamps):
    return max(stamps) > EPOCH_MIN


def parse_time_to_ms(text, base_date):
    """'21:22:16' / '21:22:16.500' -> epoch ms（用 base_date 的年月日）。"""
    hh, mm, ss = text.split(":")
    sec = float(ss)
    dt = datetime.datetime(base_date.year, base_date.month, base_date.day,
                           int(hh), int(mm), int(sec),
                           int(round((sec - int(sec)) * 1e6)))
    return int(dt.timestamp() * 1000)


def fmt_stamp(stamp, epoch):
    if epoch:
        dt = datetime.datetime.fromtimestamp(stamp / 1000.0)
        return dt.strftime("%H:%M:%S.") + "%03d" % (stamp % 1000)
    return "%dms" % stamp


def pick_window(frames, t_from, t_to, step):
    """在 [t_from, t_to] 上每 step 取最接近的一帧（去重）。"""
    picks, seen = [], set()
    t = t_from
    while t <= t_to + 1e-9:
        best = min(frames, key=lambda f: abs(f[1] - t))
        if best[0] not in seen:
            seen.add(best[0])
            picks.append(best)
        t += step
    return picks


def build(frames, out, cols, scale, epoch):
    ims = [load_gray(p) for _, _, p in frames]
    w, h = ims[0].size
    cw, ch = w * scale, h * scale
    rows = (len(ims) + cols - 1) // cols
    canvas = Image.new("RGB", (cols * cw, rows * (ch + LABEL_H)), (0, 0, 0))
    draw = ImageDraw.Draw(canvas)
    try:
        font = ImageFont.truetype("C:/Windows/Fonts/consola.ttf", 12)
    except Exception:
        font = ImageFont.load_default()
    for k, ((idx, stamp, _), im) in enumerate(zip(frames, ims)):
        r, c = divmod(k, cols)
        x, y = c * cw, r * (ch + LABEL_H)
        canvas.paste(im.convert("RGB").resize((cw, ch), Image.NEAREST), (x, y + LABEL_H))
        draw.text((x + 2, y), "#%d %s" % (idx, fmt_stamp(stamp, epoch)),
                  fill=(0, 255, 0), font=font)
    canvas.save(out)
    print("saved %s  %dx%d  %d frames  %s .. %s"
          % (out, canvas.width, canvas.height, len(frames),
             fmt_stamp(frames[0][1], epoch), fmt_stamp(frames[-1][1], epoch)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--from", dest="t_from", help="HH:MM:SS[.mmm]（epoch 时间戳）或原始毫秒")
    ap.add_argument("--to", dest="t_to")
    ap.add_argument("--step", type=float, default=0.3,
                    help="epoch 时是秒；原始毫秒时是毫秒（默认 0.3s）")
    ap.add_argument("--frames", help="逗号分隔的帧序号，给了就忽略 --from/--to")
    ap.add_argument("--cols", type=int, default=4)
    ap.add_argument("--scale", type=int, default=2)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    frames = scan(a.folder)
    epoch = is_epoch([s for _, s, _ in frames])

    if a.frames:
        want = {int(x) for x in a.frames.replace(" ", "").split(",") if x}
        picks = [f for f in frames if f[0] in want]
        if not picks:
            raise SystemExit("--frames 里没有匹配的序号")
    else:
        if a.t_from is None or a.t_to is None:
            raise SystemExit("需要 --from/--to，或改用 --frames")
        if epoch:
            base = datetime.datetime.fromtimestamp(frames[0][1] / 1000.0)
            t_from, t_to = parse_time_to_ms(a.t_from, base), parse_time_to_ms(a.t_to, base)
            step_ms = a.step * 1000.0
        else:
            t_from, t_to = float(a.t_from), float(a.t_to)
            step_ms = a.step
        picks = pick_window(frames, t_from, t_to, step_ms)
        if not picks:
            raise SystemExit("时间窗里没有帧（检查 --from/--to 与时戳口径）")

    os.makedirs(os.path.dirname(os.path.abspath(a.out)) or ".", exist_ok=True)
    build(picks, a.out, a.cols, a.scale, epoch)
    return 0


if __name__ == "__main__":
    sys.exit(main())

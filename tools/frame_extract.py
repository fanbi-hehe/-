#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""frame_extract.py —— 把 DSH 串口转录里的原始帧全部解出来。

固件 `4`（仅 IDLE）发送：`FRAME <w> <h> <tick>\\r\\n` + w*h 字节 + `\\r\\nSUM <8hex>\\r\\nEND\\r\\n`
DSH 串口面板把收到的字节原样写进 `%TEMP%\\dsh-serial\\COM4_*.log`（二进制安全），
本工具从这些日志里扫出所有**完整且校验通过**的帧，落成 .pgm，并给出几何概览。

用法：
  python tools/frame_extract.py                       # 默认扫 %TEMP%\\dsh-serial
  python tools/frame_extract.py --out data/xxx/frames
  python tools/frame_extract.py --logdir <dir> --out <dir> --render
"""
import argparse
import glob
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

HDR = re.compile(rb"FRAME (\d+) (\d+) (\d+)\r\n")
SUM = re.compile(rb"SUM ([0-9A-Fa-f]{8})")


def frames_from(path):
    """产出 (w, h, tick, data, sum_ok, offset)"""
    with open(path, "rb") as fh:
        raw = fh.read()
    for m in HDR.finditer(raw):
        w, h, tick = int(m.group(1)), int(m.group(2)), m.group(3).decode()
        start = m.end()
        n = w * h
        if start + n > len(raw):
            continue
        data = raw[start:start + n]
        tail = raw[start + n:start + n + 48]
        sm = SUM.search(tail)
        ok = False
        if sm:
            expect = int(sm.group(1), 16)
            ok = (sum(data) & 0xFFFFFFFF) == expect
        yield w, h, tick, data, ok, m.start()


def geometry(data, w, h):
    """用 replay_track 的同款观测链算 otsu 与 实测/模型 宽比"""
    try:
        import numpy as np
        import replay_track as rt
    except Exception:
        return None
    img = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
    thr = int(rt.otsu(img)[0])
    prev = None
    prev_mid = w // 2
    ratios = []
    for y in range(h - 1, 9, -1):
        runs = rt.row_runs(img[y], thr)
        pick = None
        if runs:
            for a, b in runs:
                if a <= prev_mid <= b:
                    pick = (a, b)
                    break
            if pick is None and prev is not None:
                best = -1e9
                for a, b in runs:
                    ov = min(b, prev[1]) - max(a, prev[0])
                    if ov > best:
                        best = ov
                        pick = (a, b)
            if pick is None:
                widest = -1
                for a, b in runs:
                    if b - a > widest:
                        widest = b - a
                        pick = (a, b)
        if pick is None:
            continue
        prev = pick
        prev_mid = (pick[0] + pick[1]) // 2
        if 20 <= y <= 100:
            model = 1.390 * (y + 27)
            if model > 0:
                ratios.append((pick[1] - pick[0]) / model)
    if not ratios:
        return thr, 0.0, 0
    return thr, max(ratios), sum(1 for r in ratios if r >= 1.25)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logdir", default=os.path.join(os.environ.get("TEMP", "."), "dsh-serial"))
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                  "..", "data", "20261202_串口帧", "frames"))
    ap.add_argument("--render", action="store_true", help="同时输出 3x PNG（要 Pillow）")
    ap.add_argument("--pattern", default="*.log")
    a = ap.parse_args()

    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)

    seen = {}
    total = bad = 0
    print("%-15s %-22s %6s %5s %7s %7s  %s" % ("tick", "file", "校验", "thr", "ratio峰", "≥125%行", "来源日志"))
    for path in sorted(glob.glob(os.path.join(a.logdir, a.pattern))):
        if path.endswith(".tx.log"):
            continue
        for w, h, tick, data, ok, _ in frames_from(path):
            total += 1
            if not ok:
                bad += 1
                continue
            if tick in seen:
                continue
            seen[tick] = True
            name = "f_%s.pgm" % tick
            dst = os.path.join(out, name)
            with open(dst, "wb") as fh:
                fh.write(("P5\n%d %d\n255\n" % (w, h)).encode("ascii"))
                fh.write(data)
            geo = geometry(data, w, h)
            if geo:
                thr, rmax, nbig = geo
                print("%-15s %-22s %6s %5d %7.2f %7d  %s" % (
                    tick, name, "OK", thr, rmax, nbig, os.path.basename(path)))
            else:
                print("%-15s %-22s %6s     -       -       -  %s" % (
                    tick, name, "OK", os.path.basename(path)))
            if a.render:
                try:
                    from PIL import Image
                    im = Image.open(dst)
                    im.resize((im.width * 3, im.height * 3), Image.NEAREST).save(
                        dst.replace(".pgm", "_3x.png"))
                except Exception:
                    pass
    print("\n共 %d 个 FRAME 头，完整且校验通过 %d 帧，损坏 %d 帧 -> %s" % (total, len(seen), bad, out))


if __name__ == "__main__":
    sys.exit(main())

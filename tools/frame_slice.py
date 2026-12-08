#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""frame_slice.py -- 把一次抓帧会话里某个时间窗的帧，按原顺序硬链接到临时目录。

为什么需要: `tools/csim.py` 只能吃一个 glob（一段连续帧 = 一次状态机运行），
而复盘环岛经常要"只喂 12:53:52~12:54:06 这一窗"。以前每次都在 PowerShell 里手写
硬链接循环 + 算帧号，容易错，也留不下过程。

用法
----
    python tools/frame_slice.py frames/20261208_125248_01 --from 12:53:52 --to 12:54:06
    # 打印目标目录；再把这个目录喂给 csim.py
    python tools/csim.py --frames "<目录>/*.pgm" --csv out.csv
"""
import argparse
import datetime
import glob
import os
import re
import shutil
import sys
import tempfile

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

EPOCH_RE = re.compile(r"_(\d{13})\.pgm$")


def frame_epoch(path):
    m = EPOCH_RE.search(os.path.basename(path))
    return int(m.group(1)) if m else None


def wall_ms(text, day):
    """'HH:MM:SS'(.mmm) -> epoch ms（用抓帧会话当天）"""
    parts = text.split(":")
    sec = float(parts[2])
    t = datetime.datetime(day.year, day.month, day.day,
                          int(parts[0]), int(parts[1]), 0)
    return int(t.timestamp() * 1000) + int(round(sec * 1000.0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--from", dest="t_from", required=True, help="HH:MM:SS[.mmm]")
    ap.add_argument("--to", dest="t_to", required=True, help="HH:MM:SS[.mmm]")
    ap.add_argument("--out", help="输出目录（默认临时目录）")
    a = ap.parse_args()

    files = sorted(glob.glob(os.path.join(a.folder, "*.pgm")))
    files = [f for f in files if frame_epoch(f)]
    if not files:
        print("没有带 epoch 的 pgm: %s" % a.folder)
        return 1
    day = datetime.datetime.fromtimestamp(frame_epoch(files[0]) / 1000.0)
    lo = wall_ms(a.t_from, day)
    hi = wall_ms(a.t_to, day)
    sel = [f for f in files if lo <= frame_epoch(f) <= hi]
    if not sel:
        print("时间窗内没有帧")
        return 1

    out = a.out or tempfile.mkdtemp(prefix="fslice_")
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)
    for i, f in enumerate(sel, 1):
        dst = os.path.join(out, "%05d_%s" % (i, os.path.basename(f)))
        try:
            os.link(f, dst)
        except OSError:
            shutil.copyfile(f, dst)
    print("%d 帧 -> %s" % (len(sel), out))
    return 0


if __name__ == "__main__":
    sys.exit(main())

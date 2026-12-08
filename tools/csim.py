#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""csim.py -- 在 PC 上用 gcc 直接跑固件的 track.c + element_ref.c + element.c。

为什么要有这个：TASKING 不能脱离 ADS 编译（cctc 报 F104），所以以前改一行 C
只能"烧一次 -> 上车看一次现象"。这里把 code/ 里**不依赖外设**的视觉/元素代码
（track.c、element_ref.c、element.c）用桩头文件编成 PC 程序，喂真实录像帧，
逐帧打印 `ring_phase / el_active / base_scale / hold` 等量，上车前先回归。

限制：只覆盖这三个 .c 的纯算法部分；不验证外设、时间基准（每帧按 +20 ms 走，
和真实 50 fps 一致；喂 11 fps 录像时帧间物理时间被"压缩"，毫秒类判据会显得更长）。

用法：
  python tools/csim.py --frames "data/20261203_new/环岛/clean_*.pgm" --csv out.csv
  python tools/csim.py --frames "data/xxx/clean_*.pgm" --frames "data/yyy/clean_*.pgm"
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import tempfile

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

STUB = r"""#ifndef STUB_ZF_COMMON_HEADFILE_H
#define STUB_ZF_COMMON_HEADFILE_H
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
typedef unsigned char  uint8;
typedef unsigned short uint16;
typedef unsigned int   uint32;
typedef unsigned long  uint64;
typedef signed char    int8;
typedef signed short   int16;
typedef signed int     int32;
typedef signed long    int64;
typedef int            sint32;
typedef float          float32;
typedef double         float64;
typedef unsigned char  boolean;
#define MT9V03X_W 188
#define MT9V03X_H 120
#define PWM_DUTY_MAX 10000
extern volatile uint32 system_tick_ms;
extern uint8 mt9v03x_image[120][188];
#endif
"""


def find_gcc():
    for name in ("gcc", "cc", "clang"):
        p = shutil.which(name)
        if p:
            return p
    return None


def build(tmp):
    proj = os.path.join(tmp, "proj")
    for item in ("track.c", "track.h", "element.c", "element.h",
                 "element_ref.c", "element_ref.h"):
        src = os.path.join(PROJ, "code", item)
        dst = os.path.join(proj, "code", item)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        raw = open(src, "rb").read()
        try:
            text = raw.decode("gbk")
        except UnicodeDecodeError:
            text = raw.decode("utf-8", errors="replace")
        open(dst, "w", encoding="utf-8", newline="\n").write(text)
    stub = os.path.join(tmp, "stub")
    os.makedirs(stub, exist_ok=True)
    open(os.path.join(stub, "zf_common_headfile.h"), "w", encoding="ascii").write(STUB)
    # harness 存成 .c.txt：ADS 工程会把项目根下所有 .c 编进固件，
    # 这个 PC 仿真文件绝不能进固件（否则 system_tick_ms / mt9v03x_image 重复定义）
    shutil.copy(os.path.join(PROJ, "tools", "csim_harness.c.txt"),
                os.path.join(proj, "csim_harness.c"))
    exe = os.path.join(tmp, "csim.exe")
    gcc = find_gcc()
    cmd = [gcc, "-std=c99", "-O1", "-I", stub, "-I", proj,
           os.path.join(proj, "code", "track.c"),
           os.path.join(proj, "code", "element_ref.c"),
           os.path.join(proj, "code", "element.c"),
           os.path.join(proj, "csim_harness.c"), "-o", exe]
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode != 0:
        print(r.stdout + r.stderr, file=sys.stderr)
        raise SystemExit("gcc 编译失败")
    return exe


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", action="append", required=True,
                    help="PGM glob，可多次给（每段单独跑）")
    ap.add_argument("--csv", help="把逐帧结果写到这个 CSV（只写最后一段）")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--trace", action="store_true",
                    help="把固件里 printf 的跟踪行（X*/R* 等）原样打出来，串口上看到的就是这些")
    a = ap.parse_args()

    tmp = tempfile.mkdtemp(prefix="csim_")
    try:
        exe = build(tmp)
        for pattern in a.frames:
            files = sorted(glob.glob(pattern))
            if not files:
                print("空: %s" % pattern)
                continue
            lst = os.path.join(tmp, "frames.lst")
            # 用 GBK 写路径，MSVCRT 的 fopen 才认中文目录
            open(lst, "w", encoding="gbk").write("\n".join(os.path.abspath(f) for f in files))
            out = a.csv if (a.csv and pattern == a.frames[-1]) else os.path.join(tmp, "out.csv")
            r = subprocess.run([exe, "@" + lst, out], capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
            if r.returncode != 0:
                print(r.stdout + r.stderr, file=sys.stderr)
                raise SystemExit("csim 运行失败")
            if a.trace:
                for line in r.stdout.splitlines():
                    if line[:1] in ("X", "R"):
                        print("  " + line)

            import csv
            try:
                rows = list(csv.DictReader(open(out, encoding="gbk")))
            except UnicodeDecodeError:
                rows = list(csv.DictReader(open(out, encoding="utf-8", errors="replace")))
            print("\n== %s  (%d 帧)" % (pattern, len(rows)))

            def fno(r):
                import re
                b = os.path.basename(r["frame"])
                m = re.findall(r"\d+", b)
                return int(m[0]) if m else -1

            # 环岛相位变化
            ph = []
            prev = None
            for r in rows:
                v = int(r["ring_ph"])
                if v != prev:
                    ph.append(("f%d" % fno(r), v))
                    prev = v
            print("  环岛相位: %s" % ph[:14])

            # 元素层输出变化
            el = []
            prev = None
            for r in rows:
                k = (int(r["el_act"]), int(r["el_ty"]), int(r["el_base"]), int(r["el_hold"]))
                if k != prev:
                    el.append(("f%d" % fno(r), k))
                    prev = k
            print("  el(act,type,base,hold): %s" % el[:14])

            act = sum(1 for r in rows if int(r["el_act"]))
            print("  元素层激活 %.1f%%  环岛激活 %.1f%%" % (
                100.0 * act / len(rows),
                100.0 * sum(1 for r in rows if int(r["ring_act"])) / len(rows)))
            if out == a.csv:
                print("  -> %s" % a.csv)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

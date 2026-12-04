#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""syntax_check.py -- 在没有 ADS/TASKING 的机器上给 code/*.c 做语法检查.

背景：工程里的 .c/.h 是 GBK，TASKING 独立编译器受许可证限制不能脱离 ADS 运行
（cctc 会报 ctc F104），所以改完固件没法在本机 Build。这里用 msys 的 gcc 做
**只查语法/声明一致性** 的检查（-fsyntax-only，不生成代码）：

  1. 把 code/ 镜像到临时目录，GBK -> UTF-8（gcc 只吃 UTF-8 注释）；
  2. 写一个最小的 zf_common_headfile.h 桩，只提供 track.c/element.c/control.c
     真正用到的类型和宏（uint8/uint16/uint32/int8/int16、MT9V03X_W/H、
     PWM_DUTY_MAX、system_tick_ms）；
  3. 逐个 .c 跑 `gcc -fsyntax-only -I stub -I mirror`，汇总错误。

局限：只查语法与声明，不做链接、不查 TASKING 专有行为；但"改完 C 但编译报错"
这一类来回能省掉。

用法：
  python tools/syntax_check.py              # 默认 code/track.c element.c control.c
  python tools/syntax_check.py code/element.c code/track.c
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

STUB = r"""#ifndef STUB_ZF_COMMON_HEADFILE_H
#define STUB_ZF_COMMON_HEADFILE_H
/* Minimal stand-in for the Seekfree library header, for gcc -fsyntax-only. */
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
#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif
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


def build_mirror(tmp):
    """Copy code/ (and user/ if present) as UTF-8 under tmp/proj."""
    dst_root = os.path.join(tmp, "proj")
    for sub in ("code", "user"):
        src_root = os.path.join(PROJ, sub)
        if not os.path.isdir(src_root):
            continue
        for root, _dirs, files in os.walk(src_root):
            for name in files:
                if not name.lower().endswith((".c", ".h")):
                    continue
                src = os.path.join(root, name)
                rel = os.path.relpath(src, PROJ)
                dst = os.path.join(dst_root, rel)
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
    # some files include the typedef header directly
    open(os.path.join(stub, "zf_common_typedef.h"), "w", encoding="ascii").write(
        '#ifndef STUB_TYPEDEF_H\n#define STUB_TYPEDEF_H\n#include "zf_common_headfile.h"\n#endif\n')
    return dst_root


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*",
                    default=["code/track.c", "code/element.c", "code/control.c"])
    ap.add_argument("--keep", action="store_true", help="keep the temp mirror")
    a = ap.parse_args()

    gcc = find_gcc()
    if not gcc:
        print("没有找到 gcc/clang，无法做语法检查", file=sys.stderr)
        return 2

    tmp = tempfile.mkdtemp(prefix="c_syntax_")
    try:
        root = build_mirror(tmp)
        stub = os.path.join(tmp, "stub")
        bad = 0
        for rel in a.files:
            path = os.path.join(root, rel.replace("/", os.sep))
            if not os.path.isfile(path):
                print("  ? 找不到 %s" % rel)
                bad += 1
                continue
            cmd = [gcc, "-fsyntax-only", "-std=c99", "-Wall",
                   "-I", stub, "-I", root, path]
            r = subprocess.run(cmd, capture_output=True, text=True, errors="replace")
            errs = [ln for ln in (r.stdout + r.stderr).splitlines() if "error:" in ln]
            warns = [ln for ln in (r.stdout + r.stderr).splitlines() if "warning:" in ln]
            if r.returncode == 0:
                print("  OK   %-22s (%d warnings)" % (rel, len(warns)))
                for w in warns[:5]:
                    print("       " + w.strip())
            else:
                bad += 1
                print("  FAIL %-22s (%d errors)" % (rel, len(errs)))
                for e in errs[:12]:
                    print("       " + e.replace(tmp, "<tmp>").strip())
        print("\n%d/%d 个文件语法通过" % (len(a.files) - bad, len(a.files)))
        return 0 if bad == 0 else 1
    finally:
        if not a.keep:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())

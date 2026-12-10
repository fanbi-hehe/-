#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""diff_since_accepted.py -- 对比"用户认可的那版"(c268971) 与当前 HEAD 的基础控制律差异。"""
import io
import re
import subprocess
import sys

BASE = "c268971"      # 2026-12-10 12:40 那版（用户说"这俩挺完美的"）
HEAD = "HEAD"

FILES = ["code/control.c", "code/control.h", "code/track.c", "code/track.h",
         "code/element_ref.c", "code/element_ref.h", "code/element.c", "code/element.h"]


def show(rel):
    r = subprocess.run(["git", "diff", "-U2", "%s..%s" % (BASE, HEAD), "--", rel],
                       capture_output=True)
    t = r.stdout.decode("gbk", errors="replace")
    if not t.strip():
        return
    print("\n########", rel)
    for hunk in re.split(r"(?m)^(@@.*)$", t):
        pass
    cur = None
    for line in t.splitlines():
        if line.startswith("@@"):
            cur = line
            print("  " + line[:110])
        elif line.startswith(("+", "-")) and not line.startswith(("+++", "---")):
            print("     " + line[:120])


def main():
    print("对比 %s(用户认可版, 12:40) -> %s" % (BASE, HEAD))
    for f in FILES:
        show(f)
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""normalize_crlf.py -- 把指定文件统一成 CRLF（这个工程 checkout 出来就是 CRLF）。

只做换行符归一，不动内容。给"被 PC 工具改过、混成 LF"的文档/脚本用，
免得 git diff 里出现整段改写（假改动）。
"""
import os
import sys

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main(paths):
    for rel in paths:
        p = os.path.join(PROJ, rel)
        raw = open(p, "rb").read()
        if raw.startswith(b"\xef\xbb\xbf"):
            bom, body = raw[:3], raw[3:]
        else:
            bom, body = b"", raw
        body = body.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
        new = bom + body.replace(b"\n", b"\r\n")
        if new != raw:
            open(p, "wb").write(new)
            print("CRLF化 %s (%.1f KB)" % (rel, len(new) / 1024.0))
        else:
            print("已是 CRLF %s" % rel)
    return 0


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args:
        args = ["docs/待修改清单.md",
                "docs/环岛与遥测_开发与诊断手册.md",
                "docs/记录/20261208_环岛移植到新基础环.md",
                "tools/csim.py", "tools/csim_harness.c.txt",
                "tools/ring_regress.py", "tools/ring_law_diff.py"]
    sys.exit(main(args))

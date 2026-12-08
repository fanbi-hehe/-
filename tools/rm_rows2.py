# -*- coding: utf-8 -*-
"""rm_rows2.py -- 按行首精确删 (支持 LF / CRLF 混合)"""
import io

CR = "\r\n"

TARGETS = {
    "docs/BASELINE.md": [
        "| 随速基准前瞻 |",
        "| 曲率联动（限速/前瞻/前馈同源） |",
        "| 轮速前馈 LUT |",
        "| 自动前瞻（曲率三档） |",
        "| 曲率联动 | T=1.0 s",
        "| 曲率联动（`9`） |",
    ],
    "docs/调试文档.md": [
        "| `8` | 前馈表开关",
        "| `9` | **曲率联动开关**",
        "| `!` | **曲率自适应前瞻",
        "| `6` | **随速基准前瞻",
    ],
}

for p, pres in TARGETS.items():
    t = io.open(p, encoding="utf-8", newline="").read()
    nl = CR if t.count(CR) else "\n"
    lines = t.split(nl)
    out = []
    for l in lines:
        s = l.lstrip("\n\r")
        if any(s.startswith(pre) for pre in pres):
            print("  [del] %-60s %s" % (s.strip()[:58], p))
            continue
        out.append(l)
    io.open(p, "w", encoding="utf-8", newline="").write(nl.join(out))
print("done")

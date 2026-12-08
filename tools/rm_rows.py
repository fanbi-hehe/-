# -*- coding: utf-8 -*-
"""rm_rows.py -- 删掉已废弃功能的表格行"""
import io

CR = "\r\n"


def rm(path, preds):
    lines = io.open(path, encoding="utf-8", newline="").read().split(CR)
    out = []
    for l in lines:
        if any(p(l) for p in preds):
            print("  [del] %-90s %s" % (l.strip()[:88], path))
            continue
        out.append(l)
    io.open(path, "w", encoding="utf-8", newline="").write(CR.join(out))


rm("docs/调试文档.md", [
    lambda l: l.startswith("| `8` | 前馈表开关"),
    lambda l: l.startswith("| `9` | **曲率联动开关**"),
    lambda l: l.startswith("| `!` | **曲率自适应前瞻"),
    lambda l: l.startswith("| `6` | **随速基准前瞻"),
])

rm("docs/BASELINE.md", [
    lambda l: l.startswith("| 曲率联动（限速/前瞻/前馈同源）"),
    lambda l: l.startswith("| 随速基准前瞻"),
    lambda l: l.startswith("| 轮速前馈 LUT"),
    lambda l: l.startswith("| 自动前瞻（曲率三档）"),
])
print("done")

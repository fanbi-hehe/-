# -*- coding: utf-8 -*-
"""_inv.py -- 代码盘点: 各文件规模、被引用次数(判断死代码)"""
import io
import os
import re
import sys

sys.stdout.reconfigure(encoding="utf-8")

C_FILES = []
for root, _, files in os.walk("code"):
    for f in files:
        if f.endswith((".c", ".h")):
            C_FILES.append(os.path.join(root, f).replace("\\", "/"))
for f in ("user/cpu0_main.c", "user/cpu1_main.c"):
    if os.path.exists(f):
        C_FILES.append(f)

src = {}
for f in C_FILES:
    try:
        src[f] = io.open(f, encoding="gbk", newline="").read()
    except UnicodeDecodeError:
        src[f] = io.open(f, encoding="utf-8", newline="").read()

allt = "\n".join(src.values())

print("=== 文件规模 (行数) ===")
rows = []
for f in sorted(src):
    n = src[f].count("\n") + 1
    rows.append((n, f))
for n, f in sorted(rows, reverse=True):
    print("%6d  %s" % (n, f))
print("%6d  TOTAL" % sum(n for n, _ in rows))

# 顶层函数名
funcs = {}
pat = re.compile(r"^[A-Za-z_][\w \t\*]*\b([A-Za-z_]\w*)\s*\([^;{)]*\)\s*\{", re.M)
for f, t in src.items():
    for m in pat.finditer(t):
        name = m.group(1)
        if name in ("if", "for", "while", "switch", "return", "sizeof"):
            continue
        funcs.setdefault(name, set()).add(f)

print()
print("=== 只在自己文件里出现一次的函数 (可能是死代码) ===")
dead = []
for name, where in sorted(funcs.items()):
    if name.startswith(("static", "ctrl_", "track_", "element_", "link_")):
        pass
    cnt = len(re.findall(r"\b%s\b" % re.escape(name), allt))
    if cnt <= 1 and len(where) == 1:
        dead.append((name, list(where)[0]))
for name, f in dead:
    print("  %-40s %s" % (name, f))
print("  共 %d 个" % len(dead))

print()
print("=== 宏开关 (是否被 #if 用到) ===")
for f, t in sorted(src.items()):
    for m in re.finditer(r"#define\s+(TRACK_\w*ENABLE\w*|CTRL_\w*ENABLE\w*|\w*_ENABLE)\s+\(?([01])\)?", t):
        name, val = m.group(1), m.group(2)
        used = len(re.findall(r"#if[^\n]*\b%s\b" % re.escape(name), allt))
        print("  %-34s = %s   #if 用 %d 处" % (name, val, used))

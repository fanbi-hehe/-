#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""一次性: 把 csim.py / ring_regress.py 里 subprocess 的解码强制成 utf-8。

背景: 仿真 exe 的 printf 中文是 UTF-8 字节, 而 subprocess(text=True) 在 Windows 按
locale(GBK) 解, 会抛 UnicodeDecodeError(在 reader 线程里), 输出就缺行。
"""
import io
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def fix(path, pairs):
    t = io.open(path, encoding="utf-8").read()
    n = 0
    for a, b in pairs:
        n += t.count(a)
        t = t.replace(a, b)
    io.open(path, "w", encoding="utf-8", newline="\n").write(t)
    print(path, "->", n, "replacements")


fix(os.path.join(HERE, "csim.py"), [
    ('text=True, errors="replace"', 'text=True, encoding="utf-8", errors="replace"'),
])

fix(os.path.join(HERE, "ring_regress.py"), [
    ('capture_output=True, text=True,\n                       errors="replace"',
     'capture_output=True, text=True, encoding="utf-8",\n                       errors="replace"'),
])

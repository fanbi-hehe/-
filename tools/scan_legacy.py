# -*- coding: utf-8 -*-
"""scan_legacy.py -- 找编码清理留下的 `// Legacy comment omitted` 是否把语句截断了.

清理脚本把行尾中文注释换成英文注释; 如果原文注释在**语句中间**
(例如 foo(a, /*中文*/ b); 或拆行调用的参数表), 替换后后面的代码就被注释掉,
编译会在那一行/下一行报错.
判据: 该行 `//` 之前的部分不以 ; { } ) , : 结尾, 且不是空 -> 可疑.
用法: python tools/scan_legacy.py user/cpu0_main.c [file2 ...]
"""
import io
import sys

END_OK = (';', '{', '}', ')', ',', ':', '\\')


def scan(path):
    s = io.open(path, 'r', encoding='gbk', newline='', errors='replace').read()
    lines = s.replace('\r\n', '\n').split('\n')
    bad = []
    for i, ln in enumerate(lines, 1):
        p = ln.find('//')
        if p < 0:
            continue
        code = ln[:p].strip()
        if 'Legacy comment' not in ln:
            continue
        if code == '':
            continue
        if code.endswith(END_OK):
            continue
        bad.append((i, code, ln.strip()))
    print('%s: %d 处 Legacy 注释, 可疑 %d 处' % (path, s.count('Legacy comment'), len(bad)))
    for i, code, full in bad:
        print('  %d: %s' % (i, full[:120]))
    return bad


if __name__ == '__main__':
    for p in sys.argv[1:]:
        scan(p)

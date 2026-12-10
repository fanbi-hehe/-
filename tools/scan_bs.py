# -*- coding: utf-8 -*-
"""scan_bs.py -- 扫 GBK 源码里"双字节汉字第二字节 = 0x5C"的位置.

0x5C 是反斜杠. GBK 里少数汉字的尾字节恰好是 0x5C, 出现在注释/字符串里时,
某些编译器(含 TASKING)会把它当成续行符, 把下一行粘上来 —— 报错行号就落在注释块开头.
用法: python tools/scan_bs.py code/track.h [lo] [hi]
"""
import sys

path = sys.argv[1]
lo = int(sys.argv[2]) if len(sys.argv) > 2 else 1
hi = int(sys.argv[3]) if len(sys.argv) > 3 else 10 ** 9

data = open(path, 'rb').read()
lines = data.split(b'\r\n')
hits = 0
for i, ln in enumerate(lines, 1):
    if i < lo or i > hi:
        continue
    for k in range(len(ln) - 1):
        b = ln[k]
        if b >= 0x81 and ln[k + 1] == 0x5C:      # 前导字节 + 尾字节 0x5C
            try:
                ch = ln[k:k + 2].decode('gbk')
            except UnicodeDecodeError:
                ch = '?'
            print('%s:%d byte%d  %s  (0x%02X 0x5C)' % (path, i, k, ch, b))
            hits += 1
            break
print('lines %d..%d, hits=%d' % (lo, min(hi, len(lines)), hits))

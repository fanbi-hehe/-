# -*- coding: utf-8 -*-
"""byte_audit.py -- 逐字节体检 GBK 源码的指定行区间.

中文注释"报错"的经典原因是某个汉字的**尾字节**落在了对编译器有意义的字符上:
  0x5C = '\\'  续行符 -> 把下一行粘上来, 注释提前结束
  0x2A = '*'   连着后面的 '/' 就变成 '*/' -> 注释提前闭合
  0x2F = '/'   连着前面的 '*' 同上
  0xA0 / 0x00 / 0xFF  不可见字符
本脚本把这些位置连同字符一起标出来.
用法: python tools/byte_audit.py code/track.h 135 170
"""
import sys

path = sys.argv[1]
lo = int(sys.argv[2]) if len(sys.argv) > 2 else 1
hi = int(sys.argv[3]) if len(sys.argv) > 3 else 10 ** 9

raw = open(path, 'rb').read()
lines = raw.split(b'\r\n')
BAD = {0x5C: 'BACKSLASH', 0x2A: 'STAR', 0x2F: 'SLASH', 0xA0: 'NBSP', 0x00: 'NUL', 0xFF: 'FF'}
print('%s  共 %d 行, 检查 %d..%d' % (path, len(lines), lo, min(hi, len(lines))))
hits = 0
for n in range(lo, min(hi, len(lines)) + 1):
    ln = lines[n - 1]
    k = 0
    while k < len(ln):
        b = ln[k]
        if b >= 0x81 and k + 1 < len(ln):
            tail = ln[k + 1]
            ch = ln[k:k + 2].decode('gbk', 'replace')
            if tail in (0x5C, 0x2A, 0x2F, 0xA0, 0x00, 0xFF):
                print('  line %d  byte %d  %r (0x%02X 0x%02X)  -> %s'
                      % (n, k, ch, b, tail, BAD.get(tail, '?')))
                hits += 1
            k += 2
            continue
        if b in (0xA0, 0x00, 0xFF):
            print('  line %d  byte %d  (0x%02X) -> %s' % (n, k, b, BAD[b]))
            hits += 1
        k += 1
print('hits=%d' % hits)

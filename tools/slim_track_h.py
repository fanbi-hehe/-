# -*- coding: utf-8 -*-
"""slim_track_h.py -- 把 track.h 里新增的注释块压成**纯 ASCII 单行**.

现象: AURIX/TASKING 报 track.h 140、141 行——正好是这次新增注释块的头两行,
      字节检查没有 0x5C / 0x2A / 0x2F 尾字节, 也不缺 */.
处理: 不再赌, 整块注释改成英文单行(宏值一个不动), 详细说明留在 track.c 里.
"""
import io

P = r'code\track.h'
s = io.open(P, 'r', encoding='gbk', newline='').read()
lines = s.split('\r\n')

start = end = None
for i, ln in enumerate(lines):
    if ln.startswith('/* 2026-12-10'):
        start = i
        break
if start is None:
    print('没找到 2026-12-10 注释块, 未改')
    raise SystemExit
for j in range(start, len(lines)):
    if lines[j].rstrip().endswith('*/'):
        end = j
        break
if end is None:
    print('注释块没找到结尾, 未改')
    raise SystemExit

print('replace lines %d..%d' % (start + 1, end + 1))
lines[start:end + 1] = [
    '/* 2026-12-10: gap fill for dark voids (cross / broken line). '
    'Implementation and gates: track_fill_gap_mid() in track.c. */'
]

out = []
i = 0
while i < len(lines):
    t = lines[i].lstrip()
    if t.startswith('#define TRACK_FILL_GAP_ANCHOR_PCT'):
        out.append('#define TRACK_FILL_GAP_ANCHOR_PCT (40)  '
                   '/* anchor row must be this much of model width to count as track */')
        i += 1
        while i < len(lines) and lines[i].lstrip().startswith('*'):
            i += 1
        continue
    if t.startswith('#define TRACK_LA_SLIDE_MAX'):
        out.append('#define TRACK_LA_SLIDE_MAX        (10)  '
                   '/* max rows to slide lookahead out of band; 0 = off */')
        i += 1
        while i < len(lines) and lines[i].lstrip().startswith('*'):
            i += 1
        continue
    if t.startswith('#define TRACK_FILL_GAP_EN'):
        out.append('#define TRACK_FILL_GAP_EN         (1)   '
                   '/* 1 = dark-void fill on; disabled inside ring window */')
        i += 1
        while i < len(lines) and lines[i].lstrip().startswith('*'):
            i += 1
        continue
    out.append(lines[i])
    i += 1

io.open(P, 'w', encoding='gbk', newline='').write('\r\n'.join(out))
print('done, %d -> %d lines' % (len(lines), len(out)))

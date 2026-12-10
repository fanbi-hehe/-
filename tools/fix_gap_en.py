# -*- coding: utf-8 -*-
"""fix_gap_en.py -- 清掉 track.h 里 TRACK_FILL_GAP_EN 的残留注释行."""
import io

P = r'code\track.h'
s = io.open(P, 'r', encoding='gbk', newline='').read()
lines = s.split('\r\n')
keep = [ln for ln in lines if '这次要测' not in ln]
if len(keep) != len(lines):
    io.open(P, 'w', encoding='gbk', newline='').write('\r\n'.join(keep))
    print('removed %d line(s)' % (len(lines) - len(keep)))
else:
    print('nothing to remove')

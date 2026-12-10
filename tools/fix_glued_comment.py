# -*- coding: utf-8 -*-
"""fix_glued_comment.py -- 修 track.h 139 行: `//` 注释和 `/*` 块注释被粘在同一行.

病灶(原样):
    #define TRACK_FILL_OPEN_MIN_ROWS (4)  // ...才做"开口补线"/* 2026-12-10: 空档补线(...
`//` 把这一行直到行尾都吃掉了, 那个 `/*` 根本没生效, 于是 140 行起的
` * 与上面"开口补线"的分工:` 变成裸代码 -> 编译器报 140、141 行"注释"错.
处理和编译器看到的完全一致: 在 `/*` 前断开, 让块注释从下一行开始.
"""
import io

P = r'code\track.h'
s = io.open(P, 'r', encoding='gbk', newline='').read()

bad = u'才做"开口补线"/* 2026-12-10'
good = u'才做"开口补线"\r\n/* 2026-12-10'

if bad in s:
    s = s.replace(bad, good, 1)
    io.open(P, 'w', encoding='gbk', newline='').write(s)
    print('fixed: /* 已断开到新行')
elif good in s:
    print('已经是分开的, 不用改')
else:
    raise SystemExit('没找到粘连处, 请人工看 track.h 139 行')

# 复查: 每一行的 `//` 之后不应再出现 `/*`
lines = io.open(P, 'r', encoding='gbk', newline='').read().split('\r\n')
bad_lines = []
for i, ln in enumerate(lines, 1):
    p = ln.find('//')
    if p >= 0 and '/*' in ln[p:]:
        bad_lines.append((i, ln))
print('复查 //../* 粘连: %d 处' % len(bad_lines))
for i, ln in bad_lines:
    print('  %d: %s' % (i, ln[:110]))

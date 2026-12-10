# -*- coding: utf-8 -*-
"""patch_precross_diag.py -- `e` 快照加一行 precross / bias, 方便现场看它有没有亮."""
import io

P = r'user\cpu0_main.c'
s = io.open(P, 'r', encoding='gbk', newline='').read()
lines = s.split('\r\n')

if any('precross=' in ln for ln in lines):
    print('已有, 跳过')
    raise SystemExit

add = [
    '                printf("precross=%u bias=%d dev=%d (0=off; bias in milli)\\r\\n",',
    '                       (unsigned)((ELEMENT_STATE_PRECROSS == element_guidance.state) ? 1U : 0U),',
    '                       (int)element_guidance.steer_bias, (int)track_dev);',
]

idx = None
for i, ln in enumerate(lines):
    if 'gap_fill=%u la_slide=%u' in ln:
        idx = i
        break
if idx is None:
    raise SystemExit('找不到 gap_fill 那行')

# 插到那条 printf 的最后一个参数行之后
j = idx
while j < len(lines) and 'track_debug_la_slide' not in lines[j]:
    j += 1
if j >= len(lines):
    raise SystemExit('找不到 gap_fill 的参数结尾')
lines[j + 1:j + 1] = add

io.open(P, 'w', encoding='gbk', newline='').write('\r\n'.join(lines))
print('插入 %d 行, 位置 %d' % (len(add), j + 2))

# 复查劈开
lines = io.open(P, 'r', encoding='gbk', newline='').read().split('\r\n')
bad = [(i + 1, lines[i]) for i in range(1, len(lines))
       if 'printf(' in lines[i] and lines[i - 1].rstrip().endswith(',')]
print('劈开检查: %d 处' % len(bad))
for i, ln in bad:
    print('  %d: %s' % (i, ln.strip()[:90]))

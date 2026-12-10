# -*- coding: utf-8 -*-
"""fix_cpu0_printf.py -- 修 cpu0_main.c 的 `e` 快照: 新 printf 被插进了旧 printf 的参数中间.

病灶:
    338:  printf("white_straight=%u ...",
    339:  printf("gap_fill=%u la_slide=%u ...",      <-- 插错位置
    340:         (unsigned)track_debug_gap_fill, (unsigned)track_debug_la_slide);
    341:         (unsigned)track_white_straight, ...   <-- 原 printf 的参数变成悬空
    342:         (unsigned)track_measured_rows);
顺带全文件扫一遍"printf 被劈开"的同类问题.
"""
import io

P = r'user\cpu0_main.c'
s = io.open(P, 'r', encoding='gbk', newline='').read()
lines = s.split('\r\n')

# 定位连续的 5 行病灶
idx = None
for i, ln in enumerate(lines):
    if 'white_straight=%u (1=' in ln and ln.rstrip().endswith(','):
        idx = i
        break
if idx is None:
    print('没找到 white_straight printf 起点')
else:
    blk = lines[idx:idx + 5]
    ok = (len(blk) == 5
          and 'gap_fill=%u la_slide=%u' in blk[1]
          and 'track_debug_gap_fill' in blk[2]
          and 'track_white_straight' in blk[3]
          and 'track_measured_rows' in blk[4])
    if not ok:
        print('第 %d 行起的块不是预期病灶:' % (idx + 1))
        for j, ln in enumerate(blk, idx + 1):
            print('  %d: %s' % (j, ln))
    else:
        new = [
            '                printf("white_straight=%u (1=全白直行) white_rows=%u meas=%u\\r\\n",',
            '                       (unsigned)track_white_straight, (unsigned)track_whiteout_rows,',
            '                       (unsigned)track_measured_rows);',
            '                printf("gap_fill=%u la_slide=%u (gap fill rows / la slide rows)\\r\\n",',
            '                       (unsigned)track_debug_gap_fill, (unsigned)track_debug_la_slide);',
        ]
        lines[idx:idx + 5] = new
        io.open(P, 'w', encoding='gbk', newline='').write('\r\n'.join(lines))
        print('已重排 第 %d..%d 行' % (idx + 1, idx + 5))

# 全文件复查: printf( 前面一行以逗号结尾 = 被劈开
lines = io.open(P, 'r', encoding='gbk', newline='').read().split('\r\n')
bad = 0
for i in range(1, len(lines)):
    if 'printf(' in lines[i] and lines[i - 1].rstrip().endswith(','):
        print('  可疑劈开 %d/%d: %s | %s' % (i, i + 1, lines[i - 1].strip()[:60],
                                            lines[i].strip()[:60]))
        bad += 1
print('劈开检查: %d 处' % bad)

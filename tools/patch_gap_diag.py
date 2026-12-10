# -*- coding: utf-8 -*-
"""patch_gap_diag.py -- 把空档补线/前瞻滑动的诊断量接到 `e` 快照.

1) track.c : 加 track_debug_la_slide, 在滑动分支记录 d, 正常命中清 0
2) track.h : extern 声明
3) user/cpu0_main.c : `e` 快照加一行 gap_fill=/la_slide=
GBK + CRLF.
"""
import io

C = r'code\track.c'
H = r'code\track.h'
M = r'user\cpu0_main.c'


def rdp(p):
    return io.open(p, 'r', encoding='gbk', newline='').read().replace('\r\n', '\n')


def wrp(p, s):
    io.open(p, 'w', encoding='gbk', newline='').write(s.replace('\n', '\r\n'))


def once(s, old, new, tag):
    if new in s:
        print('  %s 已有, 跳过' % tag)
        return s
    if old not in s:
        raise SystemExit('  %s 找不到锚点' % tag)
    print('  %s 已改' % tag)
    return s.replace(old, new, 1)


def main():
    s = rdp(C)
    a = 'uint8  track_debug_gap_fill  = 0;'
    if 'track_debug_la_slide' not in s:
        i = s.find(a)
        if i < 0:
            raise SystemExit('track.c 找不到 gap_fill 定义')
        j = s.find('\n', i) + 1
        s = (s[:j]
             + 'uint8  track_debug_la_slide = 0;                  /* 2026-12-10: 本帧前瞻点往外滑了几行 */\n'
             + s[j:])
        print('  track.c 变量已加')

    hit1 = '''            *mid = track_mid_fixed[y1];
            *half_width = track_half_width[y1];
            track_sample_last_src = track_mid_src[y1];      // V5.4.2 诊断
            return 1;'''
    hit1n = hit1.replace('            return 1;',
                         '            track_debug_la_slide = 0;\n            return 1;')
    s = once(s, hit1, hit1n, 'track.c 带内命中(y1)')

    hit2 = '''            *mid = track_mid_fixed[y2];
            *half_width = track_half_width[y2];
            track_sample_last_src = track_mid_src[y2];      // V5.4.2 诊断
            return 1;'''
    hit2n = hit2.replace('            return 1;',
                         '            track_debug_la_slide = 0;\n            return 1;')
    s = once(s, hit2, hit2n, 'track.c 带内命中(y2)')

    slid1 = '''            track_sample_last_src = track_mid_src[y1];
            return 1;'''
    slid1n = '''            track_sample_last_src = track_mid_src[y1];
            track_debug_la_slide = (uint8)d;
            return 1;'''
    n = s.count(slid1)
    if n:
        s = s.replace(slid1, slid1n)
        print('  track.c 滑动记录(y1) x%d' % n)
    slid2 = '''            track_sample_last_src = track_mid_src[y2];
            return 1;'''
    slid2n = '''            track_sample_last_src = track_mid_src[y2];
            track_debug_la_slide = (uint8)d;
            return 1;'''
    n2 = s.count(slid2)
    if n2:
        s = s.replace(slid2, slid2n)
        print('  track.c 滑动记录(y2) x%d' % n2)
    wrp(C, s)

    h = rdp(H)
    a = 'extern uint8  track_debug_gap_fill;'
    if 'track_debug_la_slide' not in h:
        i = h.find(a)
        if i < 0:
            raise SystemExit('track.h 找不到 gap_fill extern')
        j = h.find('\n', i) + 1
        h = (h[:j]
             + 'extern uint8  track_debug_la_slide;           /* 2026-12-10: 本帧前瞻点往外滑了几行 */\n'
             + h[j:])
        print('  track.h extern 已加')
    wrp(H, h)

    m = rdp(M)
    a = '                printf("white_straight=%u (1=全白直行) white_rows=%u meas=%u\\r\\n",'
    if 'la_slide=' in m:
        print('  cpu0_main.c 已有, 跳过')
    else:
        i = m.find(a)
        if i < 0:
            raise SystemExit('cpu0_main.c 找不到 white_straight 快照行')
        j = m.find('\n', i) + 1
        add = ('                printf("gap_fill=%u la_slide=%u (dark gap fill rows / la slide rows)\\r\\n",\n'
               '                       (unsigned)track_debug_gap_fill, (unsigned)track_debug_la_slide);\n')
        m = m[:j] + add + m[j:]
        print('  cpu0_main.c 快照行已加')
    wrp(M, m)
    print('done')


if __name__ == '__main__':
    main()

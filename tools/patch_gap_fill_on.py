# -*- coding: utf-8 -*-
"""patch_gap_fill_on.py -- 打开空档补线, 并与环岛窗口隔离.

背景: 43fb9bf (环岛线) 把 TRACK_FILL_GAP_EN 从 1 改回 0, 理由是在测环岛老方案
      不想掺变量. 这里把它打开, 同时让空档补线在**环岛窗口内**不生效,
      环岛测试条件因此完全不变 (环岛有自己的 Ring_Rebuild_Fill).
      V5.40 对"全白直行"用的也是同一个隔离办法.
"""
import io

H = r'code\track.h'
C = r'code\track.c'

OLD_EN = '''#define TRACK_FILL_GAP_EN         (0)   /* 2026-12-10: 1 -> 0. 空档补线是另一个线程在写的、还没验证过;'''
NEW_EN = '''#define TRACK_FILL_GAP_EN         (1)   /* 2026-12-10: 打开. 环岛窗口内不生效(见 track_fill_gap_mid 开头),
                                         * 所以环岛老方案的测试条件不变. 要退回旧行为改 0 即可. */'''

GUARD = '''static void track_fill_gap_mid (void)
{
#if (TRACK_FILL_GAP_EN > 0)
    int16 y;

    /* 环岛窗口内不补: 环岛有 element_ref 的 Ring_Rebuild_Fill 在管中线,
     * 两条补线同时写 mid_fixed 会打架 (2026-12-10 环岛线口述的'识别了但不拐'就吃过这个亏).
     * 隔离后环岛测试条件与 V5.40 完全一致. */
    if((0 != element_ref_ring_active()) || (0U != element_ref_ring_candidate()))
    {
        return;
    }

    if(0 != track_overexposed)'''

OLD_FN = '''static void track_fill_gap_mid (void)
{
#if (TRACK_FILL_GAP_EN > 0)
    int16 y;

    if(0 != track_overexposed)'''


def rdp(p):
    return io.open(p, 'r', encoding='gbk', newline='').read().replace('\r\n', '\n')


def wrp(p, s):
    io.open(p, 'w', encoding='gbk', newline='').write(s.replace('\n', '\r\n'))


def main():
    h = rdp(H)
    i = h.find(OLD_EN)
    if i >= 0:
        j = h.find('\n', i)
        h = h[:i] + NEW_EN + h[j:]
        wrp(H, h)
        print('track.h: TRACK_FILL_GAP_EN 1')
    else:
        print('track.h: EN 已是别的值, 未改 (检查一下)')

    s = rdp(C)
    if OLD_FN in s:
        s = s.replace(OLD_FN, GUARD, 1)
        wrp(C, s)
        print('track.c: 环岛窗口隔离已加')
    else:
        print('track.c: 函数开头对不上, 未改')


if __name__ == '__main__':
    main()

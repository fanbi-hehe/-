# -*- coding: utf-8 -*-
"""precross_check.py -- 用 osc 回放, 看 PRE_CROSS 会在什么时候亮.

判据与 element.c 的 el_precross_step() 一致(用 osc 能拿到的量近似):
    want    = open_rows >= ELEMENT_PRECROSS_OPEN_ROWS(18) && la_src == 1
    present = 真白区 (osc 用 la_src == 0 近似)
输出每个白区前 PRE_CROSS 亮了多少帧、亮的时候 dev / bias 是多少。
用法: python tools/precross_check.py LOG.csv [GAIN_MILLI] [DEV_MAX]
"""
import sys

import numpy as np

OPEN_ROWS = 18


def load(p):
    rows = []
    with open(p, 'r', encoding='utf-8', errors='replace') as f:
        f.readline()
        for ln in f:
            q = ln.rstrip('\n').split(',')
            if len(q) < 19:
                continue
            try:
                rows.append([float(x) for x in q[:19]])
            except ValueError:
                pass
    return np.array(rows)


def main():
    p = sys.argv[1]
    gain = int(sys.argv[2]) if len(sys.argv) > 2 else 1000
    dmax = int(sys.argv[3]) if len(sys.argv) > 3 else 45
    a = load(p)
    dev, la, op = a[:, 3], a[:, 14].astype(int), a[:, 18]
    n = len(a)
    print('%s  frames=%d  gain=%d milli/px  dev_max=%d' % (p, n, gain, dmax))

    idx = np.flatnonzero(la == 0)
    segs = []
    if idx.size:
        s = prev = idx[0]
        for i in idx[1:]:
            if i - prev > 3:
                if prev - s + 1 >= 5:
                    segs.append((s, prev))
                s = i
            prev = i
        if prev - s + 1 >= 5:
            segs.append((s, prev))
    print('白区 %d 个\n' % len(segs))
    print('  # 白区起点 t     提前量  PRE帧数  触发时 dev   bias   进白区前 |dev|')
    hit = 0
    for k, (s, e) in enumerate(segs):
        # 从 s 往前找 want 连续段
        j = s - 1
        while j >= 0 and (op[j] >= OPEN_ROWS and la[j] == 1):
            j -= 1
        start = j + 1
        pre_n = s - start
        if pre_n > 0:
            hit += 1
        d_at = dev[start] if pre_n > 0 else dev[s]
        d_at = max(-dmax, min(dmax, d_at))
        bias = int(d_at * gain / 1000)
        last = dev[max(0, start - 1)]
        print('  %2d %8.2f      %5.2f s   %4d   %+7.0f   %+6d   %+7.0f'
              % (k, s / 50.0, pre_n / 50.0, pre_n, d_at, bias, last))
    print('\n%d/%d 个白区前会亮 PRE_CROSS' % (hit, len(segs)))


if __name__ == '__main__':
    main()

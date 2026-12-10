# -*- coding: utf-8 -*-
"""ss_error.py -- 弯道里有没有"稳态偏差"(P 控制器的固有误差).

如果 dev 在弯里稳定停在一个大值上(不往 0 走), 就是稳态误差:
车一直偏着跟弯走, 出弯后才慢慢回正 —— 出弯紧接着进十字, 就带着这个偏差进去.
判据: 按 |曲率| 分桶看 dev 的均值/中位数; 若 |dev| 随曲率单调变大 -> 有稳态误差,
      该补曲率前馈(或提前打角), 光加 P 只会振荡。
用法: python tools/ss_error.py LOG.csv [LOG2 ...]
"""
import sys

import numpy as np

# idx: 3 dev 4 trend 5 turn 8 fitcurv 9 base 13 d2 14 la 17 ps 18 open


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
    for p in sys.argv[1:]:
        a = load(p)
        run = ((a[:, 10] > 1) | (a[:, 11] > 1)) & (a[:, 9] >= 150) & (a[:, 17] == 1)
        d = a[run]
        print('=' * 86)
        print('%s  运行帧 %d' % (p.split('\\')[-1].split('/')[-1], len(d)))
        print('  --- 按 |二阶差分 d2| 分桶: dev 是否被"弯"顶住 ---')
        print('  |d2| 区间        n     dev mean   dev p50   |dev| p50   turn mean   trend mean')
        for lo, hi in [(0, 3), (3, 6), (6, 10), (10, 16), (16, 25), (25, 100)]:
            k = (np.abs(d[:, 13]) >= lo) & (np.abs(d[:, 13]) < hi)
            if k.sum() < 30:
                continue
            print('  [%3d,%3d)      %5d   %+8.1f   %+8.1f   %8.1f   %+9.1f   %+10.1f'
                  % (lo, hi, k.sum(), d[k, 3].mean(), np.median(d[k, 3]),
                     np.median(np.abs(d[k, 3])), d[k, 5].mean(), d[k, 4].mean()))
        print('  --- 只看双边实测 la=1 且无开口: 去掉观测层噪声 ---')
        q = d[(d[:, 14] == 1) & (d[:, 18] == 0)]
        print('   |d2| 区间        n     dev mean   dev p50   |dev| p50   turn mean')
        for lo, hi in [(0, 3), (3, 6), (6, 10), (10, 16), (16, 25), (25, 100)]:
            k = (np.abs(q[:, 13]) >= lo) & (np.abs(q[:, 13]) < hi)
            if k.sum() < 30:
                continue
            print('  [%3d,%3d)      %5d   %+8.1f   %+8.1f   %8.1f   %+9.1f'
                  % (lo, hi, k.sum(), q[k, 3].mean(), np.median(q[k, 3]),
                     np.median(np.abs(q[k, 3])), q[k, 5].mean()))
        # 曲率与 dev 的相关（去掉 dev 为 0 的白区帧）
        k = np.abs(d[:, 3]) > 0.5
        if k.sum() > 100:
            c = np.corrcoef(np.abs(d[k, 13]), np.abs(d[k, 3]))[0, 1]
            print('  corr(|d2|, |dev|) = %+.3f  (n=%d)' % (c, k.sum()))


if __name__ == '__main__':
    main()

# -*- coding: utf-8 -*-
"""precross_trace.py -- 看"进十字前"那 30 帧到底在干什么.

用户观察: 十字前有弯, 车没拐到位就进十字, 所以十字里走歪.
本脚本对每个真白段(la_src==0 连续 >= MIN 帧)打印入口前 30 帧的
dev / trend / turn / la_src / d2 / open_rows, 用来区分两种原因:
  A. 弯道没回正  -> dev 从大值单调往 0 收敛, 但进白区时还没到 0
  B. 观测层被拉偏 -> dev 先在 0 附近, 临近白区突然跳到 +-40~90
用法: python tools/precross_trace.py LOG.csv [pre] [min_white]
"""
import sys

import numpy as np

CH = ['dev', 'trend', 'turn', 'kd', 'kt', 'fitc', 'base', 'sl', 'sr',
      'drate', 'd2', 'la', 'wfit', 'dt', 'ps', 'open_rows']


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
    pre = int(sys.argv[2]) if len(sys.argv) > 2 else 30
    minw = int(sys.argv[3]) if len(sys.argv) > 3 else 6
    a = load(p)
    n = len(a)
    la = a[:, 14]
    print('%s  frames=%d' % (p, n))
    idx = np.flatnonzero(la == 0)
    segs = []
    if idx.size:
        s = prev = idx[0]
        for i in idx[1:]:
            if i - prev > 3:
                if prev - s + 1 >= minw:
                    segs.append((s, prev))
                s = i
            prev = i
        if prev - s + 1 >= minw:
            segs.append((s, prev))
    print('真白段 %d 个 (la_src=0 >= %d 帧)\n' % (len(segs), minw))
    for k, (s, e) in enumerate(segs):
        print('== 白段 %d  t=%.2fs  长 %.2fs ==' % (k, s / 50.0, (e - s + 1) / 50.0))
        q = a[max(0, s - pre):s]
        if len(q) == 0:
            print('   (没有前置帧)')
            continue
        print('   t-ms   dev  trend  turn   la d2   open  base')
        for j, r in enumerate(q):
            print('   -%-5.0f %+5.0f %+5.0f %+6.0f  %d %+4.0f %5.0f %5.0f'
                  % ((len(q) - j) * 20, r[3], r[4], r[5], int(r[14]), r[13], r[18], r[9]))
        dv = q[:, 3]
        print('   前置 %d 帧: |dev| 均值 %.1f, 末 5 帧 %s' %
              (len(q), np.abs(dv).mean(), ' '.join('%+.0f' % x for x in dv[-5:])))
        print()


if __name__ == '__main__':
    main()

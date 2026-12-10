# -*- coding: utf-8 -*-
"""precross_sweep.py -- 扫 PRE_CROSS 的判据阈值, 看哪组能在白区前稳定亮起来.

对每组 (open_rows 阈值, la_src 条件) 统计:
  亮起的白区数 / 总数, 提前量中位与最大, 以及亮起时 dev 的分布。
用法: python tools/precross_sweep.py LOG.csv
"""
import glob
import sys

import numpy as np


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


def white_segs(la, min_len=5):
    idx = np.flatnonzero(la == 0)
    segs = []
    if idx.size == 0:
        return segs
    s = prev = idx[0]
    for i in idx[1:]:
        if i - prev > 3:
            if prev - s + 1 >= min_len:
                segs.append((s, prev))
            s = i
        prev = i
    if prev - s + 1 >= min_len:
        segs.append((s, prev))
    return segs


def main():
    for p in sys.argv[1:]:
        a = load(p)
        dev, la, op = a[:, 3], a[:, 14].astype(int), a[:, 18]
        segs = white_segs(la)
        print('=' * 84)
        print('%s  白区 %d 个' % (p.split('\\')[-1].split('/')[-1], len(segs)))
        for thr in (8, 10, 12, 16, 20):
            for lamode, name in ((1, 'la=1   '), (0, 'la!=0  ')):
                lead = []
                devs = []
                for (s, e) in segs:
                    j = s - 1
                    while j >= 0:
                        ok = (op[j] >= thr) and ((la[j] == 1) if lamode == 1 else (la[j] != 0))
                        if not ok:
                            break
                        j -= 1
                    n = s - (j + 1)
                    lead.append(n)
                    if n > 0:
                        devs.append(dev[j + 1])
                lead = np.array(lead)
                dv = np.array(devs) if devs else np.array([0.0])
                print('  open>=%2d %s 亮 %2d/%2d  提前中位 %4.2f s 最大 %4.2f s  '
                      '亮时 dev 中位 %+5.0f'
                      % (thr, name, int((lead > 0).sum()), len(segs),
                         np.median(lead) / 50.0, lead.max() / 50.0, np.median(dv)))


if __name__ == '__main__':
    main()

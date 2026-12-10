# -*- coding: utf-8 -*-
"""十字/开口事件体检: 从 osc CSV 里挑出 open_rows 连续的开口段, 看车在里面怎么走.

判据: ch15 open_rows >= TH, 连续 >= MIN frames (缺行 <= GAP 容忍).
输出每段: 时长, base 平均/最小, turn 范围, dev 走势(进/中/出), la_src 分布,
          ps 分布, 是否"直着穿过去"(turn 小) 还是"在里面拐弯"(turn 大).
用法: python tools/cross_diag.py LOG.csv [TH] [MIN]
"""
import sys, os
import numpy as np

CH = ['dev','trend','turn','kd','kt','fitc','base','sl','sr',
      'drate','d2','la','wfit','dt','ps','open_rows']


def load(path):
    rows = []
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        f.readline()
        for ln in f:
            p = ln.rstrip('\n').split(',')
            if len(p) < 19:
                continue
            try:
                rows.append([float(x) for x in p[:19]])
            except ValueError:
                continue
    return np.array(rows, dtype=float)


def segments(a, thr, minlen, gap):
    op = a[:, 18]
    hit = op >= thr
    idx = np.flatnonzero(hit)
    out = []
    if idx.size == 0:
        return out
    s = idx[0]
    prev = idx[0]
    for i in idx[1:]:
        if i - prev > gap:
            if prev - s + 1 >= minlen:
                out.append((s, prev))
            s = i
        prev = i
    if prev - s + 1 >= minlen:
        out.append((s, prev))
    return out


def main():
    path = sys.argv[1]
    thr = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
    minlen = int(sys.argv[3]) if len(sys.argv) > 3 else 8
    a = load(path)
    print('=' * 92)
    print('%s  frames=%d  (%.1f s @50Hz)' % (os.path.basename(path), len(a), len(a)/50.0))
    op = a[:, 18]
    print('open_rows: >0 %d (%.1f%%)  >=%g %d  max %g'
          % ((op > 0).sum(), 100.0*(op > 0).sum()/len(a), thr, (op >= thr).sum(), op.max()))
    segs = segments(a, thr, minlen, 10)
    print('开口段 %d 个 (thr=%g, min=%d):' % (len(segs), thr, minlen))
    hdr = ('  #  t_start  dur_s  n   open  base | dev_in  dev_mid dev_out ddev |'
           ' turn_in turn_mid turn_max | la  ps      | verdict')
    print(hdr)
    for k, (s, e) in enumerate(segs):
        w = a[s:e+1]
        dur = len(w)/50.0
        dev = w[:, 3]; turn = w[:, 5]; base = w[:, 9]
        n = len(w)
        q = max(1, n//4)
        d_in = dev[:q].mean(); d_mid = dev[q:-q].mean() if n > 2*q else dev.mean()
        d_out = dev[-q:].mean()
        t_in = turn[:q].mean(); t_mid = turn[q:-q].mean() if n > 2*q else turn.mean()
        t_max = np.abs(turn).max()
        la = w[:, 14]
        la_s = '1:%d 2:%d 0:%d' % ((la == 1).sum(), (la == 2).sum(), (la == 0).sum())
        ps = w[:, 17]
        ps_s = '/'.join('%d:%d' % (v, (ps == v).sum()) for v in (0, 1, 2, 3, 4) if (ps == v).sum())
        # 判定
        if t_max <= 30 and base.mean() > 100:
            vd = '直穿'
        elif t_max > 80:
            vd = '里面拐了'
        else:
            vd = '小幅修正'
        if base.mean() < 60:
            vd += '+几乎停'
        print('  %2d  %7.2f  %5.2f %4d %5.0f %5.0f | %+6.0f %+7.0f %+6.0f %+5.0f |'
              ' %+7.1f %+8.1f %7.0f | %-12s %-10s | %s'
              % (k, s/50.0, dur, n, w[:, 18].mean(), base.mean(),
                 d_in, d_mid, d_out, d_out - d_in,
                 t_in, t_mid, t_max, la_s, ps_s, vd))


if __name__ == '__main__':
    main()

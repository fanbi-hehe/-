# -*- coding: utf-8 -*-
"""直道诊断: 直行歪不歪, 是稳态偏置(零点/配平)还是摆动(增益/延迟).

读 relay 写的 osc CSV (pc_ms,car_ms,drop,ch0..ch15), 按地图:
  ch0 dev  ch1 trend  ch2 turn_milli  ch3 Kd*1e4  ch4 Kt*1e4  ch5 fit_curv
  ch6 base*10  ch7 spd_l*10  ch8 spd_r*10  ch9 dev_rate  ch10 curv_d2
  ch11 la_src  ch12 w_fit  ch13 dt  ch14 path_state  ch15 open_rows
用法: python tools/straight_diag.py LOG.csv [LOG2.csv ...]
"""
import sys, os
import numpy as np
import pandas as pd

CH = ['dev','trend','turn','kd','kt','fitcurv','base','spd_l','spd_r',
      'devrate','d2','la_src','wfit','dt','pstate','open_rows']


def load(path):
    rows = []
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        head = f.readline().strip().split(',')
        for ln in f:
            p = ln.rstrip('\n').split(',')
            if len(p) < 19:
                continue
            try:
                rows.append([float(x) for x in p[:19]])
            except ValueError:
                continue
    a = np.array(rows, dtype=float)
    df = pd.DataFrame(a, columns=['pc_ms','car_ms','drop'] + CH)
    return df


def seg_runs(mask, min_len=10):
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        return []
    out, s = [], idx[0]
    for i in range(1, idx.size):
        if idx[i] != idx[i-1] + 1:
            if idx[i-1] - s + 1 >= min_len:
                out.append((s, idx[i-1]))
            s = idx[i]
    if idx[-1] - s + 1 >= min_len:
        out.append((s, idx[-1]))
    return out


def rep(df, tag):
    n = len(df)
    print('=' * 78)
    print('%s  rows=%d' % (tag, n))
    run = (df.spd_l > 1) | (df.spd_r > 1)
    print('  running rows = %d (%.1f%%)' % (run.sum(), 100.0*run.sum()/n))
    d = df[run]
    if len(d) < 50:
        print('  太短, 跳过')
        return
    # 直道判据: 曲率小 / 无开口 / 正常循迹 / 双边实测
    straight = ((d.d2.abs() <= 8) & (d.open_rows <= 0) &
                (d.pstate.astype(int) == 1) & (d.la_src.astype(int) == 1))
    sd = d[straight]
    print('  直道帧 = %d (%.1f%%)' % (len(sd), 100.0*len(sd)/len(d)))
    if len(sd) < 50:
        return
    dev = sd.dev.values
    turn = sd.turn.values
    yaw = (sd.spd_r.values - sd.spd_l.values) * 0.1
    print('  dev   : mean %+7.2f  std %6.2f  |dev| p50 %5.1f p90 %5.1f  max|dev| %5.1f'
          % (dev.mean(), dev.std(), np.median(np.abs(dev)),
             np.percentile(np.abs(dev), 90), np.abs(dev).max()))
    print('  turn  : mean %+7.2f  std %6.2f  (x1000)' % (turn.mean(), turn.std()))
    print('  yaw   : mean %+7.2f  std %6.2f  (r-l)/10' % (yaw.mean(), yaw.std()))
    # 稳态 vs 摆动分解: dev 的滑动均值就是"偏着开", 去均值后的就是"摆"
    k = 25
    if len(dev) > 4*k:
        ma = np.convolve(dev, np.ones(k)/k, mode='valid')
        print('  dev 慢分量(滑动%d帧): std %6.2f  -> 车相对线长期偏着开' % (k, ma.std()))
        print('  dev 快分量          : std %6.2f  -> 车在线上来回摆' % ((dev[k//2:k//2+len(ma)]-ma).std()))
    # 零均值检验: 稳态偏置显著性
    se = dev.std() / np.sqrt(max(1, len(dev)//k))
    print('  dev 均值/标准误 = %+.2f  (%s)' %
          (dev.mean()/se if se > 0 else 0.0,
           '显著稳态偏置' if abs(dev.mean()) > 2*se and se > 0 else '无显著偏置'))
    # 过零计数 -> 摆动频率
    s = np.sign(dev)
    zc = int(np.sum((s[1:] * s[:-1]) < 0))
    dt = np.median(sd.dt.values) / 1000.0
    dur = len(dev) * dt
    print('  dev 过零 %d 次 / %.1f s -> %.2f Hz' % (zc, dur, zc/2.0/dur if dur > 0 else 0))
    # 相位: turn 相对 dev
    if dev.std() > 0.5 and turn.std() > 0.5:
        c = np.corrcoef(dev, turn)[0, 1]
        print('  corr(dev,turn) = %+.3f' % c)
    # 分 la_src
    for src in (1, 2, 3):
        m = d.la_src.astype(int) == src
        if m.sum() < 30:
            continue
        dd = d[m]
        print('  la_src=%d n=%5d  dev mean %+6.2f  |dev| p50 %5.1f  std %5.2f  yaw %+6.2f'
              % (src, m.sum(), dd.dev.mean(), np.median(np.abs(dd.dev.values)),
                 dd.dev.std(), ((dd.spd_r-dd.spd_l)*0.1).mean()))


def main():
    for p in sys.argv[1:]:
        if not os.path.exists(p):
            print('missing', p)
            continue
        df = load(p)
        rep(df, os.path.basename(p))


if __name__ == '__main__':
    main()

# -*- coding: utf-8 -*-
"""unit_edge_probe.py -- 单边估计偏置测量 (离线, 用 track_port 原样跑真帧).

问题: 直道上 la_src=2 占 38%, 且 dev 系统性 +22 px; la_src=1 时 |dev| 只有 3 px.
本脚本对每帧、每个"单边估计"行, 用**相邻的双边实测行**内插出该行的真中线,
和 track_mid_fixed 里的单边估计值比, 得到偏置(按"实测的是哪一侧"分组).
同时报该行的 half_width 与真半宽之差.

用法: python tools/single_edge_probe.py frames/20261210_105153_01 [maxn]
"""
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), 'znc2-20261202', 'tools'))
import track_port as tp          # noqa: E402

BOTH = 1      # track_mid_src: 1 = 双边实测 (见 track.c 枚举顺序)
SINGLE = 2    # 2 = 单边估计


def analyze(d, maxn=0):
    files = sorted(glob.glob(os.path.join(d, '*.pgm')))
    if maxn:
        files = files[:maxn]
    print('frames: %d' % len(files))
    port = tp.TrackPort()
    rows = []          # (frame, y, side, est_mid, true_mid, hw, true_hw)
    la_info = []       # (frame, la_row, la_src, dev, mid, hw)
    for k, fn in enumerate(files):
        img = tp.load_frame(fn)
        f = port.process(img)
        mid = np.asarray(f.mid_fixed, dtype=float)
        src = np.asarray(f.mid_src, dtype=int)
        left = np.asarray(f.left, dtype=float)
        right = np.asarray(f.right, dtype=float)
        lsrc = np.asarray(f.left_src, dtype=int)
        rsrc = np.asarray(f.right_src, dtype=int)
        hw = np.asarray(f.half_width, dtype=float)
        la = int(f.lookahead_row)
        if 0 <= la < len(mid):
            la_info.append((k, la, int(f.la_src), int(f.dev), mid[la], hw[la]))
        # 对每个单边行, 找最近的双边行做真值(上下各搜 6 行), 线性外推到该行
        for y in range(8, len(mid)):
            if src[y] != SINGLE:
                continue
            cand = [yy for yy in range(max(0, y - 6), min(len(mid), y + 7))
                    if src[yy] == BOTH]
            if len(cand) < 2:
                continue
            # 用最近的两个双边行线性外推
            cand.sort(key=lambda yy: abs(yy - y))
            a, b = cand[0], cand[1]
            if a == b:
                continue
            m = mid[a] + (mid[b] - mid[a]) * (y - a) / (b - a)
            # 该行实测了哪一侧: 左被裁 -> 用的是右边界
            side = 'R' if lsrc[y] == 0 else ('L' if rsrc[y] == 0 else '?')
            true_hw = (right[a] - left[a]) * 0.5
            rows.append((k, y, side, mid[y], m, hw[y], true_hw))

    if not rows:
        print('没有单边估计行')
        return
    r = np.array([[x[3], x[4], x[5], x[6]] for x in rows])
    sides = np.array([x[2] for x in rows])
    est, tru, hwv, thw = r[:, 0], r[:, 1], r[:, 2], r[:, 3]
    print('\n单边估计行 %d 个 (来自 %d 帧)' % (len(rows), len(set(x[0] for x in rows))))
    print('  估计中线 - 真中线 : mean %+6.2f  p50 %+6.2f  std %5.2f  |diff| p50 %5.2f'
          % ((est - tru).mean(), np.median(est - tru), (est - tru).std(),
             np.median(np.abs(est - tru))))
    print('  用到的半宽 - 真半宽: mean %+6.2f  p50 %+6.2f  std %5.2f'
          % ((hwv - thw).mean(), np.median(hwv - thw), (hwv - thw).std()))
    for s in ('L', 'R', '?'):
        k = sides == s
        if k.sum() < 5:
            continue
        print('  实测边=%s  n=%5d | 中线偏 %+6.2f (p50 %+6.2f) | 半宽偏 %+6.2f'
              % (s, k.sum(), (est[k] - tru[k]).mean(), np.median(est[k] - tru[k]),
                 (hwv[k] - thw[k]).mean()))
    print('\n前瞻行 la_src 分布与 dev:')
    li = np.array([[x[1], x[2], x[3], x[4], x[5]] for x in la_info])
    for s in (1, 2, 0):
        k = li[:, 1] == s
        if k.sum() < 3:
            continue
        print('  la_src=%d n=%4d (%.0f%%)  dev mean %+6.1f  |dev| p50 %5.1f  la_row p50 %3.0f'
              % (s, k.sum(), 100.0 * k.sum() / len(li), li[k, 2].mean(),
                 np.median(np.abs(li[k, 2])), np.median(li[k, 0])))


if __name__ == '__main__':
    d = sys.argv[1] if len(sys.argv) > 1 else 'frames/20261210_105153_01'
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    analyze(d, n)

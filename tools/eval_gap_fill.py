# -*- coding: utf-8 -*-
"""eval_gap_fill.py -- 离线验证空档补线 + la 滑动 (对应 track.c 的 TRACK_FILL_GAP_EN).

对同一批真帧跑两遍 track_port:
  基线   : 原样
  补线版 : 在 _fill_open_mid 之后追加 gap fill, 并给 _sample_mid 加滑动兜底
指标: la_src 分布 / control_valid=0 / 相邻帧 |dDev| / |dev| 分位数 / dev 跳变.
用法: python tools/eval_gap_fill.py frames/20261210_105153_01
"""
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, 'znc2-20261202', 'tools'))
import track_port as tp            # noqa: E402

GAP_MIN, GAP_MAX, SLOPE_MAX, SLIDE_MAX, ANCHOR_PCT = 2, 34, 3, 10, 40


def gap_fill(self):
    if getattr(self, 'overexposed', 0):
        return
    H = tp.TRACK_H
    n = 0
    y = tp.TRACK_ROI_TOP
    while y < H:
        if self.edge_valid[y]:
            y += 1
            continue
        y_up = y - 1
        while (y < H) and (0 == self.edge_valid[y]):
            y += 1
        y_dn = y
        if (y_up < tp.TRACK_ROI_TOP) or (y_dn >= H):
            continue
        if (tp.MID_BOTH_MEASURED != self.mid_src[y_up]) or \
           (tp.MID_BOTH_MEASURED != self.mid_src[y_dn]):
            continue
        w_up = int(self.right[y_up]) - int(self.left[y_up])
        w_dn = int(self.right[y_dn]) - int(self.left[y_dn])
        wm_up = int(self.half_width[y_up]) * 2
        wm_dn = int(self.half_width[y_dn]) * 2
        if (wm_up > 0) and (wm_dn > 0) and \
           ((w_up * 100 < wm_up * ANCHOR_PCT) or (w_dn * 100 < wm_dn * ANCHOR_PCT)):
            continue                            # 锚点只是残片
        length = y_dn - y_up - 1
        if (length < GAP_MIN) or (length > GAP_MAX):
            continue
        s_dn = s_up = 0
        if (y_dn + 1) < H:
            s_dn = int(self.mid_fixed[y_dn]) - int(self.mid_fixed[y_dn + 1])
        if (y_up - 1) >= tp.TRACK_ROI_TOP:
            s_up = int(self.mid_fixed[y_up - 1]) - int(self.mid_fixed[y_up])
        s_dn = max(-SLOPE_MAX, min(SLOPE_MAX, s_dn))
        s_up = max(-SLOPE_MAX, min(SLOPE_MAX, s_up))
        L = float(y_dn - y_up)
        mid_dn = float(self.mid_fixed[y_dn])
        mid_up = float(self.mid_fixed[y_up])
        d_dn = L * s_dn
        d_up = L * s_up
        for yy in range(y_up + 1, y_dn):
            t = (y_dn - yy) / L
            t2 = t * t
            t3 = t2 * t
            h00 = 2.0 * t3 - 3.0 * t2 + 1.0
            h10 = t3 - 2.0 * t2 + t
            h01 = -2.0 * t3 + 3.0 * t2
            h11 = t3 - t2
            m = h00 * mid_dn + h10 * d_dn + h01 * mid_up + h11 * d_up
            m = max(0.0, min(float(tp.TRACK_W - 1), m))
            ml = int(m + 0.5)
            hw = int(self.half_width[yy])
            self.mid_fixed[yy] = tp.u8(ml)
            self.mid_src[yy] = tp.MID_SINGLE_ESTIMATED
            self.mid_filled[yy] = 1
            self.edge_valid[yy] = 1
            self.left[yy] = tp.u8(max(0, ml - hw))
            self.right[yy] = tp.u8(min(tp.TRACK_W - 1, ml + hw))
            self.left_src[yy] = tp.EDGE_CLIPPED
            self.right_src[yy] = tp.EDGE_CLIPPED
            n += 1
    self.gap_fill_rows = n


def sample_mid_slide(self, center):
    band = tp.TRACK_CONTROL_BAND_HALF
    for d in range(band + 1):
        for y in ([center] if d == 0 else [center + d, center - d]):
            if (y >= tp.TRACK_ROI_TOP) and (y < tp.TRACK_H) and self._mid_observed(y):
                self.sample_last_src = int(self.mid_src[y])
                return 1, int(self.mid_fixed[y]), int(self.half_width[y])
    for want in (tp.MID_BOTH_MEASURED, tp.MID_SINGLE_ESTIMATED):
        for d in range(band + 1, SLIDE_MAX + 1):
            for y in (center + d, center - d):
                if (y < tp.TRACK_ROI_TOP) or (y >= tp.TRACK_H):
                    continue
                if int(self.mid_src[y]) != want:
                    continue
                self.sample_last_src = int(self.mid_src[y])
                return 1, int(self.mid_fixed[y]), int(self.half_width[y])
    return 0, 0, 0


def run(files, patched):
    port = tp.TrackPort()
    orig = (tp.TrackPort._sample_mid, tp.TrackPort._fill_open_mid)
    if patched:
        tp.TrackPort._fill_open_mid = lambda self: (orig[1](self), gap_fill(self))
        tp.TrackPort._sample_mid = sample_mid_slide
    try:
        out = []
        for fn in files:
            f = port.process(tp.load_frame(fn))
            out.append((int(f.dev), int(f.la_src), int(getattr(f, 'control_valid', 1))))
    finally:
        tp.TrackPort._sample_mid, tp.TrackPort._fill_open_mid = orig
    a = np.array(out)
    return a[:, 0].astype(float), a[:, 1], a[:, 2]


def report(tag, dev, src, cv):
    d = np.abs(np.diff(dev))
    print('  %-7s la_src 1:%3.0f%% 2:%3.0f%% 0/3:%3.0f%%  cv=0:%4.1f%%  |dev|p50 %5.1f p90 %5.1f  '
          '|dDev| p50 %5.2f p90 %5.1f  jump>20:%3d'
          % (tag,
             100.0 * (src == 1).mean(), 100.0 * (src == 2).mean(),
             100.0 * ((src == 0) | (src == 3)).mean(), 100.0 * (cv == 0).mean(),
             np.median(np.abs(dev)), np.percentile(np.abs(dev), 90),
             np.median(d), np.percentile(d, 90), int((d > 20).sum())))


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'frames', '20261210_105153_01')
    files = sorted(glob.glob(os.path.join(d, '*.pgm')))
    if not files:
        print('没找到帧: %s' % d)
        return
    print('frames: %d' % len(files))
    dev0, src0, cv0 = run(files, False)
    dev1, src1, cv1 = run(files, True)
    report('基线', dev0, src0, cv0)
    report('补线版', dev1, src1, cv1)
    k = (src0 == 0) | (src0 == 3)
    if k.any():
        print('  基线 la 无效的 %d 帧: |dev| %5.1f -> %5.1f  (符号一致率 %.0f%%)'
              % (k.sum(), np.abs(dev0[k]).mean(), np.abs(dev1[k]).mean(),
                 100.0 * ((np.sign(dev0[k]) == np.sign(dev1[k])).mean())))


if __name__ == '__main__':
    main()

# -*- coding: utf-8 -*-
"""eval_width_gate.py -- 验证"残片行不该被前瞻采信".

背景: 10:51 那批 637 帧里, 前瞻行(la=59)常常落在一条只剩 6 px 宽的白色残片上
      (宽度只有模型宽的 5%), 而该行的边仍标着"双边实测", 于是 track_mid_fixed
      给出的是**残片中心**, dev 直接偏 30~80 px.
做法: 采样时优先拿"实测宽 >= 模型宽*PCT"的行, 带内全都不合格才退回原顺序.
对比: |dev| 分位 / 相邻帧 |dDev| / dev 跳变 / la_src 分布.
"""
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, 'znc2-20261202', 'tools'))
import track_port as tp            # noqa: E402

PCT = 40


def make_strict(pct):
    def sample(self, center):
        band = tp.TRACK_CONTROL_BAND_HALF
        fallback = None
        for d in range(band + 1):
            for y in ([center] if d == 0 else [center + d, center - d]):
                if not ((y >= tp.TRACK_ROI_TOP) and (y < tp.TRACK_H)):
                    continue
                if not self._mid_observed(y):
                    continue
                w = int(self.right[y]) - int(self.left[y])
                wm = int(self.half_width[y]) * 2
                if (wm > 0) and (w * 100 >= wm * pct):
                    self.sample_last_src = int(self.mid_src[y])
                    return 1, int(self.mid_fixed[y]), int(self.half_width[y])
                if fallback is None:
                    fallback = y
        if fallback is not None:
            self.sample_last_src = int(self.mid_src[fallback])
            return 1, int(self.mid_fixed[fallback]), int(self.half_width[fallback])
        return 0, 0, 0
    return sample


def run(files, patched):
    port = tp.TrackPort()
    orig = tp.TrackPort._sample_mid
    if patched:
        tp.TrackPort._sample_mid = make_strict(PCT)
    try:
        out = []
        for fn in files:
            f = port.process(tp.load_frame(fn))
            la = int(port.lookahead_row)
            w = int(port.right[la]) - int(port.left[la])
            wm = int(port.half_width[la]) * 2
            out.append((int(f.dev), int(f.la_src), (w * 100 // wm) if wm else 0))
    finally:
        tp.TrackPort._sample_mid = orig
    return np.array(out, float)


def report(tag, x):
    d = np.abs(np.diff(x[:, 0]))
    print('  %-8s |dev| p50 %5.1f p90 %5.1f max %5.1f | |dDev| p50 %4.1f p90 %5.1f '
          'jumps>20 %3d | la0/3 %4.0f%% | la行宽/模型 p50 %3.0f%%'
          % (tag, np.median(np.abs(x[:, 0])), np.percentile(np.abs(x[:, 0]), 90),
             np.abs(x[:, 0]).max(), np.median(d), np.percentile(d, 90),
             int((d > 20).sum()), 100.0 * ((x[:, 1] == 0) | (x[:, 1] == 3)).mean(),
             np.median(x[:, 2])))


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'frames', '20261210_105153_01')
    files = sorted(glob.glob(os.path.join(d, '*.pgm')))
    if not files:
        print('没找到帧: %s' % d)
        return
    print('frames: %d  PCT=%d%%' % (len(files), PCT))
    a = run(files, False)
    b = run(files, True)
    report('基线', a)
    report('宽度门槛', b)
    bad = a[:, 2] < PCT
    if bad.any():
        print('  基线里 la 行宽度 < %d%% 的帧: %d (%.0f%%), 这些帧 |dev| %5.1f -> %5.1f'
              % (PCT, int(bad.sum()), 100.0 * bad.mean(),
                 np.abs(a[bad, 0]).mean(), np.abs(b[bad, 0]).mean()))


if __name__ == '__main__':
    main()

# -*- coding: utf-8 -*-
"""la_slide_test.py -- 离线验证"前瞻点掉进空档就滑到最近有效行".

做法: 同一批真帧, 跑两遍 track_port:
  基线   : _sample_mid 只搜 la±TRACK_CONTROL_BAND_HALF (固件现状, 2 行)
  滑动版 : 先 ±2 找双边实测, 找不到就往外滑到最近的有效实测行 (上限 MAX_SLIDE 行,
           优先级 双边实测 > 单边估计 > 外推)
指标:
  la_src 分布, control_valid=0 帧数, 相邻帧 |Δdev| 均值/超大跳变次数.
用法: python tools/la_slide_test.py frames/20261210_105153_01 [MAX_SLIDE]
"""
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, 'znc2-20261202', 'tools'))
import track_port as tp            # noqa: E402

BAND = tp.TRACK_CONTROL_BAND_HALF
MAX_SLIDE = 24


def make_slider(max_slide):
    def _sample_mid(self, center):
        # 1) 先在原带内找 (与固件一致)
        for d in range(BAND + 1):
            for y in ([center] if d == 0 else [center + d, center - d]):
                if (y >= tp.TRACK_ROI_TOP) and (y < tp.TRACK_H) and self._mid_observed(y):
                    self.sample_last_src = int(self.mid_src[y])
                    return 1, int(self.mid_fixed[y]), int(self.half_width[y])
        # 2) 带内没有 -> 往外滑, 先双边实测, 再单边估计, 最后任意有效
        for want in (1, 2, -1):
            for d in range(BAND + 1, max_slide + 1):
                for y in (center - d, center + d):
                    if (y < tp.TRACK_ROI_TOP) or (y >= tp.TRACK_H):
                        continue
                    if not self._mid_observed(y):
                        continue
                    if (want != -1) and int(self.mid_src[y]) != want:
                        continue
                    self.sample_last_src = int(self.mid_src[y])
                    return 1, int(self.mid_fixed[y]), int(self.half_width[y])
        return 0, 0, 0
    return _sample_mid


def run(files, patched):
    port = tp.TrackPort()
    orig = tp.TrackPort._sample_mid
    if patched:
        tp.TrackPort._sample_mid = make_slider(MAX_SLIDE)
    try:
        devs, srcs, cvs = [], [], []
        for fn in files:
            f = port.process(tp.load_frame(fn))
            devs.append(int(f.dev))
            srcs.append(int(f.la_src))
            cvs.append(int(getattr(f, 'control_valid', 1)))
    finally:
        tp.TrackPort._sample_mid = orig
    return np.array(devs), np.array(srcs), np.array(cvs)


def report(tag, dev, src, cv):
    d = np.abs(np.diff(dev.astype(float)))
    big = int((d > 20).sum())
    print('  %-8s la_src 1:%3.0f%% 2:%3.0f%% 0/3:%3.0f%%  control_valid=0: %3.0f%%  '
          '|dDev| mean %5.2f  p90 %5.1f  jumps>20: %3d'
          % (tag,
             100.0 * (src == 1).mean(), 100.0 * (src == 2).mean(),
             100.0 * ((src == 0) | (src == 3)).mean(),
             100.0 * (cv == 0).mean(),
             d.mean(), np.percentile(d, 90), big))


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'frames', '20261210_105153_01')
    pat = os.path.join(d if os.path.isdir(d) else os.path.join(HERE, d), '*.pgm')
    files = sorted(glob.glob(pat))
    if not files:
        print('没找到帧: %s' % pat)
        return
    print('frames: %d   MAX_SLIDE=%d' % (len(files), MAX_SLIDE))
    dev0, src0, cv0 = run(files, False)
    dev1, src1, cv1 = run(files, True)
    report('基线', dev0, src0, cv0)
    report('滑动版', dev1, src1, cv1)
    # 被改动到的帧: 基线 la_src 无效的帧
    k = (src0 == 0) | (src0 == 3)
    if k.any():
        print('  基线 la 无效的 %d 帧里: dev 平均 |%+.1f| -> 滑动版 |%+.1f|'
              % (k.sum(), np.abs(dev0[k]).mean(), np.abs(dev1[k]).mean()))


if __name__ == '__main__':
    main()

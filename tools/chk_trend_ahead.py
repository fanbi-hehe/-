# -*- coding: utf-8 -*-
"""chk_trend_ahead.py -- 用移植版算 mid(la-30) 与 mid(la), 看新 trend 会是多少"""
import io
import sys

sys.path.insert(0, "tools")
sys.stdout.reconfigure(encoding="utf-8")
import replay_track as R  # noqa: E402

for p in sys.argv[1:]:
    img = R.read_pgm(p)
    fr = R.run_old(img, 59)
    print("==", p.split("\\")[-1])
    print("   dev=%+d  trend(旧)=%+d  la_src=%s" % (fr.dev, fr.trend, R.SRC_NAME[fr.la_src]))
    for y in (29, 45, 59, 89):
        print("   row %3d  mid %3d  src %s" % (y, fr.mid[y], R.SRC_NAME[fr.mid_src[y]]))
    d = fr.mid[29] - fr.mid[59]
    print("   -> trend(新, la-30) = %+d    (Kt+Kff 0.0014 -> %+.0f milli)" % (
        d, 0.0014 * 1000 * d))

import sys

sys.path.insert(0, "tools")
sys.stdout.reconfigure(encoding="utf-8")
import replay_track as R  # noqa: E402

for p in sys.argv[1:]:
    img = R.read_pgm(p)
    fr = R.run_old(img, 59)
    print("==", p.split("\\")[-1], " dev=%+d 旧trend=%+d" % (fr.dev, fr.trend))
    print("   row :", " ".join("%4d" % y for y in (19, 24, 29, 34, 39, 44, 49, 59)))
    print("   mid :", " ".join("%4d" % fr.mid[y] for y in (19, 24, 29, 34, 39, 44, 49, 59)))
    for span in (30, 40, 50):
        d = fr.mid[59 - span] - fr.mid[59]
        print("   span %2d (row %2d): trend %+4d  -> %+5.0f milli" % (
            span, 59 - span, d, 0.0014 * 1000 * d))

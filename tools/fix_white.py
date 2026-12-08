# -*- coding: utf-8 -*-
"""fix_white.py -- 全白直行的判据要按"十字的真实样子"改

原来的条件要求 track_measured_rows < 6, 但十字里近处那几行还是正常赛道(有边线),
实测行数不会那么低 -> 永远不触发. 真正在全白的是**前瞻带**:
  track_control_valid == 0   (前瞻带里没有实测中线)
  track_whiteout_rows 大     (整片白)
再要求白行 >= 8 是为了把"车跑飞了、画面全黑"排除掉(那时白行是 0, 应该走 LOST).
另外加 40 ms 连续确认, 单帧反光不生效.
"""
import io

CR = "\r\n"


def sub(t, old, new, tag):
    old = old.replace("\r\n", "\n").replace("\n", CR)
    new = new.replace("\r\n", "\n").replace("\n", CR)
    if new in t:
        print("  [skip] %s" % tag)
        return t
    if t.count(old) != 1:
        raise SystemExit("%s: anchor x%d" % (tag, t.count(old)))
    print("  [ok]   %s" % tag)
    return t.replace(old, new)


p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """        if((track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_ROWS) &&
           (0 == track_overexposed) &&
           (track_measured_rows < (uint8)TRACK_WHITE_STRAIGHT_MIN_ROWS) &&
           (0 != track_has_valid_path))
        {
            if(0 == track_white_since_ms) { track_white_since_ms = now; }
            if((now - track_white_since_ms) < (uint32)TRACK_WHITE_STRAIGHT_MAX_MS) { ws = 1; }
        }""",
        """        /* 判据要按十字的真实样子: 近处那几行还是正常赛道, 真正全白的是**前瞻带**.
         *   control_valid == 0  前瞻带里没有实测中线
         *   whiteout_rows  >= 8 整片白(把"跑飞了/全黑"排除: 那时白行是 0, 该走 LOST)
         * 再加 40 ms 连续确认, 单帧反光不生效. */
        if(((0 == track_control_valid) ||
            (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_ROWS)) &&
           (track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_MIN_ROWS) &&
           (0 == track_overexposed) &&
           (0 != track_has_valid_path))
        {
            uint32 held;

            if(0 == track_white_since_ms) { track_white_since_ms = now; }
            held = now - track_white_since_ms;
            if((held >= (uint32)TRACK_WHITE_STRAIGHT_CONFIRM_MS) &&
               (held <  (uint32)TRACK_WHITE_STRAIGHT_MAX_MS)) { ws = 1; }
        }""",
        "white condition")
io.open(p, "w", encoding="gbk", newline="").write(t)

p = "code/track.h"
h = io.open(p, encoding="gbk", newline="").read()
h = sub(h, "#define TRACK_WHITE_STRAIGHT_MIN_ROWS   (6U)",
        """#define TRACK_WHITE_STRAIGHT_MIN_ROWS   (8U)    /* 白行下限: 低于此说明是"黑的看不见", 该走 LOST */
#define TRACK_WHITE_STRAIGHT_CONFIRM_MS (40U)   /* 连续确认: 单帧反光不生效 */""",
        "MIN_ROWS 8 + CONFIRM")
io.open(p, "w", encoding="gbk", newline="").write(h)
print("done")

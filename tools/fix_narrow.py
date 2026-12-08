# -*- coding: utf-8 -*-
"""fix_narrow.py -- PCT 80->90, 扫描改从近往远(取最靠车的窄行做瞄准)"""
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


p = "code/track.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define TRACK_NARROW_PCT        (80)                    // w < 80% * k * 模型宽 记为窄行",
        """#define TRACK_NARROW_PCT        (90)                    // w < 90% * k * 模型宽 记为窄行.
                                                        // 现场实测 deficits: row 43 是 18%, row 30 是 12%,
                                                        // row 20 是 7% —— 取 90 能抓到漏斗段(rows 21~43).
                                                        // 曲里的可见弦也会窄, 所以 control 侧加了 |curv| 门槛. */""",
        "PCT 90")
io.open(p, "w", encoding="gbk", newline="").write(t)

p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """        for(y = (int16)TRACK_NARROW_ROW_LO; y <= (int16)track_lookahead_row; y ++)
        {""",
        """        /* 从近往远扫: 前几行就是漏斗口(最靠车), 瞄准点用它们 */
        for(y = (int16)track_lookahead_row; y >= (int16)TRACK_NARROW_ROW_LO; y --)
        {""",
        "scan near->far")
t = sub(t, """            track_narrow_rows ++;
            if(track_narrow_row > (uint8)y)      { track_narrow_row = (uint8)y; }
            if((0 == track_narrow_w) || ((uint8)w < track_narrow_w)) { track_narrow_w = (uint8)w; }
            if(mid_n < TRACK_NARROW_MID_ROWS)          // 从近往远扫, 前几行就是最靠车的
            {""",
        """            track_narrow_rows ++;
            if((255U == track_narrow_row) || ((uint8)y > track_narrow_row)) { track_narrow_row = (uint8)y; }
            if((0 == track_narrow_w) || ((uint8)w < track_narrow_w)) { track_narrow_w = (uint8)w; }
            if(mid_n < TRACK_NARROW_MID_ROWS)          // 从近往远扫, 前几行就是最靠车的
            {""",
        "narrow row = nearest")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")

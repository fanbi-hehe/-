# -*- coding: utf-8 -*-
"""patch_white_straight.py -- 全白直行(十字/大片白)

用户: "做一下全白直行, 我看看十字这样过行不行".
思路: 白区里中线没有意义, 与其让算法去"补"出一条可能是弯的线, 不如直接走直线;
      一旦实测行回来就立刻退回正常循迹. 不做元素层, 不动十字锁线(那些都还是关的).

track.c
  条件: 白行 >= 12, 未过曝, 且实测行 < 6  (有 6 行实测就说明路面回来了)
  动作: dev/norm/trend 归零, 状态保持 NORMAL, 速度不动
  防呆: 连续超过 1500 ms 就放弃, 交回原来的 LOST/停车逻辑(不能真的冲出赛道还在盲走)
  dev 的帧间限幅(6 px/帧)照常生效 -> 进白区的过渡是平滑的, 不会一帧把方向打平

control.c
  白区期间把 D 项清掉并复位速率跟踪器 —— 否则 dev 从 -40 被拉回 0 的过程会被
  微分项当成 300 px/s 的运动, 打出 ~50 milli 的假踢腿.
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


# ------------------------------------------------------------------ track.h
p = "code/track.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define TRACK_TREND_AHEAD       (1)",
        """/* ---- 2026-12-08: 全白直行(十字 / 大片白) -------------------------------
 * 白区里中线没有意义. 与其让它按单边补线去"补"出一条可能是弯的线, 不如直接走直线:
 *   条件  白行 >= ROWS, 未过曝, 且实测行 < MIN_ROWS (有一把实测行就说明路面回来了)
 *   动作  dev/norm/trend 归零, 状态保持 NORMAL, 速度不动
 *   防呆  连续超过 MAX_MS 就放弃, 交回原来的 LOST / 停车逻辑
 * dev 的帧间限幅(6 px/帧)照常生效, 所以进白区的过渡是平滑的. */
#define TRACK_WHITE_STRAIGHT_EN         (1)
#define TRACK_WHITE_STRAIGHT_ROWS       (12U)
#define TRACK_WHITE_STRAIGHT_MIN_ROWS   (6U)
#define TRACK_WHITE_STRAIGHT_MAX_MS     (1500U)
extern uint8 track_white_straight;                      // 1 = 本帧按全白直行处理

#define TRACK_TREND_AHEAD       (1)""",
        "white straight macros")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ track.c
p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()

t = sub(t, "uint8  track_fit_ok    = 0;",
        "uint8  track_fit_ok    = 0;\r\nuint8  track_white_straight = 0;\r\nstatic uint32 track_white_since_ms = 0;",
        "white vars")

t = sub(t, """    if(TRACK_PATH_LOST == track_path_state)
    {
        track_lost_flag = 1;
        track_path_hold_ms = 0;""",
        """    /* 2026-12-08: 全白直行. 放在状态机之后做最后覆盖: 白区里 dev/trend 归零,
     * 状态保持 NORMAL(速度照走), 一旦有实测行回来立刻退出. 超过 MAX_MS 放弃. */
#if (TRACK_WHITE_STRAIGHT_EN > 0)
    {
        uint8 ws = 0;

        if((track_whiteout_rows >= (uint8)TRACK_WHITE_STRAIGHT_ROWS) &&
           (0 == track_overexposed) &&
           (track_measured_rows < (uint8)TRACK_WHITE_STRAIGHT_MIN_ROWS) &&
           (0 != track_has_valid_path))
        {
            if(0 == track_white_since_ms) { track_white_since_ms = now; }
            if((now - track_white_since_ms) < (uint32)TRACK_WHITE_STRAIGHT_MAX_MS) { ws = 1; }
        }
        else
        {
            track_white_since_ms = 0;
        }

        if(0 != ws)
        {
            dev = 0;
            norm = 0;
            trend = 0;
            track_white_straight = 1;
            track_path_state = TRACK_PATH_NORMAL;
            track_path_confidence = 70;
            track_lost_flag = 0;
            track_last_evidence_ms = now;
        }
        else
        {
            track_white_straight = 0;
        }
    }
#endif

    if(TRACK_PATH_LOST == track_path_state)
    {
        track_lost_flag = 1;
        track_path_hold_ms = 0;""",
        "white straight override")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """    ctrl_dev_rate_update(dev_sample, dt_ms);""",
        """    if(0 != track_white_straight)
    {
        /* 2026-12-08: 全白直行期间把微分项清掉. 否则 dev 从 -40 被拉回 0 的过程
         * 会被当成 300 px/s 的运动, 打出 ~50 milli 的假踢腿, 正好把"直行"破坏掉. */
        ctrl_dev_rate_reset();
        dev_sample = 0;
    }
    ctrl_dev_rate_update(dev_sample, dt_ms);""",
        "white straight in control")
io.open(p, "w", encoding="gbk", newline="").write(t)

# --------------------------------------------------------------- cpu0 print
p = "user/cpu0_main.c"
c = io.open(p, encoding="gbk", newline="").read()
old = """                printf("D en=%u T=%d/1000 rate=%d px/s term=%d milli\\r\\n","""
new = """                printf("white_straight=%u (1=全白直行) white_rows=%u meas=%u\\r\\n",
                       (unsigned)track_white_straight, (unsigned)track_whiteout_rows,
                       (unsigned)track_measured_rows);
                printf("D en=%u T=%d/1000 rate=%d px/s term=%d milli\\r\\n","""
old = old.replace("\n", CR)
new = new.replace("\n", CR)
if new in c:
    print("  [skip] cpu0 print")
else:
    assert c.count(old) == 1, c.count(old)
    c = c.replace(old, new)
    io.open(p, "w", encoding="gbk", newline="").write(c)
    print("  [ok]   cpu0 print")
print("done")

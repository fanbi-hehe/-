# -*- coding: utf-8 -*-
"""patch_narrow.py -- 远处窄口提前瞄准

现场(2026_12_08_21_53_04 帧, 逐行量):
  w/model: rows 10~43 = 0.82~0.90, rows 50~110 = 1.07  -> 窄口从 row 45(500 mm) 开始
  窄口中心 = 80.5 px, 当前瞄准点 94 px -> 差 13 px(≈50 mm), 车要往左挪 50 mm
  原来 track_detect_narrow 只扫 rows 60~104(270~390 mm) —— 窄口压到车上才发现;
  而且 track_narrow_flag 只给显示用, 控制里一次都没用过.

改法:
  track.c  近场标尺 k = mean(w/model) over rows 65~105, 再往外扫到前瞻行,
           w < 80%*k*model 的行记窄行; 取最靠车那 6 行的中心做瞄准点.
  control.c 窄口在前方(窄行 < 前瞻行)且当前曲率不大时, 加一项
           weight * Kd * (窄口中心 - W/2), 上限 ±45 milli —— 与 P 同量纲, 随速归一.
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
t = sub(t, "#define TRACK_OBSTACLE_PCT      (60)",
        """/* ---- 2026-12-08: 远处窄口(设计窄道 / 杂物占道) ---------------------------
 * 现场一帧(逐行量): w/model 在 rows 10~43 是 0.82~0.90, rows 50~110 是 1.07
 * -> 窄口从 row 45(约 500 mm)开始, 窄口中心比当前瞄准点左 13 px(≈50 mm)。
 * 原来的 track_detect_narrow 只扫 rows 60~104(270~390 mm), 窄口压到车上才发现;
 * 而且 track_narrow_flag 只给显示用, 控制从没用过 —— 这就是"来不及拐"。
 * 现在: 近场求标尺 k = mean(w/model), 往外扫到前瞻行, w < PCT%*k*model 记窄行,
 * 取最靠车那几行的中心当瞄准点。 */
#define TRACK_NARROW_ROW_LO     (18)                    // 往外扫到这一行
#define TRACK_NARROW_PCT        (80)                    // w < 80% * k * 模型宽 记为窄行
#define TRACK_NARROW_MIN_ROWS   (4U)                    // 至少这么多窄行才算数
#define TRACK_NARROW_MID_ROWS   (6U)                    // 取最靠车的几行求中心
#define TRACK_OBSTACLE_PCT      (60)""",
        "narrow macros")
t = sub(t, "extern int8   track_obstacle_side;",
        """extern uint8  track_narrow_rows;                        // 本帧窄行数
extern int16  track_narrow_mid;                         // 窄口中心 x (px)
extern uint8  track_narrow_row;                         // 最靠车的窄行(255 = 无)
extern uint8  track_narrow_w;                           // 最窄那行的实测宽
extern int8   track_obstacle_side;""",
        "narrow externs")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ track.c
p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()

t = sub(t, "int8  track_obstacle_side       = 0;",
        """uint8  track_narrow_rows       = 0;
int16  track_narrow_mid        = TRACK_W / 2;
uint8  track_narrow_row        = 255;
uint8  track_narrow_w          = 0;
int8  track_obstacle_side       = 0;""",
        "narrow vars")

t = sub(t, """static void track_detect_narrow (void)
{
    int16 y;
    uint8 narrow_rows = 0;
    uint8 left_rows   = 0;                      // 行宽变窄且是左边往右压
    uint8 right_rows  = 0;                      // 行宽变窄且是右边往左压

    track_narrow_flag   = 0;
    track_obstacle_side = 0;
""",
        """static void track_detect_narrow (void)
{
    int16 y;
    uint8 narrow_rows = 0;
    uint8 left_rows   = 0;                      // 行宽变窄且是左边往右压
    uint8 right_rows  = 0;                      // 行宽变窄且是右边往左压
    int32 mid_sum     = 0;
    uint8 mid_n       = 0;
    float k_sum       = 0.0f;
    uint8 k_n         = 0;
    float k           = 1.0f;

    track_narrow_flag   = 0;
    track_obstacle_side = 0;
    track_narrow_rows   = 0;
    track_narrow_mid    = TRACK_W / 2;
    track_narrow_row    = 255;
    track_narrow_w      = 0;
""",
        "narrow fn head")

# 在函数末尾(narrow_flag 判定之后)补远场扫描
t = sub(t, """    if(narrow_rows >= TRACK_OBSTACLE_ROWS)
    {
        track_narrow_flag = 1;
        if(left_rows > right_rows)
        {
            track_obstacle_side = -1;           // 障碍在左侧
        }
        else if(right_rows > left_rows)
        {
            track_obstacle_side = 1;            // 障碍在右侧
        }
    }
}""",
        """    if(narrow_rows >= TRACK_OBSTACLE_ROWS)
    {
        track_narrow_flag = 1;
        if(left_rows > right_rows)
        {
            track_obstacle_side = -1;           // 障碍在左侧
        }
        else if(right_rows > left_rows)
        {
            track_obstacle_side = 1;            // 障碍在右侧
        }
    }

    /* 2026-12-08: 远场窄口. 近场(rows 65~105)求标尺 k = mean(w/model),
     * 往外扫到前瞻行, w < PCT%*k*model 的行记窄行; 取最靠车那几行的中心当瞄准点.
     * 这一步是为了"提前" —— 上面那段只扫 60~104 行, 窄口压到车上才开始判. */
    for(y = 65; y < (int16)(TRACK_H - 15); y ++)
    {
        uint16 mw = (uint16)((uint16)track_half_width[y] * 2U);

        if((0 == track_edge_valid[y]) || (mw < 20U)) { continue; }
        if(track_right[y] <= track_left[y])          { continue; }
        k_sum += (float)((int16)track_right[y] - (int16)track_left[y]) / (float)mw;
        k_n ++;
    }
    if(k_n >= 8U)
    {
        k = k_sum / (float)k_n;

        for(y = (int16)TRACK_NARROW_ROW_LO; y <= (int16)track_lookahead_row; y ++)
        {
            uint16 mw = (uint16)((uint16)track_half_width[y] * 2U);
            uint16 thr_w;
            int16  w;

            if((0 == track_edge_valid[y]) || (mw < 20U))                  { continue; }
            if((TRACK_MID_BOTH_MEASURED != track_mid_src[y]) &&
               (TRACK_MID_SINGLE_ESTIMATED != track_mid_src[y]))          { continue; }
            w = (int16)track_right[y] - (int16)track_left[y];
            if(w <= 10)                                                   { continue; }
            thr_w = (uint16)((float)mw * k * (float)TRACK_NARROW_PCT / 100.0f);
            if((uint16)w >= thr_w)                                        { continue; }

            track_narrow_rows ++;
            if(track_narrow_row > (uint8)y)      { track_narrow_row = (uint8)y; }
            if((0 == track_narrow_w) || ((uint8)w < track_narrow_w)) { track_narrow_w = (uint8)w; }
            if(mid_n < TRACK_NARROW_MID_ROWS)          // 从近往远扫, 前几行就是最靠车的
            {
                mid_sum += (int32)track_mid_fixed[y];
                mid_n ++;
            }
        }

        if((track_narrow_rows >= TRACK_NARROW_MIN_ROWS) && (mid_n > 0U))
        {
            track_narrow_flag = 1;
            track_narrow_mid  = (int16)(mid_sum / (int32)mid_n);
            if(0 == track_obstacle_side)
            {
                /* 谁往里缩得多就是障碍在哪侧(供显示/后续用) */
                int16 dl = (int16)track_left[(uint8)track_narrow_row]  - (int16)track_left[65];
                int16 dr = (int16)track_right[(uint8)track_narrow_row] - (int16)track_right[65];

                if(dl >  TRACK_OBSTACLE_EDGE) { track_obstacle_side = -1; }
                else if(dr < -TRACK_OBSTACLE_EDGE) { track_obstacle_side = 1; }
            }
        }
    }
}""",
        "narrow far scan")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.h
p = "code/control.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define CTRL_LA2_GAIN_DEFAULT   (1.00f)",
        """/* ---- 2026-12-08: 窄口提前瞄准 ---------------------------------------------
 * 窄口在前方(窄行比前瞻行还远)时, 加一项 weight*Kd*(窄口中心 - W/2).
 * 与 P 同量纲(都是 Kd*px), 所以随速归一, 不用另标定; 上限 ±45 milli.
 * 依据: 现场一帧窄口中心比瞄准点左 13 px(≈50 mm), 而车到 500 mm 才发现. */
#define CTRL_NARROW_ENABLE      (1)
#define CTRL_NARROW_WEIGHT      (0.60f)
#define CTRL_NARROW_MAX         (0.045f)
#define CTRL_LA2_GAIN_DEFAULT   (1.00f)""",
        "control narrow macros")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """            dev_gain = (1U == (uint8)track_debug_la_src) ? 1.0f : ctrl_la2_gain;
            target_ratio = ((ctrl_dev_kp * ctrl_dev_f + dev_rate_term) * dev_gain +""",
        """            dev_gain = (1U == (uint8)track_debug_la_src) ? 1.0f : ctrl_la2_gain;
            /* 2026-12-08: 窄口提前瞄准. 只有"窄口比前瞻行还远"才算提前量;
             * 曲率大时不给(那是弯, 交给 P/trend, 否则两处领先量叠加会甩). */
            narrow_term = 0.0f;
#if CTRL_NARROW_ENABLE
            if((0 != track_narrow_flag) && (track_narrow_row < track_lookahead_row) &&
               ((0 == track_fit_ok) || (track_fit_curv > -(int16)120)) &&
               ((0 == track_fit_ok) || (track_fit_curv <  (int16)120)))
            {
                narrow_term = CTRL_NARROW_WEIGHT * ctrl_dev_kp *
                              (float)(track_narrow_mid - (TRACK_W / 2));
                narrow_term = ctrl_clampf(narrow_term, -CTRL_NARROW_MAX, CTRL_NARROW_MAX);
            }
#endif
            target_ratio = ((ctrl_dev_kp * ctrl_dev_f + dev_rate_term) * dev_gain +
                            narrow_term +""",
        "narrow bias in law")
t = sub(t, "    float dev_gain;", "    float dev_gain;\r\n    float narrow_term;", "narrow_term var")
io.open(p, "w", encoding="gbk", newline="").write(t)

# --------------------------------------------------------------- cpu0 print
p = "user/cpu0_main.c"
c = io.open(p, encoding="gbk", newline="").read()
old = """                printf("seg near=%d far=%d S=%u (符号相反=拐点/S 弯)\\r\\n",
                       (int)track_fit_curv_near, (int)track_fit_curv_far,
                       (unsigned)track_fit_s);"""
new = old + """
                printf("narrow=%u rows=%u mid=%d row=%u w=%u\\r\\n",
                       (unsigned)track_narrow_flag, (unsigned)track_narrow_rows,
                       (int)track_narrow_mid, (unsigned)track_narrow_row,
                       (unsigned)track_narrow_w);"""
old = old.replace("\n", CR)
new = new.replace("\n", CR)
if new in c:
    print("  [skip] cpu0 narrow print")
else:
    assert c.count(old) == 1, c.count(old)
    c = c.replace(old, new)
    io.open(p, "w", encoding="gbk", newline="").write(c)
    print("  [ok]   cpu0 narrow print")
print("done")

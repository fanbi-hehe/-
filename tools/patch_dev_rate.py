# -*- coding: utf-8 -*-
"""patch_dev_rate.py -- 给基础转向环加 dev 速率(真微分)项

改动:
  code/control.h   : CTRL_DEV_RATE_* 常量 + 4 个接口原型
  code/control.c   : alpha-beta 速率估计器 + 定律里加 Kd*T*dev_rate + 访问器
  user/cpu0_main.c : `4` 开关, `{`/`}` 调 T, `e` 快照多一行 D
  code/link_wifi.c : osc ch9 target_l -> dev_rate

全部按 GBK + CRLF 原样回写. 幂等: 已经打过就跳过.
"""
import io
import sys

ROOT = "."


def load(p):
    return io.open(p, encoding="gbk", newline="").read()


def save(p, s):
    io.open(p, "w", encoding="gbk", newline="").write(s)


def norm(s):
    return s.replace("\r\n", "\n").replace("\n", CR)


def sub(text, old, new, path, tag):
    old, new = norm(old), norm(new)
    if new in text:
        print("  [skip] %-22s %s" % (tag, path))
        return text
    n = text.count(old)
    if n != 1:
        raise SystemExit("anchor x%d in %s (%s)" % (n, path, tag))
    print("  [ok]   %-22s %s" % (tag, path))
    return text.replace(old, new)


CR = "\r\n"


def crlf(s):
    return s.replace("\n", CR)


# ---------------------------------------------------------------- control.h
p = ROOT + "/code/control.h"
t = load(p)

anchor = '#define CTRL_DEV_KP_REF_MM      (403.0f)    // REF_ROW 到车头的距离(mm), 来自实测行->距离表'
block = anchor + crlf("""

/* ---- 2026-12-08: dev 速率(真微分)项 --------------------------------------
 * 基础环原来只有"位置 P": ratio = Kd*dev + (Kt+Kff)*trend, 一个微分项都没有。
 * 按 osc CSV 做闭环辨识 (tools/osc_loop_id.py): 包络衰减率 ~0 1/s, 阻尼比 0.005,
 * 也就是闭环极点被贴在虚轴上 —— 出弯被激一下, 就以 0.75~0.89 Hz 一直摆下去,
 * 振幅 +-14 px 不收敛 (22.5~27.4 s 那段 5 s 里峰峰值一点没降)。
 * 转折: trend 与 dev 的相位差只有 -8 deg(同相), 所以 Kt+Kff 那 0.0014 只是又一份
 * 比例增益, 不是阻尼 —— 这就是"调 Kd 怎么调都画龙"的原因: P 只能挪 f0, 改不了阻尼
 * (0.0025 -> 0.0020 之所以"有效", 是把 f0 从 1.1 Hz 挪到 0.85 Hz, 不是把摆压住了)。
 *
 * 差速车的横向对象是二阶(转向量 -> 横向加速度), 所以补一个超前项:
 *     ratio = Kd*dev + Kd*T*dev_rate + (Kt*trend + Kff*trend) + curv_ff
 * T = 超前时间(s), 与车速无关(和 Kd 一起绑定, 随速衰减同时作用).
 * 二阶系统 zeta = T*omega_n/2, 实测 omega_n = 2*pi*0.85 = 5.34 rad/s:
 *     T = 0.15 -> zeta 0.40     T = 0.25 -> 0.67     T = 0.35 -> 0.93
 * 默认 0.25。`4` 开关, `{`/`}` 每次 -/+ 0.05 s。
 *
 * dev_rate 用 alpha-beta 跟踪器从原始 dev 估, 不再"二次滤波再差分"(两级滤波相位对不上):
 *     pos += rate*dt;  err = dev - pos;  pos += A*err;  rate += B*err/dt
 * A=0.55 / B=0.16 (临界阻尼附近). 噪声折算到速率约 10 px/s, 乘 Kd*T 是 5 个千分,
 * 相对直道 |turn|=28 是 18%, 且在 slew 限幅(0.07/20ms)内, 不会打轮。 */
#define CTRL_DEV_RATE_ENABLE    (1)
#define CTRL_DEV_RATE_T         (0.25f)
#define CTRL_DEV_RATE_T_MIN     (0.00f)
#define CTRL_DEV_RATE_T_MAX     (0.60f)
#define CTRL_DEV_RATE_T_STEP    (0.05f)
#define CTRL_DEV_RATE_MAX       (250.0f)   /* px/s: 微分输入限幅, 防 la_src 切换的 dev 台阶打飞 */
#define CTRL_DEV_TRK_A          (0.55f)
#define CTRL_DEV_TRK_B          (0.16f)""")
t = sub(t, anchor, block, p, "CTRL_DEV_RATE_*")

anchor = "int16 control_get_ratio_slew_milli(void);"
line = anchor + crlf("""
void  control_toggle_dev_rate(void);          /* 2026-12-08: `4` dev 速率项开关 */
uint8 control_get_dev_rate_en(void);
void  control_adjust_dev_rate_t(int16 dir);   /* `{` / `}` */
int16 control_get_dev_rate_t_x1000(void);
int16 control_get_dev_rate(void);             /* px/s, 跟踪器输出(示波器 ch9) */
int16 control_get_dev_rate_term_milli(void);  /* 速率项折算成的 ratio 千分 */""")
t = sub(t, anchor, line, p, "prototypes")
save(p, t)

# ---------------------------------------------------------------- control.c
p = ROOT + "/code/control.c"
t = load(p)

anchor = "static int16  ctrl_ratio_raw_milli = 0;   // V5.4.2: 限幅前目标比例"
line = anchor + crlf("""static uint8  ctrl_dev_rate_en   = CTRL_DEV_RATE_ENABLE;  // 2026-12-08: dev 速率项
static float  ctrl_dev_rate_t    = CTRL_DEV_RATE_T;       // 超前时间 s
static float  ctrl_dev_trk_pos   = 0.0f;                  // alpha-beta 位置估计
static float  ctrl_dev_trk_rate  = 0.0f;                  // alpha-beta 速率估计 px/s
static int16  ctrl_dev_rate_out  = 0;
static int16  ctrl_dev_rate_milli = 0;                    // 速率项折算成 ratio 千分(调试)""")
t = sub(t, anchor, line, p, "statics")

anchor = """static void ctrl_dev_kp_bind (void)
{
    float dist = ctrl_la_distance_mm(track_lookahead_row);

    if(dist < 1.0f) { dist = 1.0f; }
    ctrl_dev_kp = ctrl_dev_kp_ref * (CTRL_DEV_KP_REF_MM / dist) * ctrl_gain_speed_scale();
}"""
line = anchor + crlf("""

/* 2026-12-08: dev 速率估计 (alpha-beta). 推导见 control.h CTRL_DEV_RATE_* 注释.
 * 输出 ctrl_dev_rate_out (px/s), 供 Kd*T 超前项使用. */
static void ctrl_dev_rate_update (int16 dev, uint32 dt_ms)
{
    float dt = (float)dt_ms / 1000.0f;
    float err;

    if(dt < 0.001f) { dt = 0.001f; }
    ctrl_dev_trk_pos += ctrl_dev_trk_rate * dt;
    err = (float)dev - ctrl_dev_trk_pos;
    ctrl_dev_trk_pos  += CTRL_DEV_TRK_A * err;
    ctrl_dev_trk_rate += CTRL_DEV_TRK_B * err / dt;
    if(ctrl_dev_trk_rate >  CTRL_DEV_RATE_MAX) { ctrl_dev_trk_rate =  CTRL_DEV_RATE_MAX; }
    if(ctrl_dev_trk_rate < -CTRL_DEV_RATE_MAX) { ctrl_dev_trk_rate = -CTRL_DEV_RATE_MAX; }
    ctrl_dev_rate_out = ctrl_round_i16(ctrl_dev_trk_rate);
}

static void ctrl_dev_rate_reset (void)
{
    ctrl_dev_trk_pos  = 0.0f;
    ctrl_dev_trk_rate = 0.0f;
    ctrl_dev_rate_out = 0;
}""")
t = sub(t, anchor, line, p, "rate estimator")

# 局部变量
anchor = """    float target_ratio;
    float filter_alpha;"""
line = """    float target_ratio;
    float filter_alpha;
    float dev_rate_term;"""
t = sub(t, anchor, line, p, "local var")

# IDLE 复位
anchor = """        ctrl_dev_f = 0.0f;
        ctrl_trend_f = 0.0f;
        ctrl_element_active_last = 0;"""
line = """        ctrl_dev_f = 0.0f;
        ctrl_trend_f = 0.0f;
        ctrl_dev_rate_reset();
        ctrl_element_active_last = 0;"""
t = sub(t, anchor, line, p, "idle reset")

# 每帧更新速率 + 算超前项
anchor = """    if(0 == ctrl_base_cmd)
    {
        path_state = TRACK_PATH_LOST;
    }"""
line = """    /* 2026-12-08: 速率估计每帧都跑(不管 path_state), 保证 `4` 打开时速率已经收敛;
     * 转向使用只在 NORMAL/RECOVERY/WHITEOUT 分支里做. */
    ctrl_dev_rate_update(dev_sample, dt_ms);
    dev_rate_term = (0 != ctrl_dev_rate_en) ?
                    (ctrl_dev_kp * ctrl_dev_rate_t * (float)ctrl_dev_rate_out) : 0.0f;
    ctrl_dev_rate_milli = ctrl_round_i16(dev_rate_term * 1000.0f);

""" + anchor
t = sub(t, anchor, line, p, "rate update call")

# 定律
anchor = """            target_ratio = (ctrl_dev_kp * ctrl_dev_f + ctrl_trend_kp * ctrl_trend_f +
                            ctrl_trend_ff * (float)track_trend +
                            ctrl_curv_ff_term()) * ctrl_steer_sign;"""
line = """            /* 2026-12-08: + dev_rate_term = Kd*T*d(dev)/dt —— 补掉这根环上唯一的阻尼.
             * 符号与 Kd 同向: P 是负反馈(dev 正 -> 往正打), 速率项在 dev 继续变大时多打一点,
             * 相当于提前收手, 这是超前, 不是正反馈. */
            target_ratio = (ctrl_dev_kp * ctrl_dev_f + dev_rate_term +
                            ctrl_trend_kp * ctrl_trend_f +
                            ctrl_trend_ff * (float)track_trend +
                            ctrl_curv_ff_term()) * ctrl_steer_sign;"""
t = sub(t, anchor, line, p, "law")

# 访问器
anchor = "int16 control_get_curv_ff_x10000 (void) { return ctrl_round_i16(ctrl_curv_ff_gain * 10000.0f); }"
line = anchor + crlf("""

void control_toggle_dev_rate (void)
{
    ctrl_dev_rate_en = (0 == ctrl_dev_rate_en) ? 1 : 0;
}
uint8 control_get_dev_rate_en (void) { return ctrl_dev_rate_en; }
void control_adjust_dev_rate_t (int16 dir)
{
    ctrl_dev_rate_t = ctrl_clampf(ctrl_dev_rate_t + (float)dir * CTRL_DEV_RATE_T_STEP,
                                  CTRL_DEV_RATE_T_MIN, CTRL_DEV_RATE_T_MAX);
}
int16 control_get_dev_rate_t_x1000 (void) { return ctrl_round_i16(ctrl_dev_rate_t * 1000.0f); }
int16 control_get_dev_rate (void) { return ctrl_dev_rate_out; }
int16 control_get_dev_rate_term_milli (void) { return ctrl_dev_rate_milli; }""")
t = sub(t, anchor, line, p, "accessors")
save(p, t)

# -------------------------------------------------------------- cpu0_main.c
p = ROOT + "/user/cpu0_main.c"
t = load(p)

anchor = """            else if(ch == '5')
            {
                track_ring_set_dir((int8)(-track_ring_get_dir()));
                printf("ring dir=%d\\r\\n", (int)track_ring_get_dir());
            }"""
line = anchor + crlf("""            else if(ch == '4')                                  // 2026-12-08: dev 速率(微分)项开关
            {
                control_toggle_dev_rate();
                printf("dev_rate=%u T=%d/1000 rate=%d px/s\\r\\n",
                       (unsigned)control_get_dev_rate_en(),
                       (int)control_get_dev_rate_t_x1000(), (int)control_get_dev_rate());
            }
            else if(ch == '{')
            {
                control_adjust_dev_rate_t(-1);
                printf("dev_rate T=%d/1000 (zeta ~= T*5.34/2)\\r\\n", (int)control_get_dev_rate_t_x1000());
            }
            else if(ch == '}')
            {
                control_adjust_dev_rate_t(+1);
                printf("dev_rate T=%d/1000 (zeta ~= T*5.34/2)\\r\\n", (int)control_get_dev_rate_t_x1000());
            }""")
t = sub(t, anchor, line, p, "keys 4 { }")

anchor = """                printf("V542 w_est=%u la_src=%u dev_step=%u wfol_decay_ms=%u\\r\\n",
                       (unsigned)track_debug_w_est, (unsigned)track_debug_la_src,
                       (unsigned)TRACK_DEV_STEP_MAX, (unsigned)TRACK_WFOL_TREND_DECAY_MS);"""
line = anchor + crlf("""                printf("D en=%u T=%d/1000 rate=%d px/s term=%d milli\\r\\n",
                       (unsigned)control_get_dev_rate_en(),
                       (int)control_get_dev_rate_t_x1000(),
                       (int)control_get_dev_rate(),
                       (int)control_get_dev_rate_term_milli());""")
t = sub(t, anchor, line, p, "e snapshot")
save(p, t)

# --------------------------------------------------------------- link_wifi.c
p = ROOT + "/code/link_wifi.c"
t = load(p)
anchor = "        link_osc[9]  = (float)control_get_target_l_x10();       /* 目标左轮 x10 */"
line = ("        link_osc[9]  = (float)control_get_dev_rate();           /* 2026-12-08: dev 速率(微分项输入) px/s;\r\n"
        "                                                                  * target_l 可由 ch6(基准) + ch2(比例) 反算, 不必单占一通道 */")
t = sub(t, anchor, line, p, "osc ch9")
save(p, t)

print("done")

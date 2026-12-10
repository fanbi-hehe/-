# -*- coding: utf-8 -*-
"""patch_precross.py -- 十字前置(PRE_CROSS), 纯元素层.

边界: track.c 一行不动, control.c 的基础转向律那一行不动.
只做三件事:
  1) element.h : ELEMENT_STATE_PRECROSS + 一组宏
  2) element.c : PRE_CROSS 状态 + 按 dev 比例的转向偏置(pre_cross_bias)
  3) control.c : bias 闸门细分 —— 环岛仍被 CTRL_ELEMENT_BIAS_EN=0 挡住, 十字放行
GBK + CRLF.
"""
import io

H = r'code\element.h'
C = r'code\element.c'
T = r'code\control.c'


def rd(p):
    return io.open(p, 'r', encoding='gbk', newline='').read().replace('\r\n', '\n')


def wr(p, s):
    io.open(p, 'w', encoding='gbk', newline='').write(s.replace('\n', '\r\n'))


def sub(s, old, new, tag):
    if new in s:
        print('  %s: 已有, 跳过' % tag)
        return s
    if old not in s:
        raise SystemExit('  %s: 找不到锚点' % tag)
    print('  %s: ok' % tag)
    return s.replace(old, new, 1)


# ------------------------------------------------------------------ element.h
STATE_OLD = '#define ELEMENT_STATE_RING          (2U)        // 环岛窗口（几何失效中）'
STATE_NEW = (
    '#define ELEMENT_STATE_RING          (2U)        // 环岛窗口（几何失效中）\n'
    '#define ELEMENT_STATE_PRECROSS      (3U)        // [V5.41] 十字前置：远处已看到白带, 近端仍是正常赛道')

MACRO_ANCHOR = '//====================================================3. 执行量========================================================='
MACRO_BLOCK = '''/* ===== [V5.41] 十字前置（PRE_CROSS）：只读 track_* 观测值, 不改 track.c 一行 =====
 *
 * 问题(2026-12-10 用户观察 + 10:47 osc 实测):
 *   十字前有弯, 车还没拐到位就进白区; 白区里 track.c 的"全白直行"把 dev 归零
 *   (= 保持当前航向), 于是把那个"歪的航向"原样带过整个十字 -> 出十字更歪。
 *   实测: 进白区前 320 ms, dev 卡在 +58、turn 卡在 160、la_src=2 恒定不变,
 *         即"车以固定偏移跟着弯走"; 而 open_rows 早就 >=18, 涨到 37~61 才进白区。
 *   这一段 0.3~0.6 s 以前完全没用上。
 *
 * 做法: 远处白带出现、近端还是双边实测时进 PRE_CROSS, 给一路
 *       steer_bias = dev * GAIN_MILLI / 1000  (milli, 正 = 右转)
 *       相当于在原有 Kd*dev 之外再补一份比例项, 把"回正"提前。
 *       白区真出现后偏置再保持 HOLD_MS 然后线性淡出, 然后交给 track 的直行穿过去。
 *
 * GAIN_MILLI = 1000 -> 额外 1.000 milli/px = 额外 0.0010/px,
 *   即 Kd 由 0.0020 临时变 0.0030 (x1.5)。要更早拐就往上调, 太冲就往下降。 */
#define ELEMENT_PRECROSS_EN             (1)     /* 0 = 完全回到改之前的行为 */
#define ELEMENT_PRECROSS_OPEN_ROWS      (18U)   /* 远处白带张开行数达此值 -> 认为十字在前面 */
#define ELEMENT_PRECROSS_MAX_MS         (700U)  /* 预对正最长持续 */
#define ELEMENT_PRECROSS_GAIN_MILLI     (1000)  /* 偏置 = dev * 此值 / 1000 (milli/px) */
#define ELEMENT_PRECROSS_DEV_MAX        (45)    /* dev 限幅(px): 弯道残留的大值打折, 免得过冲 */
#define ELEMENT_PRECROSS_BIAS_MAX       (300)   /* 偏置绝对值上限(milli), 和环岛的 +-100 一个量级之上 */
#define ELEMENT_PRECROSS_BASE_SCALE     (92U)   /* 预对正期间的速度百分比 */
#define ELEMENT_CROSS_BIAS_HOLD_MS      (250U)  /* 进白区后偏置再保持多久 */
#define ELEMENT_CROSS_BIAS_DECAY_MS     (300U)  /* 之后线性淡出的时长 */

'''

# ------------------------------------------------------------------ element.c
STATIC_OLD = 'static uint8  el_lost_r       = 0;                              // 带内右边界"非实测"行数'
STATIC_NEW = '''static uint8  el_lost_r       = 0;                              // 带内右边界"非实测"行数
#if (ELEMENT_PRECROSS_EN > 0)
static uint8  el_pre_active   = 0;                              // [V5.41] 1 = PRE_CROSS 进行中
static uint32 el_pre_ms       = 0;                              // PRE_CROSS 起点
static int16  el_pre_bias     = 0;                              // 进白区那一刻锁存的偏置
static uint32 el_pre_hold_ms  = 0;                              // 锁存时刻
static uint8  el_pre_hold     = 0;                              // 1 = 白区里正在保持/淡出偏置
#endif'''

FUNC_ANCHOR = '''//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进入元素窗口
//-------------------------------------------------------------------------------------------------------------------'''

FUNC_BLOCK = '''#if (ELEMENT_PRECROSS_EN > 0)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PRE_CROSS 的转向偏置: 按当前 dev 的比例给 (milli)
// 返回参数     int16            正 = 右转
// 备注信息     只读 track_dev, 不改任何观测值. dev 先限幅再乘增益, 弯道残留的大值打折。
//-------------------------------------------------------------------------------------------------------------------
static int16 el_precross_bias (void)
{
    int16 d = track_dev;
    int32 v;

    if(d >  (int16)ELEMENT_PRECROSS_DEV_MAX) { d =  (int16)ELEMENT_PRECROSS_DEV_MAX; }
    if(d < -(int16)ELEMENT_PRECROSS_DEV_MAX) { d = -(int16)ELEMENT_PRECROSS_DEV_MAX; }

    v = ((int32)d * (int32)ELEMENT_PRECROSS_GAIN_MILLI) / 1000;
    if(v >  (int32)ELEMENT_PRECROSS_BIAS_MAX) { v =  (int32)ELEMENT_PRECROSS_BIAS_MAX; }
    if(v < -(int32)ELEMENT_PRECROSS_BIAS_MAX) { v = -(int32)ELEMENT_PRECROSS_BIAS_MAX; }
    return (int16)v;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     本帧要注入的偏置（PRE_CROSS 实时算 / 白区里锁存后再淡出）
//-------------------------------------------------------------------------------------------------------------------
static int16 el_precross_bias_out (uint32 now_ms)
{
    if(0 != el_pre_active)
    {
        return el_precross_bias();
    }
    if(0 != el_pre_hold)
    {
        uint32 held = now_ms - el_pre_hold_ms;

        if(held <= (uint32)ELEMENT_CROSS_BIAS_HOLD_MS)
        {
            return el_pre_bias;
        }
        if(held <= (uint32)(ELEMENT_CROSS_BIAS_HOLD_MS + ELEMENT_CROSS_BIAS_DECAY_MS))
        {
            int32 left = (int32)(ELEMENT_CROSS_BIAS_HOLD_MS + ELEMENT_CROSS_BIAS_DECAY_MS - held);
            return (int16)(((int32)el_pre_bias * left) / (int32)ELEMENT_CROSS_BIAS_DECAY_MS);
        }
        el_pre_hold = 0;
        el_pre_bias = 0;
    }
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PRE_CROSS 判据推进
// 备注信息     进入: 远处白带已张开(open_rows >= 阈值) 且 近端仍是双边实测 (排除环岛/整片白)。
//              退出: 条件消失 / 超时 / 真进白区(交给 el_enter 那条路, 同时锁存偏置)。
//              不使用 el_state, 完全旁挂, 不碰原有状态机。
//-------------------------------------------------------------------------------------------------------------------
static void el_precross_step (uint32 now_ms, uint8 running, uint8 present)
{
    uint8 want;

    if(0 == running)
    {
        el_pre_active  = 0;
        el_pre_ms      = 0;
        el_pre_hold    = 0;
        el_pre_bias    = 0;
        return;
    }

    want = (uint8)((track_open_rows >= (uint8)ELEMENT_PRECROSS_OPEN_ROWS) &&
                   (TRACK_MID_BOTH_MEASURED == track_debug_la_src));

    if(0 != el_pre_hold)
    {
        /* 白区已到, 正在保持/淡出; 到时间就清掉 */
        if((now_ms - el_pre_hold_ms) >=
           (uint32)(ELEMENT_CROSS_BIAS_HOLD_MS + ELEMENT_CROSS_BIAS_DECAY_MS))
        {
            el_pre_hold = 0;
            el_pre_bias = 0;
        }
        return;
    }

    if(0 != present)
    {
        /* 真进白区: 锁存当前偏置, 交给后面的保持/淡出 */
        if(0 != el_pre_active)
        {
            el_pre_bias    = el_precross_bias();
            el_pre_hold_ms = now_ms;
            el_pre_hold    = 1;
            el_pre_active  = 0;
        }
        return;
    }

    if(0 == want)
    {
        el_pre_active = 0;
        el_pre_ms     = 0;
        return;
    }
    if(0 == el_pre_active)
    {
        el_pre_active = 1;
        el_pre_ms     = now_ms;
    }
    else if((now_ms - el_pre_ms) >= (uint32)ELEMENT_PRECROSS_MAX_MS)
    {
        el_pre_active = 0;                      /* 超时, 重新等下一次 */
        el_pre_ms     = now_ms;
    }
}
#endif

'''

RESET_OLD = '''    el_lost_l       = 0;
    el_lost_r       = 0;
'''
RESET_NEW = '''    el_lost_l       = 0;
    el_lost_r       = 0;
#if (ELEMENT_PRECROSS_EN > 0)
    el_pre_active   = 0;
    el_pre_ms       = 0;
    el_pre_bias     = 0;
    el_pre_hold_ms  = 0;
    el_pre_hold     = 0;
#endif
'''

STEP_OLD = '''    el_band_scan();
    present   = el_invalid_present();
    recovered = el_recovered();
'''
STEP_NEW = '''    el_band_scan();
    present   = el_invalid_present();
    recovered = el_recovered();
#if (ELEMENT_PRECROSS_EN > 0)
    el_precross_step(now_ms, running, present);
#endif
'''

NORMAL_OFF_OLD = '''        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
        return;
    }
'''
NORMAL_OFF_NEW = '''        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
#if (ELEMENT_PRECROSS_EN > 0)
        el_pre_active = 0;
        el_pre_hold   = 0;
        el_pre_bias   = 0;
#endif
        return;
    }
'''

PUB_OLD = '''    element_guidance.steer_bias = 0;                         /* 非环岛一律不给偏置 */
    element_guidance.state = el_state;
    element_guidance.type  = el_type;
    element_guidance.dir   = el_dir;
'''
PUB_NEW = '''    element_guidance.steer_bias = 0;                         /* 非环岛一律不给偏置 */
    element_guidance.state = el_state;
    element_guidance.type  = el_type;
    element_guidance.dir   = el_dir;
#if (ELEMENT_PRECROSS_EN > 0)
    {
        /* [V5.41] 十字前置/白区前半段的偏置: 只在这里给, 环岛那条路完全不碰 */
        int16 pre_bias = el_precross_bias_out(now_ms);
        if(0 != pre_bias)
        {
            element_guidance.steer_bias = pre_bias;
        }
    }
#endif
'''

TAIL_OLD = '''    else
    {
        element_guidance.active     = 0;
        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
    }
}'''
TAIL_NEW = '''    else
#if (ELEMENT_PRECROSS_EN > 0)
    if(0 != el_pre_active)
    {
        /* PRE_CROSS: 旁挂窗口. type 记成 CROSS, 让 control.c 的调度把 base 压到
         * CTRL_SCHED_BASE_ELEMENT(18) —— 十字前先减速, 也是给回正留时间. */
        element_guidance.active     = 1;
        element_guidance.state      = ELEMENT_STATE_PRECROSS;
        element_guidance.type       = ELEMENT_TYPE_CROSS;
        element_guidance.base_scale = ELEMENT_PRECROSS_BASE_SCALE;
        element_guidance.hold_valid = 0;
    }
    else
#endif
    {
        element_guidance.active     = 0;
        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
    }
}'''

# ------------------------------------------------------------------ control.c
GATE_OLD = '''#if (CTRL_ELEMENT_BIAS_EN > 0)
            if(0 != element_guidance.steer_bias)
            {
                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;
            }
#endif'''
GATE_NEW = '''#if (CTRL_ELEMENT_BIAS_EN > 0)
            if(0 != element_guidance.steer_bias)
#else
            /* [V5.41] 只放十字: 环岛的 +-100 阶段偏置继续被 CTRL_ELEMENT_BIAS_EN=0 挡着
             * (用户明确不要"拐得那么狠"), 十字这条是 element.c 的 PRE_CROSS 按 dev
             * 比例给的, 幅度小、跟着 dev 走、只在十字前 0.3~0.6 s 和进白区后 0.55 s 内存在。 */
            if((ELEMENT_TYPE_CROSS == element_guidance.type) &&
               (0 != element_guidance.steer_bias))
#endif
            {
                target_ratio += ((float)element_guidance.steer_bias / 1000.0f) * ctrl_steer_sign;
            }'''


def main():
    print('-- element.h')
    h = rd(H)
    h = sub(h, STATE_OLD, STATE_NEW, 'ELEMENT_STATE_PRECROSS')
    if 'ELEMENT_PRECROSS_EN' in h:
        print('  PRE_CROSS 宏: 已有, 跳过')
    else:
        if MACRO_ANCHOR not in h:
            raise SystemExit('  element.h 找不到"3. 执行量"锚点')
        h = h.replace(MACRO_ANCHOR, MACRO_BLOCK + MACRO_ANCHOR, 1)
        print('  PRE_CROSS 宏: ok')
    wr(H, h)

    print('-- element.c')
    c = rd(C)
    c = sub(c, STATIC_OLD, STATIC_NEW, '静态变量')
    c = sub(c, FUNC_ANCHOR, FUNC_BLOCK + FUNC_ANCHOR, 'PRE_CROSS 函数')
    c = sub(c, RESET_OLD, RESET_NEW, 'element_reset')
    c = sub(c, STEP_OLD, STEP_NEW, 'el_precross_step 调用')
    c = sub(c, NORMAL_OFF_OLD, NORMAL_OFF_NEW, '不跑时清零')
    c = sub(c, PUB_OLD, PUB_NEW, '发布偏置')
    c = sub(c, TAIL_OLD, TAIL_NEW, 'PRE_CROSS 窗口发布')
    wr(C, c)

    print('-- control.c')
    t = rd(T)
    t = sub(t, GATE_OLD, GATE_NEW, 'bias 闸门')
    wr(T, t)
    print('done')


if __name__ == '__main__':
    main()

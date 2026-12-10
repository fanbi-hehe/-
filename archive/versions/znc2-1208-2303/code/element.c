#include "code/element.h"
#include "code/element_ref.h"                  // V5.15: 参考实现环岛

/*********************************************************************************************************************
* V5.14 元素层实现：几何失效监督器
*
* 输入：track.c 每帧算好的观测量（open_rows / open_near / open_white /
*       track_left_src / track_right_src / w_fit），以及 control.c 的 running。
* 输出：element_guidance_t（只含 active / state / type / dir / base_scale / hold_valid）。
* 本文件不写任何 track_* 观测量，也不改中线。
********************************************************************************************************************/

element_guidance_t element_guidance;

static uint32 el_last_frame   = 0;                              // 同一帧只处理一次
static uint8  el_state        = ELEMENT_STATE_NONE;
static uint8  el_type         = ELEMENT_TYPE_NONE;
static int8   el_dir          = 0;
static uint32 el_state_ms     = 0;                              // 进入当前窗口的时刻
static uint32 el_pending_ms   = 0;                              // 候选起点
static uint8  el_pending      = 0;
static uint32 el_last_exit_ms = 0;
static uint32 el_clear_since  = 0;                              // 几何开始恢复的时刻
static uint8  el_last_running = 0;
static uint8  el_lost_l       = 0;                              // 带内左边界"非实测"行数
static uint8  el_lost_r       = 0;                              // 带内右边界"非实测"行数

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     统计 y in [ELEMENT_BAND_LO_ROW, ELEMENT_BAND_HI_ROW] 内两侧边界"非实测"的行数
// 备注信息     这是本版最关键的观测量。28 cm 机位下 element band 上界 80 是硬约束：
//              w(y)=1390*(y+27)/1000，y>81 时模型宽已超过 188，边界不可能可见。
//              旧版 open_rows 只认"宽 >=125% 模型"或整行白，单侧整片贴边（宽不够）
//              会被漏掉；用 track_*_src != TRACK_EDGE_MEASURED 才盖得住这种情况。
//-------------------------------------------------------------------------------------------------------------------
static void el_band_scan (void)
{
    uint8 y;
    uint8 lost_l = 0;
    uint8 lost_r = 0;

    for(y = ELEMENT_BAND_LO_ROW; y <= ELEMENT_BAND_HI_ROW; y ++)
    {
        if(TRACK_EDGE_MEASURED != track_left_src[y])
        {
            lost_l ++;
        }
        if(TRACK_EDGE_MEASURED != track_right_src[y])
        {
            lost_r ++;
        }
    }
    el_lost_l = lost_l;
    el_lost_r = lost_r;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     本帧是否处于"几何失效"（元素入口的三条硬信号）
// 返回参数     uint8            1 = 失效成立
//-------------------------------------------------------------------------------------------------------------------
static uint8 el_invalid_present (void)
{
    // A) 开口带内张开行数够，且近端也有 —— 原来的判据，十字入口靠它
    if((track_open_rows >= ELEMENT_OPEN_ROWS) && (track_open_near >= ELEMENT_OPEN_NEAR_ROWS))
    {
        return 1;
    }
    // B) 近端整行白化出现 —— 十字/环岛"白海"的起点
    if(track_open_white >= ELEMENT_WHITE_ROWS)
    {
        return 1;
    }
#if ELEMENT_INVALID_TRIGGER
    // C) 本帧几乎没有双边实测行，且整侧边界丢失 —— 环岛入口最先出现的信号
    if(track_debug_w_fit <= ELEMENT_WFIT_INVALID)
    {
        if((el_lost_l >= ELEMENT_SIDE_LOST_ROWS) || (el_lost_r >= ELEMENT_SIDE_LOST_ROWS))
        {
            return 1;
        }
    }
#endif
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     本帧几何是否已恢复（退出判据）
//-------------------------------------------------------------------------------------------------------------------
static uint8 el_recovered (void)
{
    if(track_debug_w_fit < ELEMENT_EXIT_WFIT)   { return 0; }
    if(track_open_rows > ELEMENT_EXIT_OPEN_ROWS){ return 0; }
    if(track_open_white > 0)                    { return 0; }
    if(el_lost_l > ELEMENT_EXIT_LOST_ROWS)      { return 0; }
    if(el_lost_r > ELEMENT_EXIT_LOST_ROWS)      { return 0; }
    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进入瞬间锁定形状与方向
// 备注信息     两侧带内丢失行都够、且数量接近 -> CROSS；
//              否则按丢得多的一侧判 RING，方向 = 该侧（+1 右 / -1 左）。
//-------------------------------------------------------------------------------------------------------------------
static void el_classify (void)
{
    uint8 both = (uint8)((el_lost_l >= ELEMENT_SIDE_LOST_ROWS) &&
                         (el_lost_r >= ELEMENT_SIDE_LOST_ROWS));
    uint8 diff = (uint8)((el_lost_l > el_lost_r) ? (el_lost_l - el_lost_r) : (el_lost_r - el_lost_l));

    if((0 != both) && (diff <= ELEMENT_CROSS_BIAS_ROWS))
    {
        el_type = ELEMENT_TYPE_CROSS;
        el_dir  = 0;
    }
    else
    {
        el_type = ELEMENT_TYPE_RING;
        el_dir  = (int8)((el_lost_r >= el_lost_l) ? 1 : -1);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     进入元素窗口
//-------------------------------------------------------------------------------------------------------------------
static void el_enter (uint32 now_ms)
{
    el_classify();

    /* V5.15 融合: 判到环岛就把参考实现的八态状态机点火, 让它接管补线;
       参考实现自己的入口判据(ret_cross 断点三连判)在实车帧上没满足过, 但八态和补线是好的。 */
#if ELEMENT_REF_FUSE
    if(ELEMENT_TYPE_RING == el_type)
    {
        element_ref_ring_force(el_dir);
    }
#endif

    el_state       = (ELEMENT_TYPE_CROSS == el_type) ? (uint8)ELEMENT_STATE_OPEN : (uint8)ELEMENT_STATE_RING;
    el_state_ms    = now_ms;
    el_pending     = 0;
    el_clear_since = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     退出元素窗口
//-------------------------------------------------------------------------------------------------------------------
static void el_exit (uint32 now_ms, uint8 type)
{
    el_type         = type;
    el_state        = ELEMENT_STATE_NONE;
    el_state_ms     = now_ms;
    el_last_exit_ms = now_ms;
    el_pending      = 0;
    el_clear_since  = 0;
    el_dir          = 0;
}

void element_reset (void)
{
    el_last_frame   = 0;
    el_state        = ELEMENT_STATE_NONE;
    el_type         = ELEMENT_TYPE_NONE;
    el_dir          = 0;
    el_state_ms     = 0;
    el_pending_ms   = 0;
    el_pending      = 0;
    el_last_exit_ms = 0;
    el_clear_since  = 0;
    el_last_running = 0;
    el_lost_l       = 0;
    el_lost_r       = 0;

    element_guidance.active     = 0;
    element_guidance.state      = ELEMENT_STATE_NONE;
    element_guidance.type       = ELEMENT_TYPE_NONE;
    element_guidance.dir        = 0;
    element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
    element_guidance.hold_valid = 0;
    element_guidance.steer_bias = 0;
}

void element_init (void)
{
    element_reset();
    element_ref_init();                         // V5.15
}

void element_update (uint32 frame_id, uint32 now_ms, uint8 running)
{
    uint8 present;
    uint8 recovered;

    // 同一帧只处理一次（主循环在 track_process 之后只调用一次，这里只是保险）
    if((0 != el_last_frame) && (frame_id == el_last_frame))
    {
        return;
    }
    el_last_frame = frame_id;

    //------------------------------------------------ V5.15 环岛：参考实现优先 ------------------------------------------------
    // element_ref.c（LiuSoso2007《Camera.c》移植）已经确认进入环岛时，转向/补线由它接管，
    // 元素层只负责"速度 + 保持转向"；十字仍走下面的 V5.14 几何失效判据。
    if(0 != element_ref_ring_active())
    {
        uint8 ref_phase = element_ref_ring_phase();

        // 环岛窗口由 element_ref 拥有：V5.14 自己的窗口在这里必须清掉，
        // 否则环岛结束后 V5.14 的 12 s 窗口还会把速度压在 85%。
        el_state       = ELEMENT_STATE_NONE;
        el_type        = ELEMENT_TYPE_RING;
        el_dir         = element_ref_ring_dir();
        el_pending     = 0;
        el_clear_since = 0;
        el_last_exit_ms = now_ms;

        element_guidance.state = ELEMENT_STATE_RING;
        element_guidance.type  = el_type;
        element_guidance.dir   = el_dir;

        if(0 != running)
        {
            switch(ref_phase)
            {
                case EREF_RING_ENTRY:
                    element_guidance.base_scale = 70;           // 参考实现：入环减速 70%
                    break;
                case EREF_RING_CONFIRM:
                case EREF_RING_APPROACH:
                    /* [V5.34] 90% 而不是 70%: 这两个相位在**假锁定**时会跑满 220 帧(4.4 s),
                     * 2026-12-08 22:24 那次 3 个假窗口各把车按在 12.6 上 5 s。
                     * 真环岛也只需要"略收一点", 到 ENTRY 才真正减速。 */
                    element_guidance.base_scale = 90;
                    break;
                case EREF_RING_RECOVERY:
                    element_guidance.base_scale = 95;
                    break;
                default:                                        // INSIDE / EXIT1 / EXIT2
                    element_guidance.base_scale = 85;
                    break;
            }
            element_guidance.active     = 1;
            element_guidance.hold_valid = element_ref_should_hold();
            element_guidance.steer_bias = element_ref_steer_bias();   /* V5.15: 环岛直接给转向偏置 */
            el_last_running             = 1;
            el_last_exit_ms             = now_ms;
        }
        else
        {
            element_guidance.active     = 0;
            element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
            element_guidance.hold_valid = 0;
            element_guidance.steer_bias = 0;
            el_last_running             = 0;
        }
        return;
    }

    el_band_scan();
    present   = el_invalid_present();
    recovered = el_recovered();

    // 没在跑：清窗口 + 记冷却，防止停车/起步瞬间误触发
    if(0 == running)
    {
        if(ELEMENT_STATE_NONE != el_state)
        {
            el_exit(now_ms, el_type);
        }
        el_pending      = 0;
        el_last_running = 0;
        el_last_exit_ms = now_ms;

        element_guidance.active     = 0;
        element_guidance.state      = ELEMENT_STATE_NONE;
        element_guidance.type       = ELEMENT_TYPE_NONE;
        element_guidance.dir        = 0;
        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
        return;
    }

    // 起步沿：给一段冷却，避免第一帧就接管
    if(0 == el_last_running)
    {
        el_last_running = 1;
        el_last_exit_ms = now_ms;
    }

    if(ELEMENT_STATE_NONE == el_state)
    {
        if(0 == present)
        {
            el_pending = 0;
        }
        else if((0 != el_last_exit_ms) && ((now_ms - el_last_exit_ms) < ELEMENT_COOLDOWN_MS))
        {
            el_pending = 0;                                     // 刚出元素，先冷静
        }
        else if(0 == el_pending)
        {
            el_pending    = 1;
            el_pending_ms = now_ms;
        }
        else if((now_ms - el_pending_ms) >= ELEMENT_CONFIRM_MS)
        {
            el_enter(now_ms);
        }
    }
    else
    {
        uint32 max_ms = (ELEMENT_TYPE_CROSS == el_type) ?
                        (uint32)ELEMENT_CROSS_MAX_MS : (uint32)ELEMENT_RING_MAX_MS;

        if(0 != recovered)
        {
            if(0 == el_clear_since)
            {
                el_clear_since = now_ms;
            }
            if((now_ms - el_clear_since) >= ELEMENT_EXIT_CLEAR_MS)
            {
                el_exit(now_ms, el_type);
            }
        }
        else
        {
            el_clear_since = 0;
        }

        if((ELEMENT_STATE_NONE != el_state) && ((now_ms - el_state_ms) >= max_ms))
        {
            el_exit(now_ms, el_type);                           // 超时兜底，绝不无限接管
        }
    }

    //------------------------------------------------ 发布 ------------------------------------------------
    element_guidance.steer_bias = 0;                         /* 非环岛一律不给偏置 */
    element_guidance.state = el_state;
    element_guidance.type  = el_type;
    element_guidance.dir   = el_dir;

    if(ELEMENT_STATE_NONE != el_state)
    {
        element_guidance.active = 1;
        if(ELEMENT_TYPE_CROSS == el_type)
        {
            element_guidance.base_scale = ELEMENT_CROSS_BASE_SCALE;
            // 2026-12-03 实车：补线是对的，但"冻结进入瞬间的转向"会让斜入十字一直拐
            //   （进入那一刻舵角非 0 -> 整个十字都保持这个舵角，补线对也不理）。改成跟补线走；
            //   真正丢线时 control.c 的元素 LOST 分支仍会保持转向 + 60% 速度。
            element_guidance.hold_valid = 0;
        }
        else
        {
            element_guidance.base_scale = ELEMENT_RING_BASE_SCALE;
            element_guidance.hold_valid = 0;                    // 环岛：交给单边补线贴岛走
        }
    }
    else
    {
        element_guidance.active     = 0;
        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
    }
}

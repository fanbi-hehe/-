#include "code/element.h"

/*********************************************************************************************************************
* V5.4.4 元素层实现
*
* 输入是 track.c 每帧算好的开口观测量，输出是一个 element_guidance_t。
* 整份代码只有三个状态、两条边（进入 / 退出），没有分形状的判据，也没有固定转向值和延时。
********************************************************************************************************************/

element_guidance_t element_guidance;

static uint32 el_last_frame   = 0;                              // 同一帧只处理一次
static uint8  el_state        = ELEMENT_STATE_NONE;
static uint8  el_type         = ELEMENT_TYPE_NONE;
static int8   el_dir          = 0;
static int16  el_side_votes   = 0;                              // 开口偏向的累计投票
static uint32 el_state_ms     = 0;                              // 进入当前状态的时刻
static uint32 el_seen_ms      = 0;                              // 最近一次"开口存在"的时刻
static uint32 el_pending_ms   = 0;                              // 候选起点
static uint8  el_pending      = 0;
static uint32 el_last_exit_ms = 0;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     本帧是否处于开口
// 返回参数     uint8            1 = 开口成立
// 备注信息     两个条件都要满足：张开行数够多，且其中有一部分落在近端。
//              只看张开总行数会把"远处背景一片亮"当成开口（环岛那 4 帧正常路面就是这样进来的），
//              要求近端也有张开，才等于"车已经开到开口跟前"。
//-------------------------------------------------------------------------------------------------------------------
static uint8 el_open_present (void)
{
    return (uint8)((track_open_rows >= ELEMENT_OPEN_ROWS) &&
                   (track_open_near >= ELEMENT_OPEN_NEAR_ROWS));
}

static void el_enter (uint8 state, uint32 now_ms)
{
    el_state      = state;
    el_state_ms   = now_ms;
    el_seen_ms    = now_ms;
    el_side_votes = 0;
    el_pending    = 0;
    if(ELEMENT_STATE_OPEN == state)
    {
        el_type = ELEMENT_TYPE_OPEN;                            // 分类等退出时再定
        el_dir  = 0;
    }
}

static void el_exit (uint32 now_ms, uint8 type)
{
    el_type         = type;
    el_state        = ELEMENT_STATE_NONE;
    el_state_ms     = now_ms;
    el_last_exit_ms = now_ms;
    el_side_votes   = 0;
    el_dir          = 0;
}

void element_reset (void)
{
    el_last_frame   = 0;
    el_state        = ELEMENT_STATE_NONE;
    el_type         = ELEMENT_TYPE_NONE;
    el_dir          = 0;
    el_side_votes   = 0;
    el_state_ms     = 0;
    el_seen_ms      = 0;
    el_pending_ms   = 0;
    el_pending      = 0;
    el_last_exit_ms = 0;

    element_guidance.active     = 0;
    element_guidance.state      = ELEMENT_STATE_NONE;
    element_guidance.type       = ELEMENT_TYPE_NONE;
    element_guidance.dir        = 0;
    element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
    element_guidance.hold_valid = 0;
}

void element_init (void)
{
    element_reset();
}

void element_update (uint32 frame_id, uint32 now_ms, uint8 running)
{
    uint8 present;

    // 同一帧重复调用直接返回（主循环里 track_process 之后只调一次，这里只是保险）
    if((0 != el_last_frame) && (frame_id == el_last_frame))
    {
        return;
    }
    el_last_frame = frame_id;

    present = el_open_present();

    // V5.4.5: 环岛状态机(track_ring_phase)接管时, 元素层只负责降速;
    //   判别/拉线全在 track.c 的环岛状态机里, 这里不再按开口量判 OPEN/RING, 也不再保持转向.
    if(TRACK_RING_NONE != track_ring_phase)
    {
        el_state        = ELEMENT_STATE_NONE;
        el_type         = ELEMENT_TYPE_RING;
        el_pending      = 0;
        el_last_exit_ms = now_ms;
        if(0 != running)
        {
            element_guidance.active     = 1;
            element_guidance.state      = ELEMENT_STATE_RING;
            element_guidance.type       = ELEMENT_TYPE_RING;
            element_guidance.dir        = track_ring_dir;
            element_guidance.base_scale = ELEMENT_RING_BASE_SCALE;
        }
        else
        {
            element_guidance.active     = 0;
            element_guidance.state      = ELEMENT_STATE_NONE;
            element_guidance.type       = ELEMENT_TYPE_NONE;
            element_guidance.dir        = 0;
            element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        }
        element_guidance.hold_valid = 0;
        return;
    }

    // V5.7: 十字状态机(track_cross_phase)接管时, 元素层直接让位。
    //   不再按开口量判 OPEN/RING, 也不再按 250 ms 把十字归档成 RING
    //   —— 11-29 实测 cross_28cm_1 能连开 62 帧(1.24 s), 远超前 RING 门槛, 十字必然被判成环岛。
    //   标签固定记 CROSS, 速度用 ELEMENT_CROSS_BASE_SCALE, 转向完全交给 track.c 规划的穿越路径。
    if(TRACK_CROSS_NONE != track_cross_phase)
    {
        el_state        = ELEMENT_STATE_NONE;
        el_type         = ELEMENT_TYPE_CROSS;
        el_pending      = 0;
        el_side_votes   = 0;
        el_last_exit_ms = now_ms;                               // 退出后走正常冷却, 防出口余波重触发
        if(0 != running)
        {
            element_guidance.active     = 1;
            element_guidance.state      = ELEMENT_STATE_OPEN;
            element_guidance.type       = ELEMENT_TYPE_CROSS;
            element_guidance.dir        = 0;
            element_guidance.base_scale = ELEMENT_CROSS_BASE_SCALE;
        }
        else
        {
            element_guidance.active     = 0;
            element_guidance.state      = ELEMENT_STATE_NONE;
            element_guidance.type       = ELEMENT_TYPE_NONE;
            element_guidance.dir        = 0;
            element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        }
        element_guidance.hold_valid = 0;
        return;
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
            el_type       = ELEMENT_TYPE_NONE;                  // 还没确认，标签清空
        }
        else if((now_ms - el_pending_ms) >= ELEMENT_OPEN_CONFIRM_MS)
        {
            el_enter(ELEMENT_STATE_OPEN, now_ms);
        }
    }
    else
    {
        if(0 != present)
        {
            el_seen_ms = now_ms;
            el_side_votes += (int16)track_open_side;

            if((ELEMENT_STATE_OPEN == el_state) &&
               ((now_ms - el_state_ms) >= ELEMENT_RING_ENTER_MS))
            {
                // 开口撑过门槛就是环岛：十字的开口是穿过去就闭合的，撑不住 250 ms。
                // 方向只是顺带记下来的，票数不够就记 0，不影响降速/继续保持这些动作。
                if(el_side_votes >= ELEMENT_RING_SIDE_VOTES)       { el_dir = 1; }
                else if(el_side_votes <= -ELEMENT_RING_SIDE_VOTES) { el_dir = -1; }
                else                                              { el_dir = 0; }

                el_state = ELEMENT_STATE_RING;
                el_type  = ELEMENT_TYPE_RING;
            }
        }
        else
        {
            uint32 clear = (ELEMENT_STATE_RING == el_state) ?
                           (uint32)ELEMENT_RING_CLEAR_MS : (uint32)ELEMENT_OPEN_CLEAR_MS;

            if((now_ms - el_seen_ms) >= clear)
            {
                // 开口闭合了：开得短的是十字/通过型开口，开得久的是环岛
                el_exit(now_ms, (ELEMENT_STATE_RING == el_state) ?
                               (uint8)ELEMENT_TYPE_RING : (uint8)ELEMENT_TYPE_CROSS);
            }
        }

        // 时间上限：任何情况下都不许无限接管
        if((ELEMENT_STATE_NONE != el_state) &&
           ((now_ms - el_state_ms) >= ELEMENT_RING_MAX_MS))
        {
            el_exit(now_ms, (ELEMENT_STATE_RING == el_state) ?
                           (uint8)ELEMENT_TYPE_RING : (uint8)ELEMENT_TYPE_OPEN);
        }
    }

    //------------------------------------------------ 输出 ------------------------------------------------
    element_guidance.state = el_state;
    element_guidance.type  = el_type;
    element_guidance.dir   = el_dir;

    if((ELEMENT_STATE_NONE != el_state) && (0 != running))
    {
        element_guidance.active = 1;
        // V5.4.4 白天: 不再锁转向. 开口里的中线由 track.c 的 track_fill_open_mid() 保证连续,
        // 元素层只负责降速; 转向完全交给控制律(锁转向已实测三次失败).
        if(ELEMENT_STATE_RING == el_state)
        {
            element_guidance.base_scale = ELEMENT_RING_BASE_SCALE;
        }
        else
        {
            element_guidance.base_scale = ELEMENT_OPEN_BASE_SCALE;
        }
        element_guidance.hold_valid = 0;
    }
    else
    {
        element_guidance.active     = 0;
        element_guidance.base_scale = ELEMENT_NONE_BASE_SCALE;
        element_guidance.hold_valid = 0;
    }
}

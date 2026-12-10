# -*- coding: utf-8 -*-
"""patch_cross_hold.py -- 十字里"保持原转向 + 慢慢衰减", 出口看到对面双边就接管.

用户要的:
  1) 进十字不归零, 按**进入时的转向**慢慢松开
  2) 识别到对面(出口)两条边线 -> 立刻退出元素窗口, 交回基础循迹
  3) track.c 仍然一行不动

实现要点:
  * 十字里 track.c 的全白直行已经把 dev/trend 归零 -> P 项本身是 0,
    所以 element 给的 steer_bias **就是**那一路转向本身, 不用碰 control.c 的 hold(冻结)。
  * 锁存的是 raw ratio(不含 steer_sign): turn_milli 是已乘 sign 的最终值,
    bias 注入处还会再乘一次 sign, 这里必须乘回去, 否则 sign=-1 时方向反。
  * 出口判据: la 往上 [la-UP, la-DN] 这段出现 >=ROWS 行"双边实测" , 连续 CONFIRM 帧。
"""
import io

H = r'code\element.h'
C = r'code\element.c'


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


# ---------------------------------------------------------------- element.h
MAC_OLD = '''#define ELEMENT_CROSS_BIAS_HOLD_MS      (250U)  /* 进白区后偏置再保持多久 */
#define ELEMENT_CROSS_BIAS_DECAY_MS     (300U)  /* 之后线性淡出的时长 */'''

MAC_NEW = '''#define ELEMENT_CROSS_BIAS_HOLD_MS      (80U)   /* 进白区后先保持这么久 */
#define ELEMENT_CROSS_BIAS_DECAY_MS     (450U)  /* [V5.42] 再线性淡出的时长: 用户要的"按原转向慢慢衰减" */

/* ===== [V5.42] 十字里保持原转向 + 出口"对面两个点"接管 =====
 * 进白区那一刻锁存当时的实际转向 raw ratio(不含 steer_sign), 白区里按
 * HOLD_MS + DECAY_MS 线性淡出 -> 车保持进十字时的方向, 慢慢松开, 不硬打直也不猛拐。
 * 同时在 la 往上 [la-EXIT_UP, la-EXIT_DN] 找"对面(出口)两条边线": 出现 >=EXIT_ROWS 行
 * 双边实测、连续 EXIT_CONFIRM 帧, 就立刻退出元素窗口, 把控制权交回基础循迹。 */
#define ELEMENT_CROSS_HOLD_EN           (1)     /* 0 = 不进白区锁存转向(回到只靠 PRE_CROSS) */
#define ELEMENT_CROSS_HOLD_MAX          (300)   /* 锁存转向的绝对值上限(milli) */
#define ELEMENT_CROSS_EXIT_EN           (1)     /* 1 = 口对面看到双边就接管 */
#define ELEMENT_CROSS_EXIT_UP           (18)    /* 在 la 往上多少行开始找对面边线 */
#define ELEMENT_CROSS_EXIT_DN           (6)     /* 到 la 往上多少行结束 */
#define ELEMENT_CROSS_EXIT_ROWS         (4U)    /* 这段里至少几行是双边实测 */
#define ELEMENT_CROSS_EXIT_CONFIRM      (3U)    /* 连续几帧才算数 */'''

# ---------------------------------------------------------------- element.c
INCL_OLD = '#include "code/element_ref.h"                  // V5.15: 参考实现环岛'
INCL_NEW = ('#include "code/element_ref.h"                  // V5.15: 参考实现环岛\n'
            '#include "code/control.h"                      // [V5.42] 锁存进入十字时的实际转向')

STAT_OLD = '''static uint8  el_pre_hold     = 0;                              // 1 = 白区里正在保持/淡出偏置
#endif'''
STAT_NEW = '''static uint8  el_pre_hold     = 0;                              // 1 = 白区里正在保持/淡出偏置
#endif
#if (ELEMENT_CROSS_EXIT_EN > 0)
static uint8  el_xexit_cnt    = 0;                              // [V5.42] 出口"对面双边"连续帧
#endif'''

FUNC_OLD = '''//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PRE_CROSS 判据推进'''
FUNC_NEW = '''#if (ELEMENT_CROSS_EXIT_EN > 0)
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     十字对面(出口)是否已经出现"两条边线"
// 返回参数     uint8            1 = 对面两条边都实测到了
// 备注信息     只在 la 往上那一段找: 十字里 la 附近是白的, 对面在更远处。
//              要求"双边边线都 MEASURED"且该行中线是 BOTH_MEASURED(不是补出来的),
//              这样才是真的看到了对面赛道, 而不是补线幻觉。
//-------------------------------------------------------------------------------------------------------------------
static uint8 el_cross_exit_seen (void)
{
    int16 la = (int16)track_lookahead_row;
    int16 y;
    int16 lo = (int16)(la - (int16)ELEMENT_CROSS_EXIT_UP);
    int16 hi = (int16)(la - (int16)ELEMENT_CROSS_EXIT_DN);
    uint8 n = 0;

    if(lo < (int16)TRACK_ROI_TOP) { lo = (int16)TRACK_ROI_TOP; }
    if(hi >= (int16)TRACK_H)      { hi = (int16)(TRACK_H - 1); }
    if(hi < lo)
    {
        return 0;
    }

    for(y = lo; y <= hi; y ++)
    {
        if((TRACK_EDGE_MEASURED == track_left_src[y]) &&
           (TRACK_EDGE_MEASURED == track_right_src[y]) &&
           (TRACK_MID_BOTH_MEASURED == track_mid_src[y]))
        {
            n ++;
        }
    }
    return (uint8)(n >= (uint8)ELEMENT_CROSS_EXIT_ROWS);
}
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     PRE_CROSS 判据推进'''

LOCK_OLD = '''        if(0 != el_pre_active)
        {
            el_pre_bias    = el_precross_bias();
            el_pre_hold_ms = now_ms;
            el_pre_hold    = 1;
            el_pre_active  = 0;
        }
        return;'''
LOCK_NEW = '''        if(0 != el_pre_active)
        {
#if (ELEMENT_CROSS_HOLD_EN > 0)
            /* [V5.42] 锁存"进十字那一刻的实际转向"(raw, 不含 steer_sign)。
             * turn_milli 已经乘过 ctrl_steer_sign, 而 bias 注入处还会再乘一次,
             * 这里乘回去才是 raw 值; 否则 steer_sign=-1 时方向会反过来。 */
            {
                int32 t = (int32)control_get_turn_milli() * (int32)control_get_steer_sign();

                if(t >  (int32)ELEMENT_CROSS_HOLD_MAX) { t =  (int32)ELEMENT_CROSS_HOLD_MAX; }
                if(t < -(int32)ELEMENT_CROSS_HOLD_MAX) { t = -(int32)ELEMENT_CROSS_HOLD_MAX; }
                el_pre_bias = (int16)t;
            }
#else
            el_pre_bias = el_precross_bias();
#endif
            el_pre_hold_ms = now_ms;
            el_pre_hold    = 1;
            el_pre_active  = 0;
        }
        return;'''

EXIT_OLD = '''        if(0 != recovered)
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
        }'''
EXIT_NEW = '''#if (ELEMENT_CROSS_EXIT_EN > 0)
        /* [V5.42] 十字专用出口: 对面(出口)两条边线一出现就接管, 不等 500 ms 的几何恢复确认。
         * 这样出十字的反应只受"看到对面"这一件事决定, 和速度/白带长度解耦。 */
        if(ELEMENT_TYPE_CROSS == el_type)
        {
            if(0 != el_cross_exit_seen())
            {
                el_xexit_cnt = (uint8)(el_xexit_cnt + 1U);
                if(el_xexit_cnt >= (uint8)ELEMENT_CROSS_EXIT_CONFIRM)
                {
                    el_xexit_cnt = 0;
                    el_exit(now_ms, el_type);
                }
            }
            else
            {
                el_xexit_cnt = 0;
            }
        }
        else
        {
            el_xexit_cnt = 0;
        }
#endif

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
        }'''

RESET_OLD = '''    el_pre_hold_ms  = 0;
    el_pre_hold     = 0;
#endif'''
RESET_NEW = '''    el_pre_hold_ms  = 0;
    el_pre_hold     = 0;
#endif
#if (ELEMENT_CROSS_EXIT_EN > 0)
    el_xexit_cnt    = 0;
#endif'''

OFF_OLD = '''        el_pre_active = 0;
        el_pre_hold   = 0;
        el_pre_bias   = 0;
#endif'''
OFF_NEW = '''        el_pre_active = 0;
        el_pre_hold   = 0;
        el_pre_bias   = 0;
#if (ELEMENT_CROSS_EXIT_EN > 0)
        el_xexit_cnt  = 0;
#endif
#endif'''


def main():
    print('-- element.h')
    h = rd(H)
    h = sub(h, MAC_OLD, MAC_NEW, '十字保持/出口宏')
    wr(H, h)

    print('-- element.c')
    c = rd(C)
    c = sub(c, INCL_OLD, INCL_NEW, 'include control.h')
    c = sub(c, STAT_OLD, STAT_NEW, '出口计数变量')
    c = sub(c, FUNC_OLD, FUNC_NEW, 'el_cross_exit_seen')
    c = sub(c, LOCK_OLD, LOCK_NEW, '锁存实际转向')
    c = sub(c, EXIT_OLD, EXIT_NEW, '十字专用出口')
    c = sub(c, RESET_OLD, RESET_NEW, 'element_reset 清出口计数')
    c = sub(c, OFF_OLD, OFF_NEW, '不跑时清出口计数')
    wr(C, c)
    print('done')


if __name__ == '__main__':
    main()

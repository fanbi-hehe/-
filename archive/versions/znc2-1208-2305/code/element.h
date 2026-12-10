/*********************************************************************************************************************
* 文件名            element
* 功能说明          元素层 V5.14：几何失效监督器（十字 / 环岛）
* 硬件平台          TC264D 逐飞 V2.6 + 总钻风 MT9V03X（188x120 灰度）
*
* 为什么重写（2026-12-03）
*   旧版（V5.4.4）用"开口持续 250 ms 就归档成环岛"分形状，实车上不成立：
*   十字入口开口实测 62 帧 ≈ 1.24 s，必然被判成 RING；而 28 cm 机位下真正
*   先出现的入口信号（单侧边界整片丢失 / w_fit 掉到 0 / 近端白化）反而被
*   open_rows 的 125% 宽度判据整段漏掉 —— 2026-12-03 干净图传录像里，环岛
*   入口右边界带内已经贴边 61 行，open_rows 还是 0。
*
* 这一版的判据（全部来自 2026-12-03 干净图传录像）
*   入口 = 三条硬信号之一，持续 ELEMENT_CONFIRM_MS 才接管：
*     A) open_rows >= ELEMENT_OPEN_ROWS 且 open_near >= ELEMENT_OPEN_NEAR_ROWS
*     B) open_white >= ELEMENT_WHITE_ROWS（近端整行白化出现）
*     C) w_fit <= ELEMENT_WFIT_INVALID 且带内单侧丢失行 >= ELEMENT_SIDE_LOST_ROWS
*   形状/方向只在进入瞬间锁一次（之后不改，避免中途翻脸）：
*     两侧带内丢失行都够且数量接近 = CROSS；
*     单侧先丢 = RING，方向 = 丢得多的一侧（+1 右 / -1 左）。
*   执行：
*     CROSS -> hold_valid=1（保持进入时的转向，直着穿过去）+ 95% 速度
*     RING  -> hold_valid=0（不保持，让 track.c 的单边补线贴着岛边走）+ 85% 速度
*     两者都靠 control.c 已有的"元素窗口内 LOST 不刹车（base x 0.60）"接管，
*     这是十字不停在路口中间的关键（2026-11-29 实测 4/8 帧 control_valid=0）。
*   退出：w_fit>=70、open_rows<=2、open_white==0、两侧带内丢失<=8 行，
*         连续保持 ELEMENT_EXIT_CLEAR_MS；或超过窗口上限（CROSS 5 s / RING 12 s）。
*
* 调参入口（改宏重新编译）：
*   误触多   -> 抬 ELEMENT_OPEN_ROWS / 抬 ELEMENT_CONFIRM_MS / 关 ELEMENT_INVALID_TRIGGER
*   入口漏检 -> 降 ELEMENT_OPEN_ROWS / 降 ELEMENT_CONFIRM_MS / 抬 ELEMENT_WFIT_INVALID
*   出不去   -> 降 ELEMENT_EXIT_CLEAR_MS / 抬高 ELEMENT_EXIT_WFIT 或 ELEMENT_EXIT_LOST_ROWS
* 观测依据与逐帧数据：docs/记录/20261203_元素层V514.md
********************************************************************************************************************/

#ifndef _ELEMENT_H_
#define _ELEMENT_H_

#include "code/track.h"

/* -------------------------------------------------------------------------
 * 元素层总开关
 *   0 = 完全关闭（cpu0_main.c 不调用 element_update()，行为等同旧基线）
 *   1 = 打开 V5.14 监督器
 * 注意：track.c 内部的 TRACK_RING_ENABLE / TRACK_CROSS_ENABLE 仍然保持 0，
 *       这一版不画虚拟路径，只做"降速 + 保持转向 + LOST 不刹车"三件事。
 * ------------------------------------------------------------------------- */
#define ELEMENT_ENABLE              (1)   /* [V5.33] 0 -> 1: 环岛层重新参与（2026-12-08 夜间重构基础循迹后移植 V5.32 环岛）。
                                          * 原注释保留: 0 = 复刻 12-02 "非常稳定" 那套:
                                          * 元素层整层不跑(cpu0_main 不调用 element_update), 也就没有 base_scale 折速,
                                          * 速度完全交给 CTRL_SCHED_* (直道 24 / 弯 24->16).
                                          * 十字锁线在 track.c 里, 由 `:` 单独控制, 不受这里影响. */

/* V5.15 融合开关: 1 = V5.14 判到环岛就点火参考实现八态
   2026-12-03 实测 V5.14 会把十字/整片白判成 RING(cross4 f108 dir+1, f773 dir-1),
   直接融合会让车在十字里按环岛补线拐弯, 所以默认关; 等参考实现的入口判据在实车上通过再说。 */
#define ELEMENT_REF_FUSE            (0)   /* [V5.35] 1 -> 0: 这一条是"每个弯道都误判"的源头。
                                          * V5.14 的 C 判据(w_fit<=55 且某侧带内丢>=30 行)在急弯里必然成立
                                          * (内侧边线整片出画: bl=61/w_fit=0), 然后 el_classify() 一律判 RING
                                          * -> element_ref_ring_force() 点火八态。2026-12-08 22:24 那次
                                          * 1132 帧里 3 个假窗口全是这么来的; 同一批帧上参考判据的 fail 位
                                          * lfail=0x0C(左跳变<3、右跳变>1) 一直在正确拒绝。
                                          * 13:07 那次能过的固件也是 FUSE=0: 八态由参考判据自己点火。
                                          * 十字仍然关着(见上面 ELEMENT_REF_FUSE/CROSS 的编译期互斥);
                                          * FUSE=0 时 V5.14 只做"降速 + 保持"。 */
#if (0 != ELEMENT_REF_FUSE) && (0 != TRACK_CROSS_ENABLE)
#error "开环岛就不开十字: ELEMENT_REF_FUSE=1 时 TRACK_CROSS_ENABLE 必须为 0, " \
       "否则 V5.14 把十字判成 RING 时会点火环岛补线并在十字里拐弯(2026-12-03 实测)"
#endif

//====================================================1. 状态与类型=====================================================
#define ELEMENT_STATE_NONE          (0U)        // 不在元素里
#define ELEMENT_STATE_OPEN          (1U)        // 十字窗口（几何失效中）
#define ELEMENT_STATE_RING          (2U)        // 环岛窗口（几何失效中）

#define ELEMENT_TYPE_NONE           (0U)
#define ELEMENT_TYPE_CROSS          (1U)        // 两侧同时失效 -> 十字/普通路口
#define ELEMENT_TYPE_RING           (2U)        // 单侧先失效 -> 环岛
#define ELEMENT_TYPE_OPEN           (3U)        // 保留：无法分类的通用开口

//====================================================2. 观测与判据=====================================================
// "边界丢失"只在 y in [20,80] 统计：28 cm 机位下 w(y)=1390*(y+27)/1000 在
// y≈81 就达到画面宽 188，y>81 的行按几何本来就该整行全白，统计进去没有判别力。
#define ELEMENT_BAND_LO_ROW         (20U)
#define ELEMENT_BAND_HI_ROW         (80U)

#define ELEMENT_OPEN_ROWS           (6U)        // A: band 内张开行数门槛
#define ELEMENT_OPEN_NEAR_ROWS      (2U)        // A: 其中近端(y>=59)要有的行数
#define ELEMENT_WHITE_ROWS          (6U)        // B: 近端整行白化的行数
#define ELEMENT_WFIT_INVALID        (55U)       // C: w_fit 低于它算"本帧几乎没有双边实测行"
#define ELEMENT_INVALID_TRIGGER     (1)         // C 开关；弯道误触多就改 0
#define ELEMENT_SIDE_LOST_ROWS      (30U)       // 判定"整片丢失"的单侧带内行数
#define ELEMENT_CROSS_BIAS_ROWS     (20U)       // 两侧丢失行数差 <= 它才算对称（=CROSS）
                                                // 2026-12-03 实测：斜入十字 31/44 行、差 13，用 10 会误判成 RING

#define ELEMENT_CONFIRM_MS          (300U)      // 连续满足多久才接管（50 fps 下 15 帧）
#define ELEMENT_EXIT_WFIT           (70U)       // 退出：w_fit 要回到这个值以上
#define ELEMENT_EXIT_OPEN_ROWS      (2U)        // 退出：open_rows 要降到这个值以下
#define ELEMENT_EXIT_LOST_ROWS      (8U)        // 退出：单侧带内丢失行数要降到这个值以下
#define ELEMENT_EXIT_CLEAR_MS       (500U)      // 退出：几何恢复要连续保持这么久
#define ELEMENT_CROSS_MAX_MS        (5000U)     // 十字窗口上限
#define ELEMENT_RING_MAX_MS         (12000U)    // 环岛窗口上限（低速整圈约 10~12 s）
#define ELEMENT_COOLDOWN_MS         (800U)      // 退出后冷却，防止跨元素连续触发

//====================================================3. 执行量=========================================================
// 只给速度系数 + 是否保持转向；具体转向仍由 control.c 的转向环决定。
#define ELEMENT_CROSS_BASE_SCALE    (95U)       // 十字：95% 速度，直着穿过去
#define ELEMENT_RING_BASE_SCALE     (100U)      /* [V5.36] 85 -> 100: 这个宏只影响"V5.14 自己判成 RING"
                                                      * 的旁观窗口(FUSE=0 后它不再点火八态)。真环岛段的速度由
                                                      * control.c 的环岛锁速给(18x相位系数 = 12.6/15.3/17.1), 与此无关。
                                                      * 22:24 那批帧里这个窗口占 63.5% 的运行时间。 */
#define ELEMENT_OPEN_BASE_SCALE     (85U)       // 保留：通用开口
#define ELEMENT_NONE_BASE_SCALE     (100U)

typedef struct
{
    uint8 active;                               // 1 = 控制层按下面量执行
    uint8 state;                                // ELEMENT_STATE_xxx
    uint8 type;                                 // ELEMENT_TYPE_xxx（进入时锁定的类型）
    int8  dir;                                  // -1 开口在左 / +1 在右 / 0 对称
    uint8 base_scale;                           // 目标速度百分比
    uint8 hold_valid;                           // 1 = 保持进入时转向（十字）
    int16 steer_bias;                           // 千分之转向比偏置（正=右转）。环岛八态直接给, 因为我们的机位补线只能把 dev 拉到 -20 左右, 不够转进环
} element_guidance_t;

extern element_guidance_t element_guidance;

//====================================================4. 接口===========================================================
void element_init(void);
void element_reset(void);
void element_update(uint32 frame_id, uint32 now_ms, uint8 running);

#endif

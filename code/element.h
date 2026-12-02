/*********************************************************************************************************************
* 文件名称          element
* 功能说明          元素层：把"这一帧的赛道几何还成不成立"翻译成"现在能不能信任中线"的引导量
* 硬件平台          TC264D 逐飞主板 V2.6 + 总钻风 MT9V03X（188x120 灰度）
*
* 为什么要这么切
*   2026-11-26 之前的三版实现（V5.3 方案、V5.4 状态机、V5.6 观测层）都在做同一件事：
*   用单帧形状去判"这是十字还是环岛"。三版都没活下来，原因不是代码写错，而是判据本身不成立：
*   看 17 帧实拍（环岛 9 帧、十字 8 帧）就知道，车真正进到元素里以后，画面是一片白，
*   十字和环岛在单帧上给的是同一种东西——"没有两条边"。见 data/20261128_环岛与十字/README.md。
*
* 本版的出发点
*   元素真正伤害控制链的地方是：几何失效时中线是被"补"出来的，而补线用的半宽也是错的，
*   于是 dev 一路漂到画面边缘（15 圈 telemetry 里环岛那圈 dev 打满 -94），控制器跟着它打死方向。
*   所以元素层第一步不是分类，而是承认"现在看不见，别信数"：
*     OPEN  几何失效，方向盘保持进入时的样子，降速，不做新修正；
*     RING  失效持续够久，说明已经进去了，降速，但中线继续用真实单边补线（那才是绕环的路）。
*   分类（十字 / 环岛）只在退出时按"开了多久"归档，用于复盘和后续动作，不参与当下决策。
*
* 与其它模块的边界
*   观测：code/track.c 的 track_open_rows / track_open_near / track_open_pct / track_open_side。
*   判决：本文件，只做时间维的确认/退出，不碰 track_* 的观测值。
*   执行：control.c 读 element_guidance，只做两件事——按 base_scale 降速、按 hold_valid 保持转向。
*   优先级：低于硬件 FAULT 与 TRACK_PATH_LOST，高于普通循迹。
********************************************************************************************************************/

#ifndef _ELEMENT_H_
#define _ELEMENT_H_

#include "code/track.h"

/* -------------------------------------------------------------------------
 * 2026-12-02：元素层总开关（先关掉，元素后续单独重构后再开）
 *   0 = 完全关闭：cpu0_main.c 不再调用 element_update()，element_guidance 恒为
 *       "无元素"（active=0 / state=NONE / base_scale=100），控制链回到纯循迹；
 *       日志 `el` 列将恒为 0，`open_rows/open_pct/open_run` 仍照常记录（观测不受影响）。
 *   1 = 恢复原有 OPEN / RING / CROSS 状态机（行为见下方历史说明）。
 * 关闭依据：2026-12-02 实测 90° 弯处 open_pct=250%（判据 125%），limit_reason=5 出现 25 帧、
 *   el active 置 1，弯道被假开口持续折速，提速数据无法归因。
 *   见 docs/记录/20261202_S0基线复测.md 与 待修改清单 K15 / I 节。
 * ------------------------------------------------------------------------- */
#define ELEMENT_ENABLE              (0)

//====================================================1. 状态与类型=====================================================
#define ELEMENT_STATE_NONE          (0U)        // 正常循迹
#define ELEMENT_STATE_OPEN          (1U)        // 几何失效中，且尚未持续够久
#define ELEMENT_STATE_RING          (2U)        // 几何失效持续够久，按绕环处理

#define ELEMENT_TYPE_NONE           (0U)
#define ELEMENT_TYPE_CROSS          (1U)        // 失效一闪而过：十字 / 通过型开口
#define ELEMENT_TYPE_RING           (2U)        // 失效持续：环岛
#define ELEMENT_TYPE_OPEN           (3U)        // 开着但没到可分类时长（或超时退出），只留档

//====================================================2. 判决参数=======================================================
// 下面四个数字（行数 4、近端行 2、确认 40 ms、绕环门槛 250 ms）是 2026-11-29 用 17 帧实拍 + 26 帧负样本
// 标出来的初值，不是最终值。命中率见 docs/记录/20261130_十字环岛识别.md 的表格。
// 上车后先看 CSV 的 open_rows / open_pct 两列，若直道或 180° 也频繁触到 4 行，就把 ELEMENT_OPEN_ROWS 往上抬。
#define ELEMENT_OPEN_ROWS           (4U)        // 至少这么多行张开
#define ELEMENT_OPEN_NEAR_ROWS      (2U)        // 且其中至少这么多行落在近端(y >= TRACK_OPEN_NEAR_ROW)
#define ELEMENT_OPEN_CONFIRM_MS     (40U)       // 连续满足多久才开始接管（2 帧）
#define ELEMENT_OPEN_CLEAR_MS       (60U)       // 连续不满足多久算开口已闭合（3 帧）
#define ELEMENT_RING_ENTER_MS       (250U)      // 开口持续超过此值仍未闭合 -> 认作环岛
#define ELEMENT_RING_SIDE_VOTES     (3)         // 进 RING 还要求开口偏向连续同号（去掉对称大平面）
#define ELEMENT_RING_CLEAR_MS       (100U)      // 环里开口闭合的确认时间（比十字长，防出口反复）
#define ELEMENT_RING_MAX_MS         (4000U)     // 单个元素的总时长上限(从进入 OPEN 算起)；超时也退出, 不能无限接管
                                                // 2026-11-29: 2500 太紧。元素内 LOST 时按 60% base 盲走,
                                                // base=14 约 0.28 m/s -> 0.17 m/s, 2500 ms 只够 0.42 m,
                                                // 而一个十字连进出口要 0.5~0.9 m。4 s 在同样速度下给到 0.68 m,
                                                // base=20 时更宽裕。
#define ELEMENT_COOLDOWN_MS         (300U)      // 退出后冷却，防止出口余波重新触发

//====================================================3. 引导量=========================================================
// 只降速，不改转向值本身：
//   十字里"保持进入时的转向"是对的（本来就要直着穿过去），
//   环里反而必须让真实单边补线继续主导，强行限幅会让车转不够、贴着岛走。
// 因此这里只有 base_scale 和 hold_valid 两个执行量。
#define ELEMENT_OPEN_BASE_SCALE     (85U)       // OPEN 阶段基础速度百分比
#define ELEMENT_RING_BASE_SCALE     (78U)       // RING 阶段基础速度百分比
#define ELEMENT_CROSS_BASE_SCALE    (95U)       // V5.7: 十字穿越阶段基础速度百分比
                                                //   十字是“直着穿过去”, 路径由 track.c 的 Hermite
                                                //   主动给出, 不需要旧 OPEN 的 85% 保守值。
                                                //   但第一次上车先留 5% 余量, 验证路径连续后再改 100。
#define ELEMENT_NONE_BASE_SCALE     (100U)

typedef struct
{
    uint8 active;                               // 1 = 控制层按下面两个量执行
    uint8 state;                                // ELEMENT_STATE_xxx
    uint8 type;                                 // ELEMENT_TYPE_xxx（实时标签 + 最近一次归档）
    int8  dir;                                  // -1 开口在左, +1 开口在右, 0 不明
    uint8 base_scale;                           // 基础速度百分比
    uint8 hold_valid;                           // 1 = 保持进入时的转向，不做新的修正
} element_guidance_t;

extern element_guidance_t element_guidance;

//====================================================4. 接口===========================================================
void element_init(void);
void element_reset(void);
void element_update(uint32 frame_id, uint32 now_ms, uint8 running);

#endif

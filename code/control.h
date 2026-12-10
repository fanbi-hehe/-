#ifndef _CONTROL_H_
#define _CONTROL_H_

#include "zf_common_headfile.h"
#include "code/motor_encoder.h"
#include "code/track.h"

// Gitee baseline hardware mapping is retained.
#define CTRL_LEFT_WHEEL         (MOTOR_1)
#define CTRL_RIGHT_WHEEL        (MOTOR_2)
#define CTRL_LEFT_ENC_DIR       (-1)
#define CTRL_RIGHT_ENC_DIR      (+1)
#define CTRL_LEFT_MOTOR_SIGN    (+1)
#define CTRL_RIGHT_MOTOR_SIGN   (+1)

#define CTRL_SPEED_FULL         (120)
#define CTRL_SPEED_LIMIT_PCT    (20)
#define CTRL_SPEED_LIMIT        ((int16)((int32)CTRL_SPEED_FULL * CTRL_SPEED_LIMIT_PCT / 100))
#define CTRL_EXTENDED_SPEED_LIMIT   (60)
#define CTRL_EXTENDED_SPEED_DEFAULT (1)   /* 2026-12-08: 开, 让直道真能到 24 (限速 24 时会被 24/(1+|ratio|) 压到 22); 上限由随速调度兜住 */
/* ---- 随速调度 (2026-12-08) -------------------------------------------------
 * 直道 / 弯道 / 元素 三档速度, 只压 base, 完全不碰前瞻行.
 *   直道: 上限 24;  元素段: 固定 18;  弯道: 按曲率从 24 线性压到 16.
 *   d2 用滤波值(|d2| EMA tau=100 ms). 实测量程: 直道 0~4 / S 弯 6~11 / 急弯 14.
 *   d2 <= 5 视为直道; d2 >= 14 压到 16 封底.
 * 注意: 元素层 element_guidance.active 一旦置位(含误触发/卡住), 这一段就固定给 18;
 *       直道上只跑 18 就是元素层卡死的信号, 按 `?` 看 el st. */
#define CTRL_SCHED_ENABLE           (1)
#define CTRL_SCHED_BASE_STRAIGHT    (24)   /* 直道速度上限.
                                            *
                                            * 2026-12-08 21:45: 28 -> 24 回退. 28 跑了两次
                                            * (21:36 / 21:42) 都比 24 差:
                                            *   |dev| 均值 20.2 -> 27.6, la1 8.9 -> 14.9,
                                            *   mean|ddev| 1.04 -> 2.23, |dev|>40 占比 19% -> 27%.
                                            * 原因不是视觉, 是权限: 差速量 = base x Kd_eff x dev
                                            * = 0.04 x dev (与车速无关, 这是 GAIN_REF_BASE=20 的设计),
                                            * 而弯里需要的差速 ∝ v —— 28 比 24 少 17% 权限, 车跑宽.
                                            * 要再提速, 先抬 CTRL_GAIN_REF_BASE 20 -> 24 (差速 +20%),
                                            * 再动这里. 一次只动一个.
                                            *
                                            * 历史: [V5.32] 24->20 是因为"环岛接近段也跑这个速度,
                                            * 24 时环岛锁点/入口判据会漂"; 现在 ELEMENT_ENABLE=0,
                                            * 环岛层整层不跑, 这个顾虑不成立; 重开时环岛段由
                                            * CTRL_SCHED_BASE_RING_REF(18) 兜住. */
#define CTRL_SCHED_DEV_GUARD_EN     (0)    /* 2026-12-08 21:50: 默认关.
                                            * 它(和 STRAIGHT=28 一起)是 21:42 "使劲打摆"的来源:
                                            * base 被劈成 16/20/28 三档逐帧跳. 回到 21:21 那套
                                            * (实测最好: |dev| 中位 12, mean|ddev| 1.04) 时它不存在.
                                            * 想再试就把这个改 1, 并且必须先确认 base 已经是 24. */
#define CTRL_SCHED_DEV_GUARD        (20)   /* 2026-12-08: dev 兜底起点(连续映射, 不是阈值开关).
                                            * |dev| 20 -> 35 之间, base 从 STRAIGHT 线性压到 BASE_DEV.
                                            * 依据: base>=27 的帧里有 299 帧 |dev|>=30(最大 67),
                                            * 车在弯里却按直道速度跑, 而曲率在那些帧恰好算不出来. */
#define CTRL_SCHED_DEV_FULL         (35)   /* |dev| >= 此值 -> base 降到下面那档 */
#define CTRL_SCHED_BASE_DEV         (18)   /* dev 兜底档 */
#define CTRL_SCHED_BASE_ELEMENT     (18)
#define CTRL_SCHED_BASE_RING_REF    (18)   /* [V5.32] 环岛段速度 = 18 × 相位缩放(入环 12.6/环内 15.3/RECOVERY 17.1)
                                           * = 13:07 那版(base18)的实际速度；候选期就开始锁，不跟用户阶段速度。 */
#define CTRL_SCHED_DROP_STEP        (2.0f) /* 每 20 ms 允许往下掉几档.
                                            * 原来 clamp 是瞬间跳(一帧能掉 6 档), 而回升是 2/帧 ->
                                            * 速度是"瞬间掉 + 慢慢回"的锯齿, 差速跟着跳, 就是打摆. */
#define CTRL_SCHED_BASE_MIN         (19)   /* 2026-12-08 21:55: 16 -> 19. 实测 base<=17 占 20% 的
                                            * 跑车时间, 那部分 |dev| 均值 23.2 —— S 弯被压到 16,
                                            * 一进一出就是掉 6~10 档再涨回来, 手感就是"磕绊". */
#define CTRL_SCHED_D2_LO            (9)    /* 2026-12-08 21:55: 5 -> 9. |d2| 6~10 分层对应的
                                            * |turn| 只有 28~44, 那是缓弯, 不该开始掉速度. */
#define CTRL_SCHED_D2_HI            (22)   /* 14 -> 22: 只有 |d2| >= 22 才压到封底 */

// 20 ms incremental PI. Floating conversion keeps the same units and formula.
/* 2026-12-10: 拐弯灵敏度(百分比). 100 = 原样; 只缩放最终转向比, 不碰标定.
 * 现场调: 串口 8 = +5%, 9 = -5%, 范围 60~160. */
/* 2026-12-10: 宽度模型合格率低于阈值时, 最终转向按 CTRL_WFIT_SCALE_MILLI 缩放.
 * 离线三圈录像验证: P90 115→69‰, |turn|>=150‰ 4.6%→0.3%, 可信帧不受影响. */
#define CTRL_CROSS_BASE_CAP      (20U)    /* 2026-12-10: 十字段 base 上限(≈0.40 m/s) */
#define CTRL_CROSS_CAP_HOLD_MS   (600U)   /* 盲区结束后再压这么久 */
#define CTRL_WFIT_SUPPRESS_PCT   (60U)    /* w_fit 低于此值 = 几何不可信 */
#define CTRL_WFIT_SCALE_MILLI    (500U)   /* 不可信帧转向 ×0.5 */
#define CTRL_STEER_SENS_DEFAULT (95U)     /* 2026-12-10: 用户现场调定的 95, 烧录后保持 */
void   control_set_steer_sens(uint16 pct);
uint16 control_get_steer_sens(void);

#define CTRL_SPEED_KP           (9.0f)
#define CTRL_SPEED_KI           (16.0f)  /* 2026-12-08: 4 -> 16. 占空比<->速度约 160 duty/单位,
                                           * 原来 KI=4 补 4 个单位的轮速差要 40 帧(0.8 s),
                                           * 发车时两轮起步不一致会把车掰歪; 16 只要 10 帧(0.2 s) */
#define CTRL_SPEED_FF           (160.0f)
#define CTRL_SPEED_TRIM_MAX     (4000.0f)
#define CTRL_DUTY_MAX           (PWM_DUTY_MAX)

#define CTRL_STEER_SIGN         (+1)
/* 2026-12-08: |dev| >= 这个值时中线已经贴着图像边界(或 187 坏列), 测量不可信,
 * 转向按这个值算, 不再按比例放大. 实测贴边帧 |turn| 均值 207, 是平时的 3 倍. */
#define CTRL_DEV_USE_MAX        (88)
#define CTRL_DEV_KP_DEFAULT     (0.0020f)   /* 2026-12-04 实测: 0.0025 在 base20 直道等幅摆(-35px), 0.0020 立刻收敛 */
#define CTRL_DEV_KP_REF_ROW     (59U)       // V5.4.6: Kd 的标定行. 59 是 28 cm 机位下与 11-28 的 40 行等价的预瞄点
#define CTRL_DEV_KP_REF_MM      (403.0f)    // REF_ROW 到车头的距离(mm), 来自实测行->距离表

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
/* ---- 2026-12-08: 单边估计帧降权 ------------------------------------------
 * la_src != 1 (前瞻行中线靠单边补线/无效) 时, dev 里混着"补线误差", 不是纯横向偏差.
 * 实测: la_src=1 的 |dev| 中位 6 px / |turn| 30; la_src=2 是 36 px / 77, 而且其中
 * 56% 的帧连宽度模型都没成立(w_fit=0), 那批 |dev| 中位 41 px、|turn| 94.
 * 所以这时只把由 dev 派生的两项 (P 与 D) 乘这个系数, trend 不乘 (它来自拟合, 用真实行).
 * `(` / `)` 每次 -/+ 0.05; 1.00 = 原行为. */
/* ---- 2026-12-08 23:20: 环岛转向偏置的总闸 -------------------------------
 * 元素层本身(V5.14 那条路)不干扰正常循迹: element.c 里非环岛一律 steer_bias=0、
 * hold_valid=0、RING 100% / CROSS 95%.
 * 真正干扰的是 element_ref 自己的环岛八态: 2026-12-08 23:10:31~23:10:55 连续 24 s
 * (241 帧) phase 全部非 0, miss_right 中位 85 / p90 90 (右侧整片丢线), w_fit=0 占 51%
 * —— 急弯里内侧边线出画就把"参考实现"点着了. 其中 ENTRY 相位给 steer_bias = ±100,
 * 直接加在 target_ratio 上(相当于 dev 60 px 的 P 项) -> 这就是"拐得那么狠".
 * 所以: 元素层照跑(速度/phase 遥测都在), 只把这个偏置挡在转向之外.
 * 那条线把入口判据收紧后再设 1; 要测真环岛也得先设 1. */
#define CTRL_ELEMENT_BIAS_EN    (1)   /* [V5.48] 0 -> 1: 这一位是"环岛识别了却不拐"的直接原因。
                                       * 59f0683 在 ELEMENT_ENABLE 被关掉时顺手把偏置挡在转向之外,
                                       * 之后一直没打开 -> 环岛阶段 bias(±100/±50) 从来没进过转向,
                                       * 入环只剩 base 律(P+trend ≈ ±40), 车直着开出去。 */
#define CTRL_LA2_GAIN_DEFAULT   (1.00f)   /* 2026-12-08 21:36 实测: 0.70 过不了弯 ——
                                          * la_src=2 的 |turn| 从 76 掉到 52, |dev| 从 33 涨到 40,
                                          * |dev|>40 占比 19% -> 35%. 差速量本来就与 base 无关
                                          * (0.04 x dev), 再乘 0.7 就只剩 0.028 x dev, 拐不动.
                                          * 保留这个开关( `(` / `)` )但默认关, 想试 0.85 可以现场调 */
#define CTRL_LA2_GAIN_MIN       (0.30f)
#define CTRL_LA2_GAIN_MAX       (1.00f)
#define CTRL_LA2_GAIN_STEP      (0.05f)

#define CTRL_DEV_RATE_ENABLE    (1)
/* [V5.33] 环岛窗口内改用 13:07 那版转向律(纯 P + 后方 trend, 不加 D 项).
 * 为什么: 环岛的阶段偏置(入环 100/环内 0/EXIT1 100/EXIT2 50 milli)、出环帧数、
 *   补线偏移都是在"没有 D 项 + trend 看后方 + base 12.6~17.1"那套下标定的;
 *   新基础环的 D 项在入环那一下能多给 30~60 milli(dev 被 120 px/s 限幅),
 *   等于把 AB 实测调好的偏置又加了一档. 想用新律试环岛就把它改 0. */
#define CTRL_RING_LEGACY_STEER  (1)
/* [V5.34] 环岛窗口内的总转向封顶(ratio). 出环时 base 线的 dev 是单边补出来的,
 * `la_src=2`+`w_fit=0` 时完全不可信: 2026-12-08 22:26 那次 dev 顶到 +93,
 * P 项自己给 186 milli, 再叠 EXIT2 的 +50 就冲到 292 milli(接近 0.30 满舵) -> 车飘。
 * 出环实际只需要 ~0.15, 封到 0.20 不影响拐出去。 */
#define CTRL_RING_TURN_CAP      (0.24f)  /* [V5.49] 0.20 -> 0.24: 2026-12-10 12:14 右环出环
                                          * dev=84~89 时 P 项自己就 168~178, 加 bias 100 = 278 ->
                                          * 一直被 0.20 砍在 200, 出环拐不够(右环旁边是白柜子, 直接撞)。
                                          * 满舵 0.30, 0.24 = 8 成。 */
/* [V5.48] 环岛窗口内 trend 的限幅(px): 实测环岛口 trend_lag 到 -60~-120(≈-84~-168 milli),
 * 会把 ±100 的阶段偏置抵掉大半。限到 ±25 px ≈ ±35 milli。 */
#define CTRL_RING_TREND_CLAMP   (25)
/* [V5.53] 环岛窗口内 dev 每帧最多变化多少 px。2026-12-10 19:33 #1 右环环内 dev
 * 在 -56~+55 之间翻, 命令 -141~+282 来回甩(σ=110); 限到 6 让同一次翻号摊到 10+ 帧。 */
#define CTRL_RING_DEV_STEP      (6)
/* [V5.53] 环岛窗口内 dev 每帧最多变化多少 px。2026-12-10 19:33 #1 右环环内 dev
 * 在 -56~+55 之间翻, 命令 -141~+282 来回甩(σ=110); 限到 6 让同一次翻号摊到 10+ 帧。 */
#define CTRL_RING_DEV_STEP      (6)
/* [V5.55] 环岛窗口内单向约束: 基础律不许往环的反方向打。
 * 2026-12-10 19:55 左环 INSIDE 里 dev 翻成正 +50, 命令 +130 -> 车直着出去/往右。 */
#define CTRL_RING_ONE_WAY       (1)
/* [V5.37] 环岛窗口刚结束、视野还是 LOST 时的宽限(ms)。
 * 2026-12-08 22:54 右环: RECOVERY 清窗口后画面仍是整片白(path=LOST)、元素不 active,
 * LOST 分支按"停车"处理 -> base 150->0、轮速 ->0, 车停在出口。
 * 宽限期内按"元素窗口内 LOST"走: 转向保持 + base_cmd x 60%。 */
#define CTRL_RING_LOST_GRACE_MS (1200U)
#define CTRL_DEV_RATE_T         (0.25f)   /* 2026-12-08 晚: 试过 0.40, 变差 —— 同一 fit 设置下
                                           * mean|dturn| 6.6->11.6, |dturn|>=30 占比 3.4%->10.3%,
                                           * 掉线踢腿峰值 70->96, 而 dev 没变好. 超前项在放大速率噪声,
                                           * 所以回到 0.25 (实测这一档最干净). */
#define CTRL_DEV_RATE_T_MIN     (0.00f)
#define CTRL_DEV_RATE_T_MAX     (0.60f)
#define CTRL_DEV_RATE_T_STEP    (0.05f)
#define CTRL_DEV_RATE_MAX       (120.0f)   /* px/s: 微分输入限幅.
                                           * 2026-12-08: 250 -> 120. 实测过零处 |ΔD| 最大 250 milli
                                           * = 撞限幅; 直道摆动峰值速率约 90 px/s, 120 留 30% 余量够用,
                                           * D 项上限也从 104 降到 50 milli. */
#define CTRL_DEV_TRK_A          (0.55f)
#define CTRL_DEV_TRK_B          (0.16f)
/* 随速增益衰减 (2026-12-04): 差速量 = base x ratio, 所以航向环增益正比于车速.
 * base 低于参考值不降(低速保持原来的灵敏), 高于参考值按 参考/实际 衰减,
 * 最多降到 CTRL_GAIN_SCALE_MIN. 实测边界: base20 稳, base22 起振, base24 等幅, base26 出线. */
#define CTRL_GAIN_REF_BASE      (20)        /* 参考 base: <= 它不降增益.
                                          * 2026-12-08: 22 -> 20. 判据是乘积 base x deff:
                                          * 稳定点 20.4x0.00189=0.0386, 24x0.00173=0.0415 越界(实车 24 档振幅 10->26 增长);
                                          * 参考 20 后 22/24/26 档都回到 0.0378 */
#define CTRL_GAIN_SCALE_MIN     (0.65f)     /* 增益最多降到 65% */
#define CTRL_TREND_KP_DEFAULT   (0.0008f)
#define CTRL_TREND_FF_DEFAULT   (0.0006f)   /* 2026-12-08 23:10: 试过 Kt 0.0010 / Kff 0.0008
                                             * (+29%, 想要弯再提前打一点) -> 实车不要, 已改回原值.
                                             * 结论: 加 trend 增益会把弯里的东西一起放大, 不是干净的提前. */
#define CTRL_FILTER_ALPHA       (0.50f)   // V5.4.6 回退到已验证值: 11-29 日志反算 0.0023*dev+(kt+kff)*trend 与 ratio_raw 相关 0.999,
#define CTRL_TURN_RATIO_MAX     (0.30f)
#define CTRL_RATIO_SLEW_DEFAULT (0.07f)   // per 20 ms reference; scaled by real frame dt
                                          // V5.4.6 回退: 同一份日志里斜率限幅只有 2/448 帧生效, 0.12 无害但也无用; 回 0.07 保持与 11-28 一致
#define CTRL_FRAME_REF_MS         (20.0f)
#define CTRL_FRAME_DT_MAX_MS      (40U)
// V5.4.6: 曲率自适应前瞻 (`!`). 三档 S0/S1/S2 + 滞回 + 每步限幅 + 换档要连续确认.
//   判据是 track_debug_curv_d2 (三点二阶差分, 量纲 d2 ~= 9500/R(mm)):
//     |d2| <= S1-HYST -> S0 直道/缓弯(65 行);  S1..S2 -> S1 过渡(56 行);  |d2| > S2+HYST -> S2 急弯/180(47 行)
//   ** 行号小 = 看得远 ** (技术文档 6 的实测行->距离表): 65 行 = 368 mm 是三档里最近的,
//   47 行 = 484 mm 是最远的. 即 S0 = 看近(贴线), S2 = 看远(早拐) —— 行号大 = 近.
//   2026-11-29 实测: 直道 65 行不画龙, 急弯 47 行提前量够 -> 数值一律不动, 只把名字与注释改对
//   (原名 FAR/MID/NEAR 正好和距离相反, 见 docs/记录/20261130_复盘_提速与十字计划.md 2.4).
//   换机位要连 ctrl_la_dist_tab[] 一起重算, 否则 Kd 绑定和这三档都会偏.

// V5.9: 曲率联动 (`9`) —— 一个曲率观测 + 一个时间常数, 同时决定 车速上限 / 前瞻 / 转向前馈.
//   推导: 弯里 dev ≈ f·L/(2R), 而 L = v·T  =>  dev = f·v·T/(2R)
//         限住 dev <= D  =>  v <= 2·D·R/(f·T)
//   取 D = f/2 = 70 px 时化简成  v <= R/T, 也就是"车速(mm/s) ≈ 半径(mm)".
//   L 由 v·T 自动给出: 只要速度被这个上限压住, L <= R 自动成立, dev 不会撞 ±94 的硬顶.
//   所以"车速上限"和"前瞻上限"不是两个参数, 是同一个约束的两个投影, 不要分开调.
//   保守档: T=1.0 s, D=70 px -> base 20 完全不变, base 26/30 在 R<520/600 mm 的弯里
//   自动退回等效 base R/20. 想让弯里更快, 只有压 T 或放宽 D 两条路, 两条都要曲率前馈兜底.
#define CTRL_LINK_CAP_TAU_MS        (100.0f)    // |d2| 滤波时间常数; 单帧尖峰不许直接砍速度


// V5.8: 曲率前馈 —— 弯里的转向比由几何给, dev 只做残差修正.
//   现状只有 P: ratio = kd*dev + (kt+kff)*trend. 要产生 0.18 的转向比就得先有
//   0.18/0.00217 = 83 px 的偏置, 而半车道在 469 mm 处只有约 65 px -> 急弯只能骑到边上撑转向.
//   d2 量纲 d2 ~= 9500/R(mm); 这台车 ratio ~= 76/R(mm) => kc 物理估算 0.008.
//   kc 的符号和数值必须实车标定: `>`/`<` 各 +-0.002, 不用重编译. 0 = 关(= 当前行为).
#define CTRL_CURV_FF_GAIN_DEFAULT   (0.0f)      // ratio / 每单位 d2
#define CTRL_CURV_FF_GAIN_STEP      (0.002f)
#define CTRL_CURV_FF_GAIN_MAX       (0.020f)
#define CTRL_CURV_FF_DB             (5)         // 死区(px): |d2| <= 此值不给前馈(直道 d2 噪声 0~4)
#define CTRL_CURV_FF_MAX            (0.20f)     // 前馈单项上限(ratio)
// V5.8: 随速基准前瞻 (`6`). 1 = 基准行按 base 查表, 目标提前量恒 ~1.0 s; 0 = 用曲率三档.
//   注意: `9`(曲率联动) 打开时本项被它接管 —— 前瞻跟着**限速后的实际车速**走.
//   为什么需要: base 30(0.60 m/s) 配 420 mm 只有 0.70 s -> 直道发散(2026-11-30 实测打转).
//   基准表: 20 -> 59 行(400 mm), 24 -> 47(484), 28 -> 38(568), 30 -> 35(596).
#define CTRL_LIMIT_NONE             (0)
#define CTRL_LIMIT_OUTER_WHEEL      (1)
#define CTRL_LIMIT_RECOVERY         (2)
#define CTRL_LIMIT_WHITEOUT         (3)
#define CTRL_LIMIT_CURVE            (4)
#define CTRL_LIMIT_ELEMENT          (5)         // V5.4.4: 元素层降速/保持

#define CTRL_BASE_DEFAULT       (14)
#define CTRL_BASE_MAX           (120)
/* 2026-12-08: 慢启动. 电机最开始那一下响应不好(一顿/一轮先动), 原来 0->24 只要 0.24 s,
 * 等于一步到位. 现在起步 CTRL_SOFT_START_MS 内把 base 按时间线性放开:
 *     base_cap = base_target * t / CTRL_SOFT_START_MS
 * 1 s 从 0 到 24 就是 0.48/帧 —— 比 CTRL_RAMP(2/帧) 慢 4 倍, 由它主导.
 * 设 0 就关掉慢启动, 回到 2/帧. */
#define CTRL_SOFT_START_MS      (1000U)
#define CTRL_RAMP               (2.0f)
#define CTRL_WHITEOUT_MIN_SCALE (0.70f)
#define CTRL_WHITEOUT_FOLLOW_SCALE (0.70f)
#define CTRL_RECOVERY_SCALE     (0.85f)

#define CTRL_VISION_TIMEOUT_MS  (60U)
#define CTRL_STALL_DUTY         (9500)
#define CTRL_STALL_SPEED        (6.0f)
#define CTRL_STALL_MS           (400U)
#define CTRL_REVERSE_DUTY       (8500)
#define CTRL_REVERSE_SPEED      (6.0f)
#define CTRL_REVERSE_MS         (300U)
#define CTRL_FAULT_BRAKE_MS     (100U)

#define CTRL_CAL_DUTY           (2000)
#define CTRL_CAL_MS             (300)
#define CTRL_RUN_TIME_MS        (0)          // 0 = disabled, retained from baseline
#define CTRL_KEY_START_EN       (1)

#define CTRL_SPEED_EMA_ALPHA    (0.40f)
#define CTRL_LOG_SIZE           (448)       // V5.4.4: 448 x 51 B = 22.8 KB = 9.0 s, 比 V5.4.3 的 24 KB 还小
#define CTRL_ELEMENT_HOLD_ALPHA (0.35f)     // V5.4.4: 元素开口内每帧向"进入时的转向"收敛的比例
#define CTRL_ELEMENT_LOST_SCALE (0.60f)     // V5.4.4: 元素窗口内判 LOST 时的速度系数(不再刹车, 见 control.c LOST 分支)

typedef enum
{
    CTRL_IDLE = 0,
    CTRL_RUN,
    CTRL_FAULT,
    CTRL_CALIB
} control_state_enum;

typedef enum
{
    CTRL_FAULT_NONE = 0,
    CTRL_FAULT_VISION_TIMEOUT,
    CTRL_FAULT_STALL_LEFT,
    CTRL_FAULT_STALL_RIGHT,
    CTRL_FAULT_ENCODER_REVERSE,
    CTRL_FAULT_ESTOP
} ctrl_fault_enum;

typedef enum
{
    CTRL_SPEED_FILTER_RAW = 0,
    CTRL_SPEED_FILTER_AVG3,
    CTRL_SPEED_FILTER_AVG5,
    CTRL_SPEED_FILTER_EMA,
    CTRL_SPEED_FILTER_MODE_NUM
} ctrl_speed_filter_enum;

void  control_init(void);
void  control_task(void);                    // 20 ms PIT
void  control_vision_update(void);           // once per processed frame
void  control_notify_frame(void);            // once per completed camera frame
void  control_start(void);
void  control_stop(void);
void  control_clear_fault(void);
void  control_emergency(void);
uint8 control_get_fault(void);
uint8 control_take_fault_event(void);
void  control_calibrate(void);               // baseline lifted-wheel direction calibration

void  control_set_base_cmd(int16 base);
int16 control_get_base_cmd(void);
void  control_toggle_steer_sign(void);
int8  control_get_steer_sign(void);

void  control_adjust_dev_kp(int16 dir);
void  control_adjust_trend_kp(int16 dir);
void  control_adjust_trend_ff(int16 dir);
void  control_adjust_ratio_slew(int16 dir);
void  control_adjust_lookahead(int16 dir);
void  control_adjust_curv_ff(int16 dir);
int16 control_get_curv_ff_x10000(void);
void  control_toggle_extended_speed(void);
uint8 control_get_extended_speed(void);
int16 control_get_speed_limit(void);
uint8 control_get_limit_reason(void);
uint32 control_get_frame_dt_ms(void);
int16 control_get_dev_kp_x10000(void);        // V5.4.6: 绑定参数(REF_ROW 上的 Kd)
int16 control_get_dev_kp_eff_x10000(void);    // 当前前瞻行上实际生效的 Kd
int16 control_get_trend_kp_x10000(void);
int16 control_get_trend_ff_x10000(void);
int16 control_get_ratio_slew_milli(void);
void  control_toggle_dev_rate(void);          /* 2026-12-08: `4` dev 速率项开关 */
uint8 control_get_dev_rate_en(void);
void  control_adjust_dev_rate_t(int16 dir);   /* `{` / `}` */
int16 control_get_dev_rate_t_x1000(void);
int16 control_get_dev_rate(void);             /* px/s, 跟踪器输出(示波器 ch9) */
int16 control_get_dev_rate_term_milli(void);  /* 速率项折算成的 ratio 千分 */
void  control_adjust_la2_gain(int16 dir);     /* ( / ) */
int16 control_get_la2_gain_x100(void);

void  control_cycle_speed_filter(void);
uint8 control_get_speed_filter(void);
int16 control_get_raw_speed_l(void);
int16 control_get_raw_speed_r(void);

void  control_log_reset(void);
void  control_log_dump(void);
uint16 control_log_count(void);

uint8 control_get_state(void);
int16 control_get_base(void);
int16 control_get_base_out(void);
int16 control_get_steer(void);               // display only: rounded current differential
int16 control_get_turn_milli(void);
int16 control_get_target_l_x10(void);
int16 control_get_target_r_x10(void);
int16 control_get_speed_l(void);
int16 control_get_speed_r(void);
int16 control_get_speed_l_x10(void);
int16 control_get_speed_r_x10(void);
int16 control_get_duty_l(void);
int16 control_get_duty_r(void);
int16 control_get_pid_out_l(void);
int16 control_get_pid_out_r(void);
int8  control_get_enc_dir_l(void);
int8  control_get_enc_dir_r(void);
int16 control_get_run_left_s(void);
uint8 control_take_run_done(void);

void  control_set_speed_pid(float kp, float ki, float ff);
int16 control_get_speed_kp_x100(void);
int16 control_get_speed_ki_x100(void);
int16 control_get_speed_ff_x100(void);

#endif

# -*- coding: utf-8 -*-
"""patch_la2gain.py -- 单边估计帧降权: la_src != 1 时 P/D 项乘 0.70

数据 (21:21 那轮, A+B 两段):
  la_src=1  n=1276  |dev| 均值  9.9  中位  6  p90 22  <=5px 46%  |turn| 30
  la_src=2  n=1147  |dev| 均值 33.5  中位 36  p90 52  <=5px  9%  |turn| 77
  再分一层 (la_src=2 内部按宽度模型):
      w_fit>0  n=497  |dev| 27.7 中位 27  <=5px 16%  |turn| 55
      w_fit=0  n=637  |dev| 37.9 中位 41  <=5px  3%  |turn| 94
  也就是说: 一旦靠单边补线, dev 就不是"横向偏差", 而是"补线误差 + 真偏差"的混合,
  而且那 56% 连宽度模型都没成立. 车的转向输入被这份不可信的测量推着走 ——
  这就是弯里/S 弯里"毛"的最后一块.

做法: la_src != 1 时, 只把由 dev 派生出来的两项 (P 和 D) 乘 CTRL_LA2_GAIN, trend 不动
(trend 来自拟合, 用的是整条线上的真实行, 不依赖前瞻行那一个点).
`(` / `)` 每次 -/+ 0.05, 现场 A/B; 设 1.00 就退回原行为.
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


# ------------------------------------------------------------------ control.h
p = "code/control.h"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "#define CTRL_DEV_RATE_ENABLE    (1)",
        """/* ---- 2026-12-08: 单边估计帧降权 ------------------------------------------
 * la_src != 1 (前瞻行中线靠单边补线/无效) 时, dev 里混着"补线误差", 不是纯横向偏差.
 * 实测: la_src=1 的 |dev| 中位 6 px / |turn| 30; la_src=2 是 36 px / 77, 而且其中
 * 56% 的帧连宽度模型都没成立(w_fit=0), 那批 |dev| 中位 41 px、|turn| 94.
 * 所以这时只把由 dev 派生的两项 (P 与 D) 乘这个系数, trend 不乘 (它来自拟合, 用真实行).
 * `(` / `)` 每次 -/+ 0.05; 1.00 = 原行为. */
#define CTRL_LA2_GAIN_DEFAULT   (0.70f)
#define CTRL_LA2_GAIN_MIN       (0.30f)
#define CTRL_LA2_GAIN_MAX       (1.00f)
#define CTRL_LA2_GAIN_STEP      (0.05f)

#define CTRL_DEV_RATE_ENABLE    (1)""",
        "LA2_GAIN macro")
t = sub(t, "int16 control_get_dev_rate_term_milli(void);  /* 速率项折算成的 ratio 千分 */",
        "int16 control_get_dev_rate_term_milli(void);  /* 速率项折算成的 ratio 千分 */\r\n"
        "void  control_adjust_la2_gain(int16 dir);     /* ( / ) */\r\n"
        "int16 control_get_la2_gain_x100(void);",
        "LA2_GAIN proto")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ control.c
p = "code/control.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, "static int16  ctrl_dev_rate_milli = 0;",
        "static int16  ctrl_dev_rate_milli = 0;\r\n"
        "static float  ctrl_la2_gain = CTRL_LA2_GAIN_DEFAULT;      // 2026-12-08: 单边估计帧的 P/D 降权",
        "LA2 static")
t = sub(t, """            target_ratio = (ctrl_dev_kp * ctrl_dev_f + dev_rate_term +
                            ctrl_trend_kp * ctrl_trend_f +
                            ctrl_trend_ff * (float)track_trend +
                            ctrl_curv_ff_term()) * ctrl_steer_sign;""",
        """            /* 2026-12-08: la_src != 1 (单边补线/无效) 时, dev 里混着补线误差,
             * P 与 D 两项一起降权; trend 来自拟合(用真实行), 不降. */
            dev_gain = (1U == (uint8)track_debug_la_src) ? 1.0f : ctrl_la2_gain;
            target_ratio = ((ctrl_dev_kp * ctrl_dev_f + dev_rate_term) * dev_gain +
                            ctrl_trend_kp * ctrl_trend_f +
                            ctrl_trend_ff * (float)track_trend +
                            ctrl_curv_ff_term()) * ctrl_steer_sign;""",
        "LA2 in law")
t = sub(t, "    float dev_rate_term;", "    float dev_rate_term;\r\n    float dev_gain;", "dev_gain var")
t = sub(t, "int16 control_get_dev_rate_term_milli (void) { return ctrl_dev_rate_milli; }",
        """int16 control_get_dev_rate_term_milli (void) { return ctrl_dev_rate_milli; }

void control_adjust_la2_gain (int16 dir)
{
    ctrl_la2_gain = ctrl_clampf(ctrl_la2_gain + (float)dir * CTRL_LA2_GAIN_STEP,
                                CTRL_LA2_GAIN_MIN, CTRL_LA2_GAIN_MAX);
}
int16 control_get_la2_gain_x100 (void) { return ctrl_round_i16(ctrl_la2_gain * 100.0f); }""",
        "LA2 accessor")
io.open(p, "w", encoding="gbk", newline="").write(t)

# ------------------------------------------------------------------ cpu0_main.c
p = "user/cpu0_main.c"
t = io.open(p, encoding="gbk", newline="").read()
t = sub(t, """            else if(ch == ',')""",
        """            else if((ch == '(') || (ch == ')'))       // 2026-12-08: 单边帧降权系数
            {
                control_adjust_la2_gain((int16)((')' == ch) ? +1 : -1));
                printf("la2_gain=%d/100 (la_src!=1 时 P/D 乘这个数)\\r\\n",
                       (int)control_get_la2_gain_x100());
            }
            else if(ch == ',')""",
        "LA2 key")
io.open(p, "w", encoding="gbk", newline="").write(t)
print("done")

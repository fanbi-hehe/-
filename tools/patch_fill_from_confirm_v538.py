#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_fill_from_confirm_v538.py -- 撤销 V5.34 的"补线只从 ENTRY 起"，恢复 13:07 那套。

用户定版（2026-12-10 11:0x）："补线试试，S 弯几乎没有误判，应该没问题"。

依据（今天 10:52 那趟，左环）：
  ENTRY  偏置 -100，实测 turn 只有 -15  → 基础律给了 ≈ +85，把入环偏置抵掉了
  INSIDE 偏置 0，  turn ≈ +10/-15      → 基础线判"前方是直的"
  反算老定义 trend_lag = ±110 px ≈ ±160 milli（是偏置 ±100 的 1.6 倍，方向相反）
  V5.34 把补线推迟到 ENTRY 起，ENTRY 那 0.2 s 拿到的还是原始环口几何 → trend 最大、最反。
  13:07 那版补线从 CONFIRM/APPROACH 就写，到 ENTRY 时中线已经是环岛线。

改动：`element_ref.c` `eref_element_handle()` —— 恢复"只要 s_rings != 0 就 Ring_Rebuild_Fill()"。
保留：FUSE=0、接管门槛 ENTRY、0.20 封顶、白海宽限、APPROACH 90% —— 这些跟补线是两件事。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = """    /* [V5.34] 补线从 ENTRY 起才生效（原来 CONFIRM/APPROACH 也在重画中线）。
       2026-12-08 22:24 那次 3 个假锁定都死在 APPROACH，却已经按环岛逻辑改写了 5 s 的中线,
       基础循迹跟着一条"想象中的环岛中线"走 —— 这是"每个弯道都怪"的主因, 比降速更严重。
       状态机照常跑、照样能自然 abort；真环岛的接近段用回基础循迹自己的线。 */
    if(1 == s_rings)
    {
        Ring_State_Update();
        if((1 == s_rings) && ((uint8)s_ring_phase >= (uint8)EREF_RING_ENTRY))
        {
            Ring_Rebuild_Fill(1U);
        }
    }
    else if(2 == s_rings)
    {
        Ring_State_Update();
        if((2 == s_rings) && ((uint8)s_ring_phase >= (uint8)EREF_RING_ENTRY))
        {
            Ring_Rebuild_Fill(2U);
        }
    }
"""
new = """    /* [V5.38] 补线恢复成"只要锁定就写"（= 13:07 那版）。
       V5.34 曾经把它推迟到 ENTRY 起，用来消掉假锁定期间按"想象中的环岛中线"走的问题；
       但副作用更大: ENTRY 那 0.2 s 里基础律拿到的还是原始环口几何, 老定义 trend 到 ±110 px
       (≈±160 milli), 把入环偏置 ±100 顶掉 —— 2026-12-10 10:52 左环"识别了没进去"就是这个:
       ENTRY 偏置 -100, 实测 turn 只有 -15; INSIDE 偏置 0, turn ≈ +10/-15。
       用户判断: S 弯几乎没有误判, 假锁定的代价可以接受, 先把"进得去"拿回来。 */
    if(1 == s_rings)
    {
        Ring_State_Update();
        if(1 == s_rings)
        {
            Ring_Rebuild_Fill(1U);
        }
    }
    else if(2 == s_rings)
    {
        Ring_State_Update();
        if(2 == s_rings)
        {
            Ring_Rebuild_Fill(2U);
        }
    }
"""
assert t.count(old) == 1, t.count(old)
t = t.replace(old, new, 1)
# 先编码再开文件: 编码失败绝不能把源文件截断（2026-12-10 踩过一次）
data = t.replace("\n", "\r\n").encode("gbk")
assert len(data) > 1000
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)

print("补线已恢复成 CONFIRM 起（V5.38）")

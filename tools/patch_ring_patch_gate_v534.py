#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""patch_ring_patch_gate_v534.py -- 假锁定期间不再改写中线（比降速更关键的一条）。

证据：`element_ref.c` 的 `eref_element_handle()` 只要 `s_rings != 0` 就调
`Ring_Rebuild_Fill()` —— 也就是**CONFIRM / APPROACH 阶段就已经在按环岛逻辑重画中线**。
2026-12-08 22:24 那次 3 个假锁定（都死在 APPROACH）各持续 ~5 s，这 5 s 里基础循迹拿到的是
一条"环岛想象中的中线"，dev/趋势全被带偏 —— 这比降速更能解释"每个弯道都怪怪的"。

改法：补线（Ring_Rebuild_Fill）从 ENTRY 起才生效。状态机照旧跑、照样能自然 abort；
真环岛的 APPROACH 段用回基础循迹自己的线（那段路面本来就是正常的）。
"""
import os

PROJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
p = os.path.join(PROJ, "code", "element_ref.c")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

old = """    if(1 == s_rings)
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
new = """    /* [V5.34] 补线从 ENTRY 起才生效（原来 CONFIRM/APPROACH 也在重画中线）。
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
assert t.count(old) == 1, t.count(old)
t = t.replace(old, new, 1)
open(p, "wb").write(t.replace("\n", "\r\n").encode("gbk"))
print("ok")

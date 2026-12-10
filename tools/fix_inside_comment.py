#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fix_inside_comment.py -- 修掉 V5.56 补丁留下的孤立注释块（它属于原来的 EREF_STEER_INSIDE）。"""
import os

p = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                 "code", "element_ref.h")
t = open(p, "rb").read().decode("gbk").replace("\r\n", "\n")

orphan = """                                                     等于进环后一直按半个满舵走 -> 实车表现是"拐进去后又一个超级大拐"。
                                                     2026-12-08 数据: INSIDE 期间 bl/br 只有 0~9 行没量到(两侧边线都看得见)，
                                                     环内的弯普通循迹(中线 + 前瞻)本来就跟着走，不需要偏置；
                                                     偏置反而把车压向岛内、外边界被图像边缘饱和 -> 出环角点判据也更难命中。
                                                     2026-12-08 实车 R 行: INSIDE 全程 bias=150，持续 179~400 帧(3.6~8 s)。 */
"""

assert t.count(orphan) == 1, t.count(orphan)
t = t.replace(orphan, "", 1)

# 把这段历史说明并到 V5.56 的注释里（保留信息，不丢）
old = (" * 右环靠 dev 就有 +104, 不用加。 */\n"
       "#define EREF_STEER_INSIDE_L  (40)\n")
assert t.count(old) == 1, t.count(old)
new = (" * 右环靠 dev 就有 +104, 不用加。\n"
       " * 历史(别丢): 2026-12-08 曾把 INSIDE 设成 150(= 半个满舵), 实车是\"拐进去后又一个超级大拐\";\n"
       " * 之后 INSIDE 一直给 0。所以这次左环只给 40, 不要往 100 以上加。 */\n"
       "#define EREF_STEER_INSIDE_L  (40)\n")
t = t.replace(old, new, 1)

data = t.replace("\n", "\r\n").encode("gbk")
open(p, "wb").write(data)
assert os.path.getsize(p) == len(data)
print("comment fixed")

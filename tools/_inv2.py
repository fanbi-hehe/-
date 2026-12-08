# -*- coding: utf-8 -*-
"""_inv2.py -- 按"关心点"统计行数, 看冗余到底在哪"""
import io
import os
import re
import sys

sys.stdout.reconfigure(encoding="utf-8")

FILES = ["code/track.c", "code/track.h", "code/control.c", "code/control.h",
         "user/cpu0_main.c", "code/link_wifi.c", "code/track_view.c",
         "code/element.c", "code/element.h", "code/element_ref.c", "code/element_ref.h"]

CONCERNS = {
    "前瞻改动(自动/随速/联动)": r"auto_lookahead|speed_lookahead|speed_planner|ctrk?_la_|ctrl_la_|la_band|la_confirm|LA_ROW_S|LA_STEP|CURV_D2_S|CURV_HYST",
    "轮速前馈LUT(8)": r"ff_lut|FF_LUT",
    "曲率前馈": r"curv_ff|curv_abs",
    "随速调度": r"sched|SCHED",
    "随速增益": r"gain_speed_scale|GAIN_REF|GAIN_SCALE",
    "dev速率(新)": r"dev_rate|dev_trk",
    "路径状态机": r"path_state|PATH_HOLD|PATH_LOST|RECOVERY|WHITEOUT|HOLD_MAX",
    "宽度模型": r"w_fit|w_a|w_est|W_A_|wfol|WFOL|half_width",
    "元素层": r"element_|eref_|ELEMENT_",
    "十字": r"cross",
    "环岛(旧)": r"track_ring_",
    "日志CSV": r"ctrl_log|log_dump|LOG_SIZE",
    "WiFi": r"link_",
    "校准/故障": r"calibrate|fault|FAULT|stall|revers",
}

tot = {}
for f in FILES:
    if not os.path.exists(f):
        continue
    t = io.open(f, encoding="gbk", newline="").read()
    lines = t.split("\n")
    for name, pat in CONCERNS.items():
        rx = re.compile(pat, re.I)
        n = sum(1 for l in lines if rx.search(l))
        tot[name] = tot.get(name, 0) + n

print("=== 按关心点统计命中行数 (不是精确归属, 用来看量级) ===")
for name, n in sorted(tot.items(), key=lambda kv: -kv[1]):
    print("  %-26s %5d" % (name, n))

# 关键: element_ref.c 依赖 track.c 的哪些全局
print()
print("=== element_ref.c 引用的 track.* 全局/函数 ===")
t = io.open("code/element_ref.c", encoding="gbk", newline="").read()
refs = sorted(set(re.findall(r"\btrack_[a-z_0-9]+", t)))
print("  " + ", ".join(refs))
print("  共 %d 个" % len(refs))

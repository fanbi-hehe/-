import io
import os
import sys

sys.stdout.reconfigure(encoding="utf-8")
GONE = ["ctrl_auto_lookahead", "ctrl_la_band", "ctrl_la_speed_en", "ctrl_la_confirm",
        "ctrl_last_la_change_ms", "ctrl_ff_lut_enabled", "ctrl_speed_planner_enabled",
        "ctrl_link_cap_base_f", "ctrl_la_row_from_mm", "ctrl_la_speed_row",
        "ctrl_link_cap_target", "ctrl_link_cap_update", "ctrl_link_speed_cap_base",
        "control_toggle_auto_lookahead", "control_get_auto_lookahead",
        "control_toggle_speed_lookahead", "control_get_speed_lookahead",
        "control_toggle_ff_lut", "control_get_ff_lut",
        "control_toggle_speed_planner", "control_get_speed_planner",
        "CTRL_AUTO_LOOKAHEAD_DEFAULT", "CTRL_LA_ROW_S", "CTRL_CURV_D2_S",
        "CTRL_CURV_HYST", "CTRL_LA_STEP_", "CTRL_SPEED_PLANNER_DEFAULT",
        "CTRL_FF_LUT_DEFAULT", "CTRL_LA_SPEED_EN_DEFAULT", "CTRL_LINK_DEV_ALLOW_PX",
        "CTRL_LINK_T_S", "CTRL_LINK_CAP_STEP", "CTRL_CAM_F_PX", "CTRL_CURV_D2_TO_R",
        "CTRL_LA_SPEED_MM_PER_BASE"]
hits = 0
for root, _, files in os.walk("."):
    if any(s in root for s in (".git", "Debug", "__pycache__")):
        continue
    for f in files:
        if not f.endswith((".c", ".h")):
            continue
        p = os.path.join(root, f)
        try:
            t = io.open(p, encoding="gbk", newline="").read()
        except UnicodeDecodeError:
            continue
        for i, l in enumerate(t.split("\n")):
            for g in GONE:
                if g in l:
                    print("%s:%d  %s" % (p, i + 1, l.strip()[:100]))
                    hits += 1
print("residual refs:", hits)

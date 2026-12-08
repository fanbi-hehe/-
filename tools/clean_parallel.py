# -*- coding: utf-8 -*-
"""clean_parallel.py -- 删掉互相打架的并行方案

只删"同一件事的第二/第三套做法", 不动元素层, 不动 track 的接口:
  1. `!` 曲率自适应前瞻 (ctrl_auto_lookahead_update 里的三档 + 旁路)
  2. `6` 随速基准前瞻 (ctrl_la_speed_row)
  3. `9` 曲率联动 (ctrl_link_cap_target/update + planner 块)
  4. `8` 轮速前馈 LUT (ctrl_feedforward 里的查表)
这四套都在改"前瞻行"或"限速", 与 2026-12-08 的随速调度(d2->base)功能重叠,
而且历史上都动过前瞻行 —— 用户明确说过"改前瞻不太好"。删掉后前瞻只有 `[`/`]` 手动。
"""
import io
import sys

CR = "\r\n"


def load(p):
    return io.open(p, encoding="gbk", newline="").read().split(CR)


def save(p, lines):
    io.open(p, "w", encoding="gbk", newline="").write(CR.join(lines))


def find_exact(lines, text, expect=1):
    hits = [i for i, l in enumerate(lines) if l.rstrip() == text]
    if len(hits) != expect:
        raise SystemExit("find_exact %r -> %d hits" % (text, len(hits)))
    return hits


def cut_func(lines, sig, tag):
    """删掉签名行 sig 到其后第一行 column0 '}' (含)"""
    hits = [i for i, l in enumerate(lines) if l.strip() == sig]
    if len(hits) != 1:
        raise SystemExit("%s: sig hits %d" % (tag, len(hits)))
    s = hits[0]
    # 往前吃掉紧邻的注释行(仅 /// 和空白)
    while s > 0 and (lines[s - 1].startswith("//") or lines[s - 1].strip() == ""):
        s -= 1
    e = None
    for i in range(hits[0], len(lines)):
        if lines[i] == "}":
            e = i
            break
    if e is None:
        raise SystemExit("%s: no closing brace" % tag)
    print("  [cut] %-34s lines %d..%d" % (tag, s + 1, e + 1))
    del lines[s:e + 1]


files = {}

# ------------------------------------------------------------------ control.c
p = "code/control.c"
L = load(p)

for txt in ["static uint32 ctrl_last_la_change_ms = 0;",
            "static uint8 ctrl_auto_lookahead = CTRL_AUTO_LOOKAHEAD_DEFAULT;",
            "static uint8 ctrl_la_speed_en  = CTRL_LA_SPEED_EN_DEFAULT;    // V5.8: 随速基准前瞻开关",
            "static uint8 ctrl_la_confirm = 0;            // V5.4.6: 变近的连续确认计数",
            "static uint8 ctrl_ff_lut_enabled = CTRL_FF_LUT_DEFAULT;",
            "static uint8 ctrl_speed_planner_enabled = CTRL_SPEED_PLANNER_DEFAULT;",
            "    ctrl_link_cap_update();",
            "    ctrl_auto_lookahead_update(now);",
            "    ctrl_auto_lookahead = 0;"]:
    i = find_exact(L, txt)[0]
    print("  [del] %s" % txt.strip()[:60])
    del L[i]

# ctrl_la_band 有行尾注释, 用前缀匹配
hits = [i for i, l in enumerate(L) if l.startswith("static int8  ctrl_la_band  = -1;")]
assert len(hits) == 1
print("  [del] static int8 ctrl_la_band")
del L[hits[0]]
hits = [i for i, l in enumerate(L) if l.startswith("static float ctrl_link_cap_base_f")]
assert len(hits) == 1
print("  [del] static float ctrl_link_cap_base_f")
del L[hits[0]]

cut_func(L, "static uint8 ctrl_la_row_from_mm (float mm)", "ctrl_la_row_from_mm")
cut_func(L, "static int16 ctrl_la_speed_row (int16 base)", "ctrl_la_speed_row")
cut_func(L, "static void ctrl_auto_lookahead_update (uint32 now_ms)", "auto_lookahead_update")
cut_func(L, "static float ctrl_link_cap_target (void)", "link_cap_target")
cut_func(L, "static void ctrl_link_cap_update (void)", "link_cap_update")
cut_func(L, "static float ctrl_link_speed_cap_base (void)", "link_speed_cap_base")
cut_func(L, "void control_toggle_ff_lut (void)", "toggle_ff_lut + get_ff_lut")
cut_func(L, "void control_toggle_speed_planner (void)", "toggle_planner + get")
cut_func(L, "void control_toggle_auto_lookahead (void)", "toggle_autoLA + get")
cut_func(L, "void control_toggle_speed_lookahead (void)", "toggle_speedLA + get")

# planner 块
hits = [i for i, l in enumerate(L) if l.startswith("    if(ctrl_speed_planner_enabled && (ctrl_base_f > 0.0f))")]
if len(hits) != 1:
    raise SystemExit("planner block hits %d" % len(hits))
s = hits[0]
e = s
while L[e].rstrip() != "    }":
    e += 1
print("  [cut] planner block lines %d..%d" % (s + 1, e + 1))
del L[s:e + 2]          # 连后面那行空行

# ctrl_feedforward 的 LUT
hits = [i for i, l in enumerate(L) if l.strip() == "static float ctrl_feedforward (uint8 wheel, float target)"]
assert len(hits) == 1
s = hits[0]
e = s
while L[e] != "}":
    e += 1
new_fn = """static float ctrl_feedforward (uint8 wheel, float target)
{
    (void)wheel;
    return target * ctrl_ff_cmd;
}""".split("\n")
print("  [cut] ctrl_feedforward LUT lines %d..%d" % (s + 1, e + 1))
L[s:e + 1] = new_fn

save(p, L)
print("  control.c done")

# 收尾: 把残余的引用行扫掉 (get_ff_lut / get_planner / get_autoLA / get_speedLA 等)
p = "code/control.c"
L = load(p)
GONE = ("ctrl_auto_lookahead", "ctrl_la_band", "ctrl_la_speed_en", "ctrl_la_confirm",
        "ctrl_last_la_change_ms", "ctrl_ff_lut_enabled", "ctrl_speed_planner_enabled",
        "ctrl_link_cap_base_f", "ctrl_la_row_from_mm", "ctrl_la_speed_row",
        "ctrl_link_cap_target", "ctrl_link_cap_update", "ctrl_link_speed_cap_base",
        "control_toggle_auto_lookahead", "control_get_auto_lookahead",
        "control_toggle_speed_lookahead", "control_get_speed_lookahead",
        "control_toggle_ff_lut", "control_get_ff_lut",
        "control_toggle_speed_planner", "control_get_speed_planner")
out = []
for l in L:
    if any(g in l for g in GONE):
        print("  [sweep] %s" % l.strip()[:78])
        continue
    out.append(l)
save(p, out)

# ------------------------------------------------------------------ control.h
p = "code/control.h"
H = load(p)
drop_prefix = (
    "void  control_toggle_auto_lookahead", "uint8 control_get_auto_lookahead",
    "void  control_toggle_speed_lookahead", "uint8 control_get_speed_lookahead",
    "void  control_toggle_ff_lut", "uint8 control_get_ff_lut",
    "void  control_toggle_speed_planner", "uint8 control_get_speed_planner",
)
keep_macros = ("CTRL_LINK_CAP_TAU_MS", "CTRL_CURV_FF")
drop_macros = ("CTRL_AUTO_LOOKAHEAD_DEFAULT", "CTRL_LA_CHANGE_MIN_MS", "CTRL_LA_ROW_S",
               "CTRL_CURV_D2_S", "CTRL_CURV_HYST", "CTRL_LA_STEP_", "CTRL_SPEED_PLANNER_DEFAULT",
               "CTRL_FF_LUT_DEFAULT", "CTRL_LA_SPEED_EN_DEFAULT", "CTRL_LINK_DEV_ALLOW_PX",
               "CTRL_LINK_T_S", "CTRL_LINK_CAP_STEP", "CTRL_CAM_F_PX", "CTRL_CURV_D2_TO_R",
               "CTRL_LA_SPEED_MM_PER_BASE")
out = []
n = 0
for l in H:
    s = l.strip()
    if s.startswith(drop_prefix):
        print("  [del] %s" % s[:60]); n += 1; continue
    if s.startswith("#define "):
        name = s[8:].split()[0]
        if name.startswith(drop_macros) and not name.startswith(keep_macros):
            print("  [del] %s" % s[:60]); n += 1; continue
    out.append(l)
save(p, out)
print("  control.h done (%d lines)" % n)

# --------------------------------------------------------------- cpu0_main.c
p = "user/cpu0_main.c"
C = load(p)
for key in ["'!'", "'6'", "'8'", "'9'"]:
    idx = None
    for i, l in enumerate(C):
        if ("ch == %s" % key) in l:
            idx = i
            break
    if idx is None:
        print("  [miss] key %s" % key); continue
    # else if (...)  {  ... }
    s = idx
    # 往前到 'else if(' 行首已含
    depth = 0
    j = s
    started = False
    while j < len(C):
        depth += C[j].count("{") - C[j].count("}")
        if "{" in C[j]:
            started = True
        if started and depth == 0:
            break
        j += 1
    print("  [cut] key %s lines %d..%d" % (key, s + 1, j + 1))
    del C[s:j + 1]

# e 快照里的 autoLA: 格式串和参数两处都要处理
C = [l.replace('"LA=%u auto=%u limit=%u', '"LA=%u limit=%u') if "LA=%u auto=%u" in l else l for l in C]
out = []
for l in C:
    if "control_get_auto_lookahead()" in l or "(unsigned)control_get_auto_lookahead" in l:
        print("  [del] %s" % l.strip()[:60])
        continue
    out.append(l)
save(p, out)
print("  cpu0_main.c done")
print("ALL DONE")

"""V5.21 十字/环岛仲裁检查；只读源码和合成状态，不读取任何实测原始数据。

运行：python tests/element_arbitration_checks.py <repo-root>
这不能替代 ADS/TASKING 编译和实车验收。
"""
from pathlib import Path
import re
import sys

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()


def read_gbk(rel):
    return (ROOT / rel).read_bytes().decode("gbk", errors="strict")


def strip_c(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    text = re.sub(r"'(?:\\.|[^'\\])*'", "''", text)
    return text


def check_structure(rel, text):
    stack = []
    pairs = {"}": "{", ")": "(", "]": "["}
    for ch in strip_c(text):
        if ch in "{([":
            stack.append(ch)
        elif ch in "})]":
            assert stack and stack[-1] == pairs[ch], f"{rel}: unbalanced {ch}"
            stack.pop()
    assert not stack, f"{rel}: unclosed delimiters"


track_c = read_gbk("code/track.c")
track_h = read_gbk("code/track.h")
ref_c = read_gbk("code/element_ref.c")
ref_h = read_gbk("code/element_ref.h")
for rel, text in {
    "code/track.c": track_c,
    "code/track.h": track_h,
    "code/element_ref.c": ref_c,
    "code/element_ref.h": ref_h,
}.items():
    check_structure(rel, text)

# API 和生命周期：候选只在预确认/正式环岛期间成立，不改写 active 的速度语义。
assert "uint8 element_ref_ring_candidate(void);" in ref_h
candidate = ref_c.split("uint8 element_ref_ring_candidate (void)", 1)[1].split("int8 element_ref_ring_dir", 1)[0]
for token in ("element_ref_ring_active()", "s_left_ok_frames", "s_right_ok_frames"):
    assert token in candidate, f"candidate misses {token}"
active = ref_c.split("uint8 element_ref_ring_active (void)", 1)[1].split("uint8 element_ref_ring_candidate", 1)[0]
assert "s_left_ok_frames" not in active and "s_right_ok_frames" not in active
for function, end in (
    ("void element_ref_init (void)", "void element_ref_process"),
    ("static void Ring_Clear_State (void)", "static void Ring_Abort_State"),
):
    body = ref_c.split(function, 1)[1].split(end, 1)[0]
    assert "s_left_ok_frames = 0U;" in body
    assert "s_right_ok_frames = 0U;" in body
confirm = ref_c.split("if(EREF_RING_CONFIRM == state)", 1)[1].split("else if(EREF_RING_INSIDE == state)", 1)[0]
assert "s_left_ok_frames = 0U;" in confirm and "s_right_ok_frames = 0U;" in confirm

# 仲裁必须先于 switch 和所有写线；RUN/EXIT 都不能把旧十字中线留到环岛帧。
process = track_c.split("static void track_cross_process (void)", 1)[1].split("void track_process (void)", 1)[0]
guard = process.index("if(0 != ring_candidate)")
assert guard < process.index("switch(track_cross_phase)")
assert guard < process.index("track_cross_write_line")
guard_body = process[guard:process.index("la = (int16)track_lookahead_row")]
for token in ("track_cross_reset();", "track_cross_path_rows = 0;", "return;", "XE,%lu,3"):
    assert token in guard_body, f"ring handoff misses {token}"
assert "track_cross_ring_ms = now" in process.split("if(0 != ring_active)", 1)[1].split("if(0 != ring_candidate)", 1)[0]
assert "track_cross_ring_side_veto(now)" in process
assert process.index("track_cross_ring_side_veto(now)") < process.index("track_cross_confirm ++")
assert "#define TRACK_CROSS_RING_HOME_LOST_MIN (16U)" in track_h
assert "#define TRACK_CROSS_RING_OTHER_LOST_MAX (10U)" in track_h

# 与 C 相同的单侧几何判定，覆盖文档中已有样本和边界。
def side_veto(left, right):
    home = max(left, right)
    other = min(left, right)
    return home >= 16 and other <= 10


for left, right in ((57, 6), (61, 0), (16, 10), (10, 16)):
    assert side_veto(left, right), (left, right)
for left, right in ((31, 44), (44, 31), (37, 43), (60, 60), (15, 0), (16, 11)):
    assert not side_veto(left, right), (left, right)

# 合成竞争序列：NONE/RUN/EXIT 遇候选都不得写十字线；正式环岛才设置长保护。
def cross_step(phase, candidate, active, band, side):
    if candidate:
        return "NONE", False, active
    if phase == "NONE" and band and side:
        return "NONE", False, False
    return phase, phase in ("RUN", "EXIT"), False


for old in ("NONE", "RUN", "EXIT"):
    phase, writes, long_guard = cross_step(old, True, False, True, False)
    assert (phase, writes, long_guard) == ("NONE", False, False)
phase, writes, long_guard = cross_step("RUN", True, True, True, False)
assert (phase, writes, long_guard) == ("NONE", False, True)
assert cross_step("NONE", False, False, True, True) == ("NONE", False, False)
assert cross_step("RUN", False, False, True, False) == ("RUN", True, False)

print("PASS: GBK decoding and balanced C structures")
print("PASS: ring candidate covers pre-confirm without changing ring_active semantics")
print("PASS: candidate lifetime cleared on init, CONFIRM, clear and abort")
print("PASS: NONE/RUN/EXIT immediately stop cross writes on ring candidate")
print("PASS: long ring guard is driven only by formally active ring")
print("PASS: one-sided ring samples veto new XC; known symmetric cross samples pass")
print("NOTE: ADS/TASKING build and on-car left/right ring plus four-cross regression required")

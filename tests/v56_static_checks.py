#!/usr/bin/env python3
"""Static architecture checks that complement (not replace) executable regression tests."""
from __future__ import annotations

import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def read(relative: str) -> str:
    raw = (ROOT / relative).read_bytes()
    try:
        return raw.decode("gb18030")
    except UnicodeDecodeError:
        return raw.decode("utf-8")


def require(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def balanced(text: str) -> bool:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\r\n]*", "", text)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    text = re.sub(r"'(?:\\.|[^'\\])*'", "''", text)
    stack = []
    pairs = {'}': '{', ')': '(', ']': '['}
    for char in text:
        if char in "{([":
            stack.append(char)
        elif char in "})]":
            if not stack or stack[-1] != pairs[char]:
                return False
            stack.pop()
    return not stack


def check_sources() -> None:
    files = list((ROOT / "code").glob("*.[ch]")) + list((ROOT / "user").glob("*.[ch]"))
    for path in files:
        require(balanced(read(str(path.relative_to(ROOT)))), f"unbalanced source: {path}")
    print("PASS: source decoding and balanced C delimiters")


def check_frame_pipeline() -> None:
    main = read("user/cpu0_main.c")
    track = read("code/track.c")
    tokens = ["memcpy(vision_image, mt9v03x_image", "control_notify_frame();",
              "track_process_frame(&vision_image[0][0]", "element_update(vision_frame",
              "control_vision_update();"]
    positions = [main.index(token) for token in tokens]
    require(positions == sorted(positions), "stable frame pipeline order changed")
    require(main.index("interrupt_global_disable();") < positions[0], "copy is outside critical section")
    require("track_process();" not in main, "main still processes the live DMA buffer")
    require('excluding="tests|' in read(".cproject"),
            "host/golden sources must be excluded from the embedded build")
    require("static void track_extract_rows" in track, "shared row extractor missing")
    require("track_row_runs" not in track, "legacy repeated row scanner remains")
    require(track.index("track_extract_rows(image") < track.index("track_edges();") <
            track.index("track_complete();") < track.index("track_deviation(now_ms)"),
            "vision processing order changed")
    print("PASS: stable frame snapshot and single shared row extraction")


def check_cache_contract() -> None:
    header = read("code/track.h")
    track = read("code/track.c")
    for field in ("stored_run_count", "total_run_count", "white_sum", "largest_width",
                  "left_touch", "right_touch", "overflow", "frame_id"):
        require(field in header, f"missing cache field: {field}")
    require("#define TRACK_MAX_RUNS          (8)" in header, "compatibility capacity changed")
    require("feature->stored_run_count++;" in track.replace(" ", ""), "stored count not updated")
    require("feature->overflow = 1;" in track, "overflow is not observable")
    require("row->stored_run_count" in track, "ordinary tracking does not consume cached runs")
    print("PASS: row-cache completeness and compatibility contract")


def check_control_snapshot() -> None:
    control = read("code/control.c")
    require("static void ctrl_publish_vision" in control, "vision publication helper missing")
    require("interrupt_global_disable();" in control and "interrupt_global_enable(0);" in control,
            "snapshot commit is not protected")
    require("base_target = ctrl_vision.base;" in control, "PIT base does not use snapshot")
    require("diff = ctrl_base_out_f * ctrl_vision.turn_ratio;" in control,
            "PIT steering does not use snapshot")
    require("ctrl_log[i].dev = ctrl_vision.dev;" in control and
            "ctrl_log[i].path_state = ctrl_vision.path_state;" in control,
            "CSV does not use the committed frame")
    require(control.count("ctrl_publish_vision();") >= 2, "not every vision exit publishes")
    print("PASS: atomic control and CSV snapshots")


def check_shadow_only() -> None:
    element = read("code/element.c")
    header = read("code/element.h")
    for forbidden in ("motor_set_duty", "motor_brake", "element_guidance", "path_valid",
                      "base_limit", "stop_request"):
        require(forbidden not in element and forbidden not in header,
                f"active element interface returned: {forbidden}")
    require("track_frame_features" in element and "track_reference_mid" in element,
            "elements do not consume the shared frame/reference")
    require("TRACK_WHITEOUT_ROW_PCT" in element, "cross whiteout guard missing")
    require("row->overflow" in element, "element overflow rejection missing")
    print("PASS: cross/roundabout are observation-only and reject incomplete evidence")


def check_display_unchanged() -> None:
    expected = {
        "code/track_view.c": "93ed971a69aa8050fdc17dea49463e7d2e1f35216e4f1f34953c9faddeef2aeb",
        "code/track_view.h": "257553df08a795c85183f5ef2e7ad2617218ff4f7c49b1723f1c9b7715884b0d",
        "user/cpu1_main.c": "9934f47a566a1e9a87b503ece07034aed52a47cb34e79ea33d8bb00071f7c93f",
        "user/isr.c": "cd2ef44db2d31830a51c25182d38651a3099a7a50ccb0934bc35834316c705ef",
        "user/isr.h": "064f0a3da772842dd36b79bfc99bc90d12f5b182bc3f47e0061e448c4e6500e5",
        "user/isr_config.h": "6ceb7c8bde92eefa698d21b02689d24d5a70956cf520c94931147157218d8d9d",
    }
    for name, digest in expected.items():
        # Git may convert LF to CRLF on Windows; compare the actual source text instead.
        content = (ROOT / name).read_bytes().replace(b"\r\n", b"\n").replace(b"\r", b"\n")
        actual = hashlib.sha256(content).hexdigest()
        require(actual == digest, f"display/interrupt baseline changed: {name}")
    print("PASS: display, CPU1 and ISR source text is identical to V5.5")


def check_golden() -> None:
    vision = json.loads((ROOT / "tests/golden/vision_outputs.json").read_text(encoding="utf-8"))
    control = json.loads((ROOT / "tests/golden/control_output.json").read_text(encoding="utf-8"))
    require(len(vision["outputs"]) == 17, "vision golden scenario count changed")
    require("start=1" in control["output"] and "t_ms,dev,trend" in control["output"],
            "control golden does not include execution and CSV")
    print("PASS: frozen V5.5 vision/control golden data present")


def main() -> None:
    check_sources()
    check_frame_pipeline()
    check_cache_contract()
    check_control_snapshot()
    check_shadow_only()
    check_display_unchanged()
    check_golden()
    print("NOTE: executable regression, ADS/TASKING build and on-car Gates remain separate")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print("FAIL:", exc)
        sys.exit(1)

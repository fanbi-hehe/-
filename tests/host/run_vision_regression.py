#!/usr/bin/env python3
"""Build and compare the frozen V5.5 and current production vision C code."""
from __future__ import annotations

import argparse
import difflib
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HOST = ROOT / "tests" / "host"
BUILD = HOST / "build"
GOLDEN = ROOT / "tests" / "golden" / "vision_outputs.json"
SCENARIOS = [
    "all_black", "all_white", "uniform_gray", "straight", "left_curve",
    "right_curve", "single_left", "single_right", "broken_road", "cross",
    "island", "many_runs", "alternating", "threshold_boundary",
    "state_sequence", "cross_sequence", "island_sequence",
]


def run(command: list[str]) -> subprocess.CompletedProcess[str]:
    result = subprocess.run(command, text=True, encoding="utf-8", errors="replace",
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        print("COMMAND FAILED:", " ".join(map(str, command)), file=sys.stderr)
        print(result.stdout, file=sys.stderr)
        print(result.stderr, file=sys.stderr)
        raise SystemExit(result.returncode)
    return result


def compile_target(name: str, baseline: bool, gcc: str) -> Path:
    output = BUILD / f"{name}.exe"
    source_root = ROOT / "tests" / "baseline" / "v55" if baseline else ROOT
    adapter = HOST / ("baseline_adapter.c" if baseline else "current_adapter.c")
    sources = [source_root / "code" / "track.c", adapter, HOST / "track_replay.c"]
    if not baseline:
        sources.append(ROOT / "code" / "element.c")
    defines = ["TRACK_HOST_TEST"] + ([] if baseline else ["VISION_TEST_NEW"])
    command = [gcc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
               "-finput-charset=GB18030", "-I", str(HOST / "stubs"),
               "-I", str(HOST), "-I", str(source_root)]
    command += [f"-D{definition}" for definition in defines]
    command += [str(source) for source in sources] + ["-o", str(output)]
    run(command)
    return output


def common_output(text: str) -> str:
    lines = []
    in_new_features = False
    for line in text.splitlines():
        if line == "NEW_FEATURES":
            in_new_features = True
            continue
        if line.startswith("FRAME "):
            in_new_features = False
        if not in_new_features:
            lines.append(line)
    return "\n".join(lines).rstrip() + "\n"


def compare(scenario: str, expected: str, actual: str) -> None:
    expected_common = common_output(expected)
    actual_common = common_output(actual)
    if expected_common != actual_common:
        diff = "\n".join(difflib.unified_diff(
            expected_common.splitlines(), actual_common.splitlines(),
            fromfile=f"v5.5/{scenario}", tofile=f"current/{scenario}", lineterm=""))
        raise AssertionError(f"ordinary vision regression in {scenario}:\n{diff}")


def field(text: str, key: str, occurrence: int = -1) -> int:
    values = re.findall(rf"\b{re.escape(key)}=(-?\d+)", text)
    if not values:
        raise AssertionError(f"missing field {key}")
    return int(values[occurrence])


def validate_current(scenario: str, text: str) -> None:
    if scenario == "alternating":
        assert field(text, "max_runs") == 94
        assert field(text, "overflow_rows") == 120
    if scenario == "many_runs":
        assert field(text, "max_runs") == 10
        assert field(text, "overflow_rows") == 120
    if scenario == "straight":
        assert field(text, "max_runs") == 1
        assert field(text, "overflow_rows") == 0
    if scenario == "all_white":
        assert field(text, "cross_present") == 0, "all-white must not trigger cross"
    if scenario == "state_sequence":
        assert field(text, "cross_present", occurrence=0) == 0
        assert all(int(value) == 0 for value in re.findall(r"\bcross_present=(-?\d+)", text))
        assert field(text, "reject_white", occurrence=3) > 0, \
            "whiteout after a valid cross reference must be explicitly rejected"
        reasons = [int(value) for value in re.findall(r"\bwfol_reject=(-?\d+)", text)]
        assert reasons == [0, 0, 0, 4, 4, 0, 0], reasons
    if scenario == "cross_sequence":
        assert field(text, "cross_present") == 1
        assert field(text, "cross_state") == 2
        assert field(text, "reject_white") > 0
    if scenario == "island_sequence":
        assert field(text, "island_present") == 1
        assert field(text, "island_state") == 2
        assert field(text, "direction") == 1


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gcc", default="gcc")
    parser.add_argument("--baseline-only", action="store_true")
    parser.add_argument("--update-golden", action="store_true")
    args = parser.parse_args()
    BUILD.mkdir(parents=True, exist_ok=True)

    baseline_exe = compile_target("track_v55", True, args.gcc)
    baseline_outputs = {scenario: run([str(baseline_exe), scenario]).stdout
                        for scenario in SCENARIOS}
    source_hash = hashlib.sha256((ROOT / "tests" / "baseline" / "v55" / "code" / "track.c").read_bytes()).hexdigest()

    if args.update_golden:
        GOLDEN.parent.mkdir(parents=True, exist_ok=True)
        GOLDEN.write_text(json.dumps({"source_sha256": source_hash, "outputs": baseline_outputs},
                                     ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"golden updated: {GOLDEN}")
    elif GOLDEN.exists():
        golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
        assert golden["source_sha256"] == source_hash, "frozen V5.5 source hash changed"
        for scenario in SCENARIOS:
            assert baseline_outputs[scenario] == golden["outputs"][scenario], \
                f"frozen V5.5 output changed in {scenario}"

    for scenario in SCENARIOS:
        print(f"PASS baseline: {scenario}")
    if args.baseline_only:
        return

    current_exe = compile_target("track_current", False, args.gcc)
    for scenario in SCENARIOS:
        actual = run([str(current_exe), scenario]).stdout
        compare(scenario, baseline_outputs[scenario], actual)
        validate_current(scenario, actual)
        print(f"PASS current: {scenario}")
    print("PASS: ordinary V5.5 outputs are identical and V5.6 feature invariants hold")


if __name__ == "__main__":
    try:
        main()
    except AssertionError as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)

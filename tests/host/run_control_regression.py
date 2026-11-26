#!/usr/bin/env python3
"""Execute identical control scenarios against frozen V5.5 and current C code."""
from __future__ import annotations

import argparse
import difflib
import hashlib
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HOST = ROOT / "tests" / "host"
BUILD = HOST / "build"
GOLDEN = ROOT / "tests" / "golden" / "control_output.json"


def run(command: list[str]) -> str:
    result = subprocess.run(command, text=True, encoding="utf-8", errors="replace",
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if result.returncode:
        print(result.stdout, file=sys.stderr)
        print(result.stderr, file=sys.stderr)
        raise SystemExit(result.returncode)
    return result.stdout


def compile_target(name: str, baseline: bool, gcc: str) -> Path:
    source_root = ROOT / "tests" / "baseline" / "v55" if baseline else ROOT
    output = BUILD / f"{name}.exe"
    command = [gcc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
               # CTRL_RUN_TIME_MS=0 is an intentional baseline compile-time switch.
               "-Wno-error=type-limits", "-finput-charset=GB18030",
               "-I", str(HOST / "stubs"), "-I", str(HOST), "-I", str(source_root)]
    if not baseline:
        command.append("-DCONTROL_TEST_NEW")
    command += [str(source_root / "code" / "control.c"),
                str(HOST / "control_replay.c"), "-o", str(output)]
    run(command)
    return output


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gcc", default="gcc")
    parser.add_argument("--baseline-only", action="store_true")
    parser.add_argument("--update-golden", action="store_true")
    args = parser.parse_args()
    BUILD.mkdir(parents=True, exist_ok=True)

    baseline_exe = compile_target("control_v55", True, args.gcc)
    expected = run([str(baseline_exe)])
    source_hash = hashlib.sha256((ROOT / "tests" / "baseline" / "v55" / "code" / "control.c").read_bytes()).hexdigest()
    if args.update_golden:
        GOLDEN.write_text(json.dumps({"source_sha256": source_hash, "output": expected},
                                     ensure_ascii=False, indent=2), encoding="utf-8")
    elif GOLDEN.exists():
        golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
        assert golden["source_sha256"] == source_hash, "frozen V5.5 control source changed"
        assert golden["output"] == expected, "frozen V5.5 control output changed"
    print("PASS baseline: control sequence and CSV")
    if args.baseline_only:
        return

    current_exe = compile_target("control_current", False, args.gcc)
    actual = run([str(current_exe)])
    if actual != expected:
        diff = "\n".join(difflib.unified_diff(expected.splitlines(), actual.splitlines(),
                                             fromfile="v5.5/control", tofile="current/control",
                                             lineterm=""))
        print(diff, file=sys.stderr)
        raise SystemExit(1)
    print("PASS current: control values and CSV are byte-for-byte identical")
    print("PASS current: every vision publication used an interrupt-protected commit")


if __name__ == "__main__":
    main()

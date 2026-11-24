"""Windows PowerShell: python tests/v53_static_checks.py <repo-root>

Static and numerical checks for V5.3 only. These tests do not replace
ADS/TASKING compilation, lifted-wheel checks or on-car validation.
"""
from pathlib import Path
import math
import re
import sys

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else '.').resolve()
FILES = [
    'code/track.c', 'code/track.h', 'code/control.c', 'code/control.h',
    'code/track_view.c', 'user/cpu0_main.c', 'user/isr.c',
]


def read(rel):
    return (ROOT / rel).read_bytes().decode('gbk', errors='strict')


def strip_c(text):
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
    text = re.sub(r'//[^\n]*', '', text)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    text = re.sub(r"'(?:\\.|[^'\\])*'", "''", text)
    return text


def check_structure(rel, text):
    clean = strip_c(text)
    pairs = {'}': '{', ')': '(', ']': '['}
    stack = []
    for ch in clean:
        if ch in '{([':
            stack.append(ch)
        elif ch in '})]':
            assert stack and stack[-1] == pairs[ch], f'{rel}: unbalanced {ch}'
            stack.pop()
    assert not stack, f'{rel}: unclosed delimiters {stack[-10:]}'


def close(a, b, tol=1e-6):
    return abs(a - b) <= tol


sources = {rel: read(rel) for rel in FILES}
for rel, text in sources.items():
    check_structure(rel, text)

track_c = sources['code/track.c']
track_h = sources['code/track.h']
control_c = sources['code/control.c']
control_h = sources['code/control.h']
main_c = sources['user/cpu0_main.c']

# Source-level scope and safety checks.
assert 'TRACK_PATH_WHITEOUT_FOLLOW' in track_h and 'TRACK_PATH_WHITEOUT_FOLLOW' in track_c
assert 'case TRACK_PATH_WHITEOUT_FOLLOW:' in control_c
assert 'CTRL_TREND_FF_DEFAULT   (0.0006f)' in control_h
assert 'ctrl_trend_ff * (float)track_trend' in control_c
assert 'CTRL_WHITEOUT_FOLLOW_SCALE (0.70f)' in control_h
assert 'ctrl_base_f *= CTRL_WHITEOUT_FOLLOW_SCALE' in control_c
assert '#define TRACK_CONTROL_BAND_HALF (2)' in track_h, 'V5.2 nearest-row sampling was changed'
assert 'track_single_edge_row' in track_c and 'TRACK_MID_SINGLE_ESTIMATED' in track_c
assert 'left_measured == right_measured' in track_c, 'both/none measured rows must be rejected'
assert '(TRACK_PATH_LOST != track_path_state)' in track_c, 'LOST must not auto-enter WFOL'
assert '(track_whiteout_rows > 0) && (0 == track_overexposed)' in track_c
assert 'rows < TRACK_WHITEOUT_FOLLOW_MIN_ROWS' in track_c
assert "control_adjust_trend_ff(1)" in main_c and "control_adjust_trend_ff(-1)" in main_c
for symbol in ('CTRL_FAULT_VISION_TIMEOUT', 'CTRL_FAULT_STALL_LEFT',
               'CTRL_FAULT_STALL_RIGHT', 'CTRL_FAULT_ENCODER_REVERSE'):
    assert symbol in control_c, f'hardware protection missing: {symbol}'

# Fallback results must not become real observations.
follow_branch = track_c.split('else if(edge_follow_valid)', 1)[1].split('else\n', 1)[0]
assert 'track_last_evidence_ms = now;' in follow_branch
for forbidden in ('track_last_valid_ms = now;', 'track_last_good_dev = dev;',
                  'track_last_good_norm = norm;', 'track_last_good_trend = trend;',
                  'track_last_good_half_width = hw;'):
    assert forbidden not in follow_branch, f'estimate leaked into real history: {forbidden}'

# C integer division truncates toward zero; use it for the row-distance extrapolation model.
def c_div(a, b):
    assert b != 0
    return int(a / b)


def whiteout_geometry(edge_mid, edge_y, last_trend, last_dev, la=60, near=85):
    trend = max(-60, min(60, last_trend))
    offset = c_div(trend * (la - edge_y), la - near)
    far_mid = max(0, min(187, edge_mid + offset))
    dev = far_mid - 94
    return far_mid, dev, abs(dev - last_dev) <= 60


# At the usual near row, far = current edge-derived mid + last real trend.
far, dev, accepted = whiteout_geometry(100, 85, -12, 0)
assert (far, dev, accepted) == (88, -6, True)
# A lower (larger-y) cluster uses proportionally more of the historical trend.
far, dev, accepted = whiteout_geometry(100, 100, -12, 0)
assert (far, dev, accepted) == (81, -13, True)
# Contradictory evidence is rejected instead of making a large steering jump.
_, _, accepted = whiteout_geometry(180, 85, 0, 0)
assert not accepted

# State timing model: fresh edge evidence extends WFOL, not last-real-observation time.
state = 'LOST'
has_valid_path = False
last_valid = None
last_evidence = None
recovery_since = None
sequence = [
    # now, ordinary observation, current whiteout+single-edge evidence
    (0, True, False),
    (60, True, False),
    (80, False, True),
    (500, False, True),
    (540, False, False),
    (620, False, False),
    (621, False, False),
    (700, False, True),
    (760, True, False),
]
expected = ['RECOVERY', 'NORMAL', 'WFOL', 'WFOL', 'HOLD', 'HOLD', 'LOST', 'LOST', 'RECOVERY']
actual = []
for now, observation, edge_evidence in sequence:
    if observation:
        has_valid_path = True
        last_valid = now
        last_evidence = now
        if state == 'NORMAL':
            recovery_since = None
            state = 'NORMAL'
        else:
            if recovery_since is None:
                recovery_since = now
            if now - recovery_since >= 60:
                state = 'NORMAL'
                recovery_since = None
            else:
                state = 'RECOVERY'
    elif has_valid_path and state != 'LOST' and edge_evidence:
        state = 'WFOL'
        last_evidence = now
        recovery_since = None
    else:
        recovery_since = None
        if not has_valid_path or now - last_evidence > 120:
            state = 'LOST'
        else:
            state = 'HOLD'
    actual.append(state)
assert actual == expected, list(zip(sequence, expected, actual))

# Feedforward model: original terms are unchanged and raw trend adds a bounded incremental term.
def ratio(dev_f, trend_f, raw_trend, kff=0.0006):
    target = 0.0025 * dev_f + 0.0008 * trend_f + kff * raw_trend
    return max(-0.30, min(0.30, target))


old = ratio(10.0, 8.0, 12.0, 0.0)
new = ratio(10.0, 8.0, 12.0)
assert close(old, 0.0314)
assert close(new, 0.0386)
assert new > old
assert close(ratio(10.0, 8.0, -12.0), 0.0242)
assert ratio(1000.0, 1000.0, 1000.0) == 0.30
assert ratio(-1000.0, -1000.0, -1000.0) == -0.30

# Existing per-frame slew still limits the combined term.
def slew(previous, target, step=0.07):
    target = max(-0.30, min(0.30, target))
    delta = max(-step, min(step, target - previous))
    return previous + delta


assert close(slew(0.20, 0.30), 0.27)
assert close(slew(0.28, 0.30), 0.30)
assert close(14.0 * 0.70, 9.8)
base_out = 9.8
turn = 0.20
left, right = base_out * (1.0 + turn), base_out * (1.0 - turn)
assert close(left, 11.76) and close(right, 7.84)
assert left >= 0 and right >= 0

print('PASS: V5.3 GBK-compatible encoding and balanced C structures')
print('PASS: WFOL needs current whiteout + same-side measured edge cluster; LOST cannot auto-enter')
print('PASS: fallback estimates do not overwrite last real observation')
print('PASS: edge-evidence timing allows continued WFOL, then 120 ms HOLD before LOST')
print('PASS: row-distance geometry, contradiction rejection and trend clamp model')
print('PASS: raw-trend Kff=0.0006, existing slew/total limits and 70% WFOL speed model')
print('PASS: V5.2 nearest-row sampling and hardware fault hooks remain')
print('NOTE: ADS/TASKING compilation and lifted-wheel/on-car validation are still required.')

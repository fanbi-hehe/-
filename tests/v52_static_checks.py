"""Windows PowerShell: python tests/v52_static_checks.py <repo-root>

Static and numerical checks for the V5.2 control chain. This does not replace
ADS/TASKING compilation or on-car validation.
"""
from pathlib import Path
import re
import sys

ROOT = Path(sys.argv[1] if len(sys.argv) > 1 else '.').resolve()
FILES = [
    'code/track.c', 'code/track.h', 'code/control.c', 'code/control.h',
    'code/track_view.c', 'user/cpu0_main.c', 'user/isr.c',
]


def read(rel):
    # All modified C/H content is GBK-compatible; new control files are ASCII.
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

all_text = '\n'.join(sources.values())
for legacy in (
    'control_set_lookahead', 'control_get_lookahead',
    'control_set_track_px', 'control_get_track_px',
    'control_set_slew', 'control_get_slew',
):
    assert legacy not in all_text, f'legacy API remains: {legacy}'

track_c = sources['code/track.c']
track_h = sources['code/track.h']
control_c = sources['code/control.c']
control_h = sources['code/control.h']
main_c = sources['user/cpu0_main.c']

# Vision: separate sources, pixel-verified whiteout, ms path state and retained element detection.
for symbol in ('track_left_src', 'track_right_src', 'track_mid_src',
               'TRACK_PATH_NORMAL', 'TRACK_PATH_HOLD', 'TRACK_PATH_LOST', 'TRACK_PATH_RECOVERY'):
    assert symbol in track_h and symbol in track_c, f'missing path symbol {symbol}'
assert 'track_row_white_pct' in track_c
assert 'TRACK_WHITEOUT_ROW_PCT' in track_c
assert 'TRACK_PATH_HOLD_MAX_MS' in track_c
assert 'TRACK_PATH_RECOVERY_MS' in track_c
for flag in ('track_cross_flag', 'track_island_flag', 'track_narrow_flag'):
    assert flag in track_c, f'element detection removed: {flag}'
    assert flag not in control_c, f'element directly interferes with controller: {flag}'

# Execution: continuous ratio is mixed using the current ramped speed.
assert re.search(r'diff\s*=\s*ctrl_base_out_f\s*\*\s*ctrl_turn_ratio', control_c)
assert 'ctrl_target_l_f' in control_c and 'ctrl_target_r_f' in control_c
assert 'CTRL_SPEED_FILTER_RAW' in control_h
assert re.search(r'ctrl_speed_filter_mode\s*=\s*CTRL_SPEED_FILTER_RAW', control_c)
assert 'CTRL_SPEED_FILTER_AVG3' in control_c
assert 'CTRL_SPEED_FILTER_AVG5' in control_c
assert 'CTRL_SPEED_FILTER_EMA' in control_c
assert 'CTRL_FAULT_STALL_LEFT' in control_c and 'CTRL_FAULT_STALL_RIGHT' in control_c
assert 'CTRL_FAULT_VISION_TIMEOUT' in control_c
assert 'raw_l,raw_r' in control_c and 'ctrl_log[i].raw_l' in control_c
assert '// 20ms:' in sources['user/isr.c']
assert main_c.index('control_notify_frame();') < main_c.index('track_process();')

# Numeric mixer: startup cannot command an inner-wheel reversal through the old base/base_out mismatch.
def mix(base_out, ratio, limit=24.0):
    diff = base_out * ratio
    return tuple(max(-limit, min(limit, v)) for v in (base_out + diff, base_out - diff))

left, right = mix(2.0, 0.30)
assert close(left, 2.6) and close(right, 1.4), (left, right)
assert left >= 0 and right >= 0
assert mix(0.0, 0.30) == (0.0, 0.0)
assert mix(14.0, 0.20)[0] > mix(14.0, 0.20)[1]
assert mix(14.0, -0.20)[0] < mix(14.0, -0.20)[1]

# Incremental PI formula and conditional anti-windup, using the same constants as the C implementation.
def pi_step(trim, last_err, target, actual, kp=9.0, ki=4.0, ff=160.0):
    err = target - actual
    delta = kp * (err - last_err) + ki * err
    candidate = max(-4000.0, min(4000.0, trim + delta))
    unsat = target * ff + candidate
    if ((unsat > 10000.0 and candidate > trim) or
            (unsat < -10000.0 and candidate < trim)):
        candidate = trim
    duty = max(-10000.0, min(10000.0, target * ff + candidate))
    return candidate, err, duty

trim, last_err, duty = pi_step(0.0, 0.0, 100.0, 0.0)
assert trim == 0.0 and duty == 10000.0
trim2, _, _ = pi_step(trim, last_err, 100.0, 0.0)
assert trim2 == 0.0, 'trim grew while PWM was saturated'
trim3, _, duty3 = pi_step(trim2, last_err, 100.0, 100.0)
assert trim3 < 0.0, 'controller did not leave saturation when error reversed'

# Millisecond state timing: valid for 60 ms -> NORMAL; no observation for >120 ms -> LOST.
state = 'LOST'
last_valid = None
recovery_since = None
for now, valid in ((0, True), (60, True), (61, False), (180, False), (181, False)):
    if valid:
        last_valid = now
        if state == 'NORMAL':
            recovery_since = None
        else:
            if recovery_since is None:
                recovery_since = now
            state = 'NORMAL' if now - recovery_since >= 60 else 'RECOVERY'
    else:
        recovery_since = None
        if last_valid is None or now - last_valid > 120:
            state = 'LOST'
        else:
            state = 'HOLD'
    if now == 0:
        assert state == 'RECOVERY'
    elif now == 60:
        assert state == 'NORMAL'
    elif now in (61, 180):
        assert state == 'HOLD'
    else:
        assert state == 'LOST'

print('PASS: GBK-compatible encoding and balanced C structures')
print('PASS: no removed Ld/track/slew API references')
print('PASS: source separation, whiteout, ms path states and retained element detection')
print('PASS: continuous base_out mixer, startup 2.6/1.4 example and turn signs')
print('PASS: RAW/AVG3/AVG5/EMA filter paths and independent safety hooks')
print('PASS: incremental PI anti-windup model')
print('PASS: RECOVERY/NORMAL/HOLD/LOST millisecond timing model')
print('NOTE: ADS/TASKING compilation and on-car tests are separate required steps.')

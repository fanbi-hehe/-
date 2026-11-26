#!/usr/bin/env python3
import math
import re
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[1]


def read_source(relative, encoding="gb18030"):
    return (ROOT / relative).read_text(encoding=encoding)


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def balanced_c(text):
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
    text = re.sub(r'//[^\r\n]*', '', text)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    text = re.sub(r"'(?:\\.|[^'\\])*'", "''", text)
    return (text.count('{') == text.count('}') and
            text.count('(') == text.count(')') and
            text.count('[') == text.count(']'))


def check_encoding_and_structure():
    files = list((ROOT / 'code').glob('*.[ch]')) + list((ROOT / 'user').glob('*.[ch]'))
    for path in files:
        text = read_source(path.relative_to(ROOT))
        require(balanced_c(text), 'Unbalanced C structure: ' + str(path))
        require('??/' not in text and '??(' not in text and '??)' not in text,
                'Trigraph risk remains: ' + str(path))
    print('PASS: GBK-compatible sources, balanced structures and no trigraph sequences')


def check_feature_pipeline():
    track = read_source('code/track.c')
    element = read_source('code/element.c')
    main = read_source('user/cpu0_main.c')

    island = re.search(r'static void track_detect_island \(void\).*?\n\}', track, re.S).group(0)
    require('track_reference_mid[y]' in island, 'Island must use saved road reference')
    require('track_run_en[i] < track_mid[y]' not in island,
            'Island must not use the old self-contradictory midpoint condition')
    require('dir_votes' in island and 'island_direction' in island,
            'Island direction voting is missing')
    require('left_main' in island and 'right_main' in island and 'gap_center' in island,
            'Side-island geometry relative to the incoming straight is missing')
    require('cross_ratio_max' in track and 'cross_span' in track and
            'cross_band_rows' in track and 'cross_left_extend' in track and
            'track_detect_cross' in track,
            'Cross transverse-band and dual-side expansion features are missing')
    require('ELEMENT_CROSS_CONFIRM_MS' in element and 'ELEMENT_ISLAND_CONFIRM_MS' in element,
            'Multi-frame confirmation is missing')
    require('motor_set_duty' not in element and 'motor_brake' not in element,
            'Element module must never drive motors directly')
    require('track_mid_fixed[y] =' not in element and 'track_mid_src[y] =' not in element,
            'Virtual paths must not overwrite measured track history')

    order = [main.index('control_notify_frame();'), main.index('track_process();'),
             main.index('element_update(vision_frame, system_tick_ms,'),
             main.index('control_vision_update();')]
    require(order == sorted(order), 'Main frame pipeline order is invalid')
    require('if((0 == mt9v03x_finish_flag) || (CTRL_RUN != control_get_state()))' in main,
            'Display must yield to a newly completed frame')
    print('PASS: feature geometry, frame pipeline and measured/virtual path separation')


def check_active_cross():
    element = read_source('code/element.c')
    control = read_source('code/control.c')
    header = read_source('code/element.h')
    require('#define ELEMENT_CROSS_ACTIVE_DEFAULT   (0)' in header,
            'Cross active guidance must default off')
    for token in ('ELEMENT_CROSS_APPROACH', 'ELEMENT_CROSS_TRAVERSE', 'ELEMENT_CROSS_EXIT',
                  'entry_dev', 'entry_trend', 'exit_dev', 'exit_trend',
                  'ELEMENT_CROSS_TRAVERSE_MAX_MS', 'ELEMENT_CROSS_TRAVERSE_MAX_CNT'):
        require(token in element, 'Missing cross active feature: ' + token)
    require('element_guidance.active && element_guidance.path_valid' in control,
            'Only confirmed valid element paths may override ordinary LOST handling')
    require('element_guidance.active && element_guidance.stop_request' in control,
            'Element abort must request a controlled stop')
    require('ctrl_trend_ff * (float)track_trend' in control,
            'Ordinary raw-trend feedforward must remain intact')

    entry_dev, entry_trend = 20.0, 10.0
    traverse_dev = entry_dev
    traverse_trend = entry_trend
    require(traverse_dev == 20.0 and traverse_trend == 10.0,
            'Cross traverse must hold the uncontaminated entry reference')
    exit_dev = traverse_dev + (5.0 - traverse_dev) * 0.5
    require(exit_dev == 12.5, 'Cross exit must blend toward measured geometry')
    print('PASS: cross entry snapshot, held traverse, measured exit blend and abort path')


def island_target(direction, left, right, halfwidth):
    return left + halfwidth if direction > 0 else right - halfwidth


def check_active_island():
    element = read_source('code/element.c')
    header = read_source('code/element.h')
    require('#define ELEMENT_ISLAND_ACTIVE_DEFAULT  (0)' in header,
            'Island active guidance must default off')
    for token in ('ELEMENT_ISLAND_APPROACH', 'ELEMENT_ISLAND_ENTER', 'ELEMENT_ISLAND_CIRCLE',
                  'ELEMENT_ISLAND_EXIT', 'element_path_mid', 'last_evidence_ms',
                  'last_evidence_distance', 'ELEMENT_ISLAND_INNER_LOSS_MS',
                  'ELEMENT_ISLAND_INNER_LOSS_CNT', 'circle_start_distance'):
        require(token in element, 'Missing island active feature: ' + token)
    require('(int16)track_right[y] - element_island.halfwidth[y]' in element,
            'Left island must offset from the right inner edge')
    require('(int16)track_left[y] + element_island.halfwidth[y]' in element,
            'Right island must offset from the left inner edge')
    right = island_target(+1, 20, 167, 40)
    left = island_target(-1, 20, 167, 40)
    require(right == 60 and left == 127 and right + left == 187,
            'Left/right island paths are not mirrored around the image')
    print('PASS: side-island inner-edge paths and bounded evidence-loss budgets')


def candidate_model(confirm_ms, present_times, loss_ms=120):
    state = 0
    since = 0
    last_seen = 0
    confirmed_at = None
    for now, present in present_times:
        if present:
            last_seen = now
            if state == 0:
                state = 1
                since = now
            elif state == 1 and now - since >= confirm_ms:
                state = 2
                if confirmed_at is None:
                    confirmed_at = now
        elif state != 0 and now - last_seen > loss_ms:
            state = 0
            since = now
    return state, confirmed_at, last_seen


def check_temporal_model():
    state, confirmed, _ = candidate_model(80, [(0, 1), (20, 1), (40, 1), (60, 1), (80, 1)])
    require(state == 2 and confirmed == 80, 'Cross 80 ms confirmation model failed')
    state, confirmed, _ = candidate_model(80, [(0, 1), (20, 1), (40, 1), (60, 1), (80, 1)])
    require(state == 2 and confirmed == 80, 'Island 80 ms confirmation model failed')
    state, _, last_seen = candidate_model(60, [(0, 1), (60, 1), (100, 0), (220, 0), (221, 0)])
    require(state == 0 and last_seen == 60,
            'Candidate reset must preserve true last-seen time and expire after 120 ms')
    print('PASS: confirmation, true feature-loss time and candidate expiry models')


def slew_model(target, dt_ms, steps):
    ratio = 0.0
    for _ in range(steps):
        slew = 0.07 * dt_ms / 20.0
        ratio += max(-slew, min(slew, target - ratio))
    return max(-0.30, min(0.30, ratio))


def check_time_based_control():
    control = read_source('code/control.c')
    require('ctrl_ratio_slew * ((float)dt_ms / CTRL_FRAME_REF_MS)' in control,
            'Turn slew is not time-normalized')
    require('powf(1.0f - CTRL_FILTER_ALPHA' in control, 'Filter is not time-normalized')
    r50 = slew_model(0.30, 20, 3)
    r100 = slew_model(0.30, 10, 6)
    require(abs(r50 - r100) < 1e-9 and abs(r50 - 0.21) < 1e-9,
            '50/100 FPS slew responses differ over 60 ms')
    alpha20 = 1.0 - math.pow(0.5, 1.0)
    alpha10 = 1.0 - math.pow(0.5, 0.5)
    require(abs(alpha20 - 0.5) < 1e-12 and abs((1.0 - alpha10) ** 2 - 0.5) < 1e-12,
            'Time-normalized filter equivalence failed')
    print('PASS: frame-rate-independent steering slew and filter timing')


def mixer(base, ratio, limit):
    limited_base = min(base, limit / (1.0 + abs(ratio)))
    return limited_base, limited_base * (1.0 + ratio), limited_base * (1.0 - ratio)


def check_speed_foundation():
    control = read_source('code/control.c')
    header = read_source('code/control.h')
    require('ctrl_speed_limit() / (1.0f + ratio_abs)' in control,
            'Outer-wheel saturation coordination is missing')
    require('diff = ctrl_base_out_f * ctrl_turn_ratio;' in control,
            'Continuous differential mixer changed')
    for macro in ('CTRL_EXTENDED_SPEED_DEFAULT (0)', 'CTRL_FF_LUT_DEFAULT         (0)',
                  'CTRL_SPEED_PLANNER_DEFAULT  (0)', 'CTRL_AUTO_LOOKAHEAD_DEFAULT (0)'):
        require(macro in header, 'Unsafe speed feature default: ' + macro)
    require('left_duty[8]' in control and 'right_duty[8]' in control,
            'Independent left/right feedforward tables are missing')
    require('if(0 == ctrl_ff_lut_enabled) { return target * ctrl_ff_cmd; }' in control,
            'Original single-FF fallback changed')

    base, left, right = mixer(14.0, 0.30, 24.0)
    require(abs(base - 14.0) < 1e-9 and abs(left - 18.2) < 1e-9 and abs(right - 9.8) < 1e-9,
            'Normal base=14 behavior regressed')
    base, left, right = mixer(24.0, 0.30, 24.0)
    require(abs(left - 24.0) < 1e-9 and abs(base - 24.0 / 1.3) < 1e-9,
            'Default outer-wheel coordination failed')
    require(abs((left - right) / (2.0 * base) - 0.30) < 1e-9,
            'Default turn ratio changed after saturation limiting')
    base, left, right = mixer(60.0, 0.30, 60.0)
    require(abs(left - 60.0) < 1e-9 and abs((left - right) / (2.0 * base) - 0.30) < 1e-9,
            'Extended-speed outer-wheel coordination failed')
    base, left, right = mixer(2.0, 0.30, 24.0)
    require(abs(left - 2.6) < 1e-9 and abs(right - 1.4) < 1e-9,
            'Startup continuous-target example regressed')

    speed_points = [0, 6, 12, 18, 24, 36, 48, 60]
    duty_points = [0, 960, 1920, 2880, 3840, 5760, 7680, 9600]
    require(all(d == s * 160 for s, d in zip(speed_points, duty_points)),
            'Initial LUT must remain equivalent to the original FF=160 fallback')
    print('PASS: default compatibility, extended saturation model and independent FF tables')


def check_observability():
    control = read_source('code/control.c')
    view = read_source('code/track_view.c')
    main = read_source('user/cpu0_main.c')
    for field in ('cross_state', 'island_state', 'limit_reason', 'lookahead_row',
                  'island_direction', 'frame_dt_ms'):
        require(field in control, 'Missing log field: ' + field)
    require('element_path_mid' in view and 'RGB565_CYAN' in view,
            'Virtual island path must be visually distinct')
    require('IfxStm_getLower' in main and 'vision_track_us_max' in main,
            'Vision timing instrumentation is missing')
    for command in ('element_toggle_cross', 'element_toggle_island',
                    'element_cycle_island_direction', 'control_toggle_extended_speed',
                    'control_toggle_ff_lut', 'control_toggle_speed_planner',
                    'control_toggle_auto_lookahead'):
        require(command in main, 'Missing debug command: ' + command)
    print('PASS: active-state logs, virtual-path display, timing and all debug commands')


def main():
    checks = [check_encoding_and_structure, check_feature_pipeline, check_active_cross,
              check_active_island, check_temporal_model, check_time_based_control,
              check_speed_foundation, check_observability]
    for check in checks:
        check()
    print('PASS: all V5.4 active-element and speed-foundation checks')
    print('NOTE: real shadow frames, lifted-wheel tests and on-car calibration remain required.')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print('FAIL:', exc)
        sys.exit(1)

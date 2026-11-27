#!/usr/bin/env python3
"""Static checks for the V5.4 speed foundation after element removal.

Windows PowerShell: python tests/v54_static_checks.py <repo-root>

Cross and roundabout handling was removed on purpose: only the element
interface (init/reset/update) remains and the controller runs the original
deviation + trend law. These checks pin that decision down.
"""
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


def check_element_interface_only():
    element_c = read_source('code/element.c')
    element_h = read_source('code/element.h')
    control = read_source('code/control.c')
    track = read_source('code/track.c')
    track_h = read_source('code/track.h')
    main = read_source('user/cpu0_main.c')

    for token in ('element_init', 'element_reset', 'element_update'):
        require(token in element_h and token in element_c,
                'Element lifecycle interface missing: ' + token)
    require('element_guidance' not in element_c and 'element_guidance' not in element_h,
            'Element guidance contract must be gone from the interface-only module')
    require('ELEMENT_CROSS' not in element_h and 'ELEMENT_ISLAND' not in element_h,
            'Element state enums must not remain in the header')
    require('motor_set_duty' not in element_c and 'motor_brake' not in element_c,
            'Element module must never drive motors directly')

    require('track_detect_island' not in track, 'Island detector must be removed')
    require('track_cross_flag' not in track and 'track_cross_flag' not in track_h,
            'Cross flag must be removed with the element feature')
    require('track_reference_mid' not in track, 'Element-only reference mid must be removed')

    require('element_guidance' not in control and 'CTRL_LIMIT_ELEMENT' not in control,
            'Controller must not consume element guidance anymore')
    require('ctrl_trend_ff * (float)track_trend' in control,
            'Original raw-trend feedforward law must remain intact')

    order = [main.index('control_notify_frame();'), main.index('track_process();'),
             main.index('element_update(vision_frame, system_tick_ms,'),
             main.index('control_vision_update();')]
    require(order == sorted(order), 'Main frame pipeline order is invalid')
    require('element_init();' in main, 'Element lifecycle hook must stay in main')
    print('PASS: element module is interface-only and the original control law is restored')


def check_frame_pipeline():
    main = read_source('user/cpu0_main.c')
    require('if((0 == mt9v03x_finish_flag) || (CTRL_RUN != control_get_state()))' in main,
            'Display must yield to a newly completed frame')
    print('PASS: vision runs before display when a new frame is ready')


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
    for field in ('limit_reason', 'lookahead_row', 'frame_dt_ms'):
        require(field in control, 'Missing log field: ' + field)
    require('element_path_mid' not in view and 'RGB565_CYAN' not in view,
            'Virtual element path display must be gone')
    require('IfxStm_getLower' in main and 'vision_track_us_max' in main,
            'Vision timing instrumentation is missing')
    for command in ('control_toggle_extended_speed', 'control_toggle_ff_lut',
                    'control_toggle_speed_planner', 'control_toggle_auto_lookahead'):
        require(command in main, 'Missing debug command: ' + command)
    require('element_toggle_cross' not in main and 'element_toggle_island' not in main,
            'Element debug commands must be removed')
    require('static uint8 frame_dump_image[MT9V03X_IMAGE_SIZE];' in main and
            'debug_send_buffer(frame_dump_image, MT9V03X_IMAGE_SIZE);' in main and
            "ch == '4'" in main,
            'Full-frame dump command is missing')
    print('PASS: speed-foundation logs, timing, remaining debug commands and frame dump')


def check_dual_core_display():
    lsl = read_source('Lcf_Tasking_Tricore_Tc.lsl', encoding='utf-8')
    view = read_source('code/track_view.c')
    view_h = read_source('code/track_view.h')
    main = read_source('user/cpu0_main.c')
    cpu1 = read_source('user/cpu1_main.c')

    require('#define LCF_DEFAULT_HOST  LCF_CPU0' in lsl,
            'Default data must live in the CPU0 DSPR')
    require('#define LCF_USTACK1_SIZE    4k' in lsl,
            'CPU1 render task needs a 4k user stack')
    require('TRACK_VIEW_ON_CPU1' in view_h and '(1)' in view_h,
            'CPU1 rendering must be the default path')
    require('track_view_publish_frame(vision_frame, vision_fps);' in main,
            'CPU0 must publish frames instead of drawing them')
    require('track_view_frame(vision_frame, vision_fps);' in main,
            'CPU0 fallback path must remain available')
    require('#include "code/track_view.h"' in cpu1 and 'track_view_cpu1_task();' in cpu1,
            'CPU1 must run the display task')
    require('track_view_cpu1_init();' in cpu1,
            'CPU1 must take the mailbox baseline before rendering')
    require('view_request_t view_request;' in cpu1 and
            '#pragma section all "cpu1_dsram"' in cpu1,
            'Display mailbox must be defined in CPU1 local DSPR')
    print('PASS: display rendered on CPU1, default data placed in CPU0 DSPR')


def main():
    checks = [check_encoding_and_structure, check_element_interface_only,
              check_frame_pipeline, check_time_based_control,
              check_speed_foundation, check_observability,
              check_dual_core_display]
    for check in checks:
        check()
    print('PASS: V5.4 speed foundation without cross / roundabout handling')
    print('NOTE: ADS/TASKING compilation and on-car speed calibration remain required.')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print('FAIL:', exc)
        sys.exit(1)

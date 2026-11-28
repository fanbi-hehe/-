#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
element_replay.py —— 把 V5.4.4 的元素层（track_geometry_scan + element.c 状态机）搬到 PC 上跑。

它只做两件事：
  1. 逐帧算 code/track.c 里新加的开口观测量（open_rows / open_near / open_run / open_pct /
     open_side / open_white），用的是 tools/replay_track.py 里那份忠实复刻的边线跟踪；
  2. 把这些观测量按给定时距喂给 element.c 的状态机复刻，输出每帧的状态与引导量。

这样"识别阈值到底在实拍帧上是什么表现"就能离线看，不用上车试。

用法：
  python tools/element_replay.py                        # 跑 data/ 下全部 pgm, 按目录分组
  python tools/element_replay.py --step-ms 20           # 假设相邻帧相隔 20 ms（默认）
  python tools/element_replay.py --wide 140             # 换判开口的宽度比
  python tools/element_replay.py --frame <one.pgm>      # 只看一帧的特征
"""

import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import replay_track as rt  # noqa: E402

# ---- 与 code/track.h 2c 节一致 ----
OPEN_ROW_LO = 15
OPEN_ROW_HI = 64
OPEN_NEAR_ROW = 40
OPEN_WIDE_PCT = 125
A_MILLI = 1700          # track_w_a_milli 默认值，实车会由拟合更新
V_VP = -30

# ---- 与 code/element.h 一致 ----
STATE_NONE, STATE_OPEN, STATE_RING = 0, 1, 2
TYPE_NONE, TYPE_CROSS, TYPE_RING, TYPE_OPEN = 0, 1, 2, 3
OPEN_ROWS = 4
OPEN_NEAR_ROWS = 2
OPEN_CONFIRM_MS = 40
OPEN_CLEAR_MS = 60
RING_ENTER_MS = 250
RING_SIDE_VOTES = 3
RING_CLEAR_MS = 100
RING_MAX_MS = 2500
COOLDOWN_MS = 300
OPEN_BASE_SCALE = 85
RING_BASE_SCALE = 78

STATE_NAME = {STATE_NONE: "NONE", STATE_OPEN: "OPEN", STATE_RING: "RING"}
TYPE_NAME = {TYPE_NONE: "none", TYPE_CROSS: "CROSS", TYPE_RING: "RING", TYPE_OPEN: "open?"}


def model_w(y):
    return (A_MILLI * (y - V_VP)) // 1000


def open_features(fr, wide_pct=OPEN_WIDE_PCT):
    """复刻 track_geometry_scan()。"""
    rows = near = run = run_max = white = 0
    pct_max = 0
    side = 0
    for y in range(OPEN_ROW_HI, OPEN_ROW_LO - 1, -1):
        mw = model_w(y)
        is_open = False
        pct = 0
        l_clip = r_clip = False
        if fr.mid_src[y] == rt.MID_WHITEOUT:
            is_open, pct, l_clip, r_clip = True, 250, True, True
            white += 1
        else:
            l_clip = fr.left[y] <= 1
            r_clip = fr.right[y] >= rt.TRACK_W - 2
            if fr.edge_valid[y] and mw > 0:
                span = fr.right[y] - fr.left[y]
                pct = min(250, span * 100 // mw)
                if pct >= wide_pct:
                    is_open = True
        if not is_open:
            run = 0
            continue
        rows += 1
        if y >= OPEN_NEAR_ROW:
            near += 1
        pct_max = max(pct_max, pct)
        run += 1
        run_max = max(run_max, run)
        if l_clip and not r_clip:
            side -= 1
        elif r_clip and not l_clip:
            side += 1
    return dict(rows=rows, near=near, run=run_max, pct=pct_max, white=white,
                side=(1 if side > 0 else (-1 if side < 0 else 0)))


class ElementSM(object):
    """复刻 element.c。"""

    def __init__(self):
        self.state = STATE_NONE
        self.type = TYPE_NONE
        self.dir = 0
        self.votes = 0
        self.state_ms = 0
        self.seen_ms = 0
        self.pending = False
        self.pending_ms = 0
        self.last_exit_ms = 0
        self.now = 0

    def present(self, f):
        return f['rows'] >= OPEN_ROWS and f['near'] >= OPEN_NEAR_ROWS

    def _enter(self, state):
        self.state, self.state_ms, self.seen_ms = state, self.now, self.now
        self.votes, self.pending = 0, False
        if state == STATE_OPEN:
            self.type, self.dir = TYPE_OPEN, 0

    def _exit(self, t):
        self.type, self.state, self.state_ms = t, STATE_NONE, self.now
        self.last_exit_ms, self.votes, self.dir = self.now, 0, 0

    def feed(self, f, dt_ms):
        """喂一帧，返回 (state, type, dir, base_scale, hold_valid) 这一帧生效的引导量。"""
        self.now += dt_ms
        p = self.present(f)
        if self.state == STATE_NONE:
            if not p:
                self.pending = False
            elif (self.last_exit_ms != 0) and ((self.now - self.last_exit_ms) < COOLDOWN_MS):
                self.pending = False
            elif not self.pending:
                self.pending, self.pending_ms, self.type = True, self.now, TYPE_NONE
            elif (self.now - self.pending_ms) >= OPEN_CONFIRM_MS:
                self._enter(STATE_OPEN)
        else:
            if p:
                self.seen_ms = self.now
                self.votes += f['side']
                if self.state == STATE_OPEN and (self.now - self.state_ms) >= RING_ENTER_MS:
                    if self.votes >= RING_SIDE_VOTES:
                        self.dir = 1
                    elif self.votes <= -RING_SIDE_VOTES:
                        self.dir = -1
                    else:
                        self.dir = 0
                    self.state, self.type = STATE_RING, TYPE_RING
            else:
                clear = RING_CLEAR_MS if self.state == STATE_RING else OPEN_CLEAR_MS
                if (self.now - self.seen_ms) >= clear:
                    self._exit(TYPE_RING if self.state == STATE_RING else TYPE_CROSS)
            if self.state != STATE_NONE and (self.now - self.state_ms) >= RING_MAX_MS:
                self._exit(TYPE_RING if self.state == STATE_RING else TYPE_OPEN)

        if self.state == STATE_RING:
            return self.state, self.type, self.dir, RING_BASE_SCALE, 0
        if self.state == STATE_OPEN:
            return self.state, self.type, self.dir, OPEN_BASE_SCALE, 1
        return self.state, self.type, self.dir, 100, 0


def frames_of(d):
    return sorted(glob.glob(os.path.join(d, '*.pgm')))


def run_sequence(paths, step_ms, wide_pct):
    sm = ElementSM()
    out = []
    for p in paths:
        fr = rt.run_old(rt.read_pgm(p))
        f = open_features(fr, wide_pct)
        st = sm.feed(f, step_ms)
        out.append((os.path.basename(p)[6:-4], f, st))
    return out


def print_folder(title, paths, wide_pct):
    """逐帧打印特征与"是否成立"，不做跨帧状态机（这些帧之间相隔数秒，不是连续帧）。"""
    print('== %s  (%d frames)' % (title, len(paths)))
    print('  %-10s %5s %5s %5s %5s %5s %5s  %s' % (
        'frame', 'rows', 'near', 'run', 'pct', 'wht', 'side', 'present'))
    hit = 0
    for p in paths:
        fr = rt.run_old(rt.read_pgm(p))
        f = open_features(fr, wide_pct)
        pres = f['rows'] >= OPEN_ROWS and f['near'] >= OPEN_NEAR_ROWS
        hit += 1 if pres else 0
        print('  %-10s %5d %5d %5d %5d %5d %5d  %s' % (
            os.path.basename(p)[6:-4], f['rows'], f['near'], f['run'], f['pct'],
            f['white'], f['side'], 'YES' if pres else '-'))
    print('  -> %d/%d 帧成立\n' % (hit, len(paths)))
    return hit, len(paths)


def synthetic(seq):
    """seq: [(rows, near, side, dt_ms), ...] 直接构造观测量，用来验证时序逻辑。"""
    sm = ElementSM()
    out = []
    for rows, near, side, dt in seq:
        st = sm.feed(dict(rows=rows, near=near, run=rows, pct=250, white=0, side=side), dt)
        out.append((st[0], st[1], st[2], st[3], st[4]))
    return out


def selftest():
    ok = True

    def expect(name, trace, want_state, want_type=None):
        nonlocal ok
        st, ty, dr, base, hold = trace[-1]
        good = (st == want_state) and (want_type is None or ty == want_type)
        ok = ok and good
        print('  %-46s state=%-5s type=%-6s %s' % (
            name, STATE_NAME[st], TYPE_NAME[ty], 'OK' if good else 'FAIL'))

    print('== 时序自测')
    # 一次 200 ms 的开口：应当 OPEN -> 闭合 -> 归档 CROSS
    trace = synthetic([(10, 4, 1, 20)] * 10 + [(0, 0, 0, 20)] * 6)
    expect('200 ms 开口后闭合 = CROSS', trace, STATE_NONE, TYPE_CROSS)

    # 持续 1 s 的开口：应当进 RING，且方向跟着投票走
    trace = synthetic([(10, 4, 1, 20)] * 50)
    expect('1 s 单向开口 = RING(dir=+1)', trace, STATE_RING, TYPE_RING)
    print('    dir=%+d base=%d hold=%d' % (trace[-1][2], trace[-1][3], trace[-1][4]))

    # 对称开口（side 恒 0）：进 RING 但方向未知
    trace = synthetic([(10, 4, 0, 20)] * 50)
    expect('1 s 对开口 = RING(dir=0)', trace, STATE_RING, TYPE_RING)
    print('    dir=%+d' % trace[-1][2])

    # 只有远处张开(near 不够)：不该触发
    trace = synthetic([(20, 0, 1, 20)] * 50)
    expect('只有远端张开 = 不触发', trace, STATE_NONE)

    # 超时：一直开着也要在 RING_MAX_MS 左右退出一次
    trace = synthetic([(10, 4, 1, 20)] * 200)
    exits = [t for i, t in enumerate(trace) if i > 0 and trace[i - 1][0] != STATE_NONE and t[0] == STATE_NONE]
    print('  %-46s %s' % ('无限开口一定有退出', 'OK' if exits else 'FAIL'))
    ok = ok and bool(exits)

    # 冷却：刚退出后立刻再开口，不应马上重新接管
    seq = [(10, 4, 1, 20)] * 10 + [(0, 0, 0, 20)] * 6 + [(10, 4, 1, 20)] * 3
    trace = synthetic(seq)
    expect('退出后 60 ms 内不再触发 = 冷却生效', trace, STATE_NONE)

    print('  => %s' % ('全部通过' if ok else '有失败项'))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.join(HERE, '..', 'data'))
    ap.add_argument('--wide', type=int, default=OPEN_WIDE_PCT)
    ap.add_argument('--frame', default=None)
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    if args.frame:
        fr = rt.run_old(rt.read_pgm(args.frame))
        f = open_features(fr, args.wide)
        print('%s  open: %s' % (args.frame, f))
        print('  present = %s' % (f['rows'] >= OPEN_ROWS and f['near'] >= OPEN_NEAR_ROWS))
        return 0

    cross = os.path.join(args.data, '20261128_环岛与十字', '十字')
    isl = os.path.join(args.data, '20261128_环岛与十字', '环岛')
    tp = fp = tn = fn = 0
    for title, d, pos in (('十字', cross, True), ('环岛', isl, True)):
        paths = frames_of(d)
        h, n = print_folder(title, paths, args.wide)
        if pos:
            tp += h
            fn += n - h

    for title, d in (('白场七帧（白纸特写，非行驶场景）', os.path.join(args.data, '20261127_白场七帧')),
                     ('20cm 标定 frames', os.path.join(args.data, '20261128_20cm标定', 'frames')),
                     ('20cm 标定 roundabout', os.path.join(args.data, '20261128_20cm标定', 'roundabout'))):
        paths = frames_of(d)
        if paths:
            h, n = print_folder('负样本 · ' + title, paths, args.wide)
            fp += h
            tn += n - h
    print('汇总: 元素帧命中 %d/%d, 负样本误报 %d/%d' % (tp, tp + fn, fp, fp + tn))
    return 0


if __name__ == '__main__':
    sys.exit(main())

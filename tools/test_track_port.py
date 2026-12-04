#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_track_port.py -- track_port / vid_scan 的冒烟 + 语义自测（纯 assert）。

跑：
    python tools/test_track_port.py

覆盖：
  1. row_runs  逐行白段：边界、暗缝合并（<=8 合并 / 9 不合并）、最多 8 段、阈值等号
  2. otsu      合成双峰图：阈值落在下限 50（暗类 40 被判黑）、mean/dark_pct/bin_pct
  3. track_process 真实帧：白场七帧 / 28cm 直道 / v544 元素帧 各 2~3 帧，
     无异常、open_rows 范围、w_fit 有值、thr∈[50,235]、类型/重复性
  4. geom_scan 合成图：全白 -> full_rows 大；正常定宽赛道 -> lane_rows 大
  5. vid_scan  collect() 帧号排序（不跑批量扫描，避免处理 data/ 里成批录像）
"""

from __future__ import annotations

import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import track_port as tp  # noqa: E402
import vid_scan  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PASS = [0]


def ok(cond, msg):
    assert cond, "FAIL: " + msg
    PASS[0] += 1
    print("  PASS  " + msg)


def make_row(white_ranges):
    row = np.zeros(tp.TRACK_W, np.uint8)
    for a, b in white_ranges:
        row[a:b + 1] = 200
    return row


def test_row_runs():
    print("[1] row_runs")
    port = tp.TrackPort()
    thr = 128

    runs = port._row_runs(make_row([(50, 100)]), thr)
    ok(runs == [(50, 100)], "单段：[(50,100)] -> %s" % (runs,))

    # 暗缝 = 58-49-1 = 8 -> 合并（固件 <= TRACK_RUN_MERGE_GAP）
    runs = port._row_runs(make_row([(10, 49), (58, 90)]), thr)
    ok(runs == [(10, 90)], "暗缝 8px 合并 -> %s" % (runs,))

    # 暗缝 = 59-49-1 = 9 -> 不合并
    runs = port._row_runs(make_row([(10, 49), (59, 90)]), thr)
    ok(runs == [(10, 49), (59, 90)], "暗缝 9px 不合并 -> %s" % (runs,))

    ok(port._row_runs(np.full(tp.TRACK_W, 255, np.uint8), thr) == [(0, tp.TRACK_W - 1)],
       "全白行 -> 单段 (0,187)")

    runs = port._row_runs(make_row([(0, 9), (178, 187)]), thr)
    ok(runs == [(0, 9), (178, 187)], "贴两侧边 -> %s" % (runs,))

    # 超过 8 段：每 20 px 一个单像素白段 -> 只保留前 8 段
    row = make_row([(x, x) for x in range(0, 180, 20)])
    runs = port._row_runs(row, thr)
    ok(len(runs) == tp.TRACK_MAX_RUNS, "超 8 段只留 %d 段 -> %d" % (tp.TRACK_MAX_RUNS, len(runs)))
    ok(runs[-1] == (140, 140), "第 8 段在 x=140 -> %s" % (runs[-1],))

    # 阈值等号：像素 == thr 算白（固件 row[x] >= thr）
    row = make_row([])
    row[94] = thr
    ok(port._row_runs(row, thr) == [(94, 94)], "像素==thr 算白")

    # 全黑行无白段
    ok(port._row_runs(np.zeros(tp.TRACK_W, np.uint8), thr) == [], "全黑行 -> 无白段")

    ok(tp.u8(-1) == 255 and tp.u8(256) == 0, "u8 强转等价 (uint8)")
    ok(tp.idiv(-7, 2) == -3 and tp.idiv(7, 2) == 3, "idiv 向零截断")


def test_otsu():
    print("[2] otsu（合成双峰）")
    # 2/3 暗(40) + 1/3 亮(200)：cut=125 列暗、63 列亮
    cut = (tp.TRACK_W * 2) // 3
    img = np.full((tp.TRACK_H, tp.TRACK_W), 40, np.uint8)
    img[:, cut:] = 200
    port = tp.TrackPort()
    port.process(img)

    ok(port.threshold == 50, "双峰 40/200 -> 阈值 40 被限幅到 TRACK_THR_MIN=50（实际 %d）"
       % port.threshold)
    ok(port.mean == 94, "mean = (40*125 + 200*63)/188 四舍五入 = 94（实际 %d）" % port.mean)
    ok(port.dark_pct == 66, "dark_pct（<120）= 125/188 = 66%%（实际 %d%%）" % port.dark_pct)
    ok(port.bin_pct[0] == 66 and port.bin_pct[3] == 33,
       "bin_pct: 暗 40 落在 <100 的 66%%, 亮 200 落在 [190,215) 的 33%%（实际 %s）"
       % (port.bin_pct,))
    ok(50 <= port.threshold <= 235, "阈值限幅在 [50,235]")

    # 全白图：类间方差退化, best_thr 保持初始 100, 再限幅
    img2 = np.full((tp.TRACK_H, tp.TRACK_W), 255, np.uint8)
    p2 = tp.TrackPort()
    p2.process(img2)
    ok(p2.threshold == 100, "全白图退化 -> 100（固件 best_thr 初值, 实际 %d）" % p2.threshold)
    ok(p2.mean == 255 and p2.dark_pct == 0, "全白图 mean=255 dark_pct=0")


def _frames(pattern):
    return sorted(glob.glob(os.path.join(ROOT, pattern)))


def test_real_frames():
    print("[3] track_process 真实帧")
    sets = [
        ("白场七帧", _frames("data/20261127_白场七帧/*.pgm")[:3]),
        ("v544 元素帧", _frames("data/20261129_v544/*/*.pgm")[:3]),
        ("串口直道帧", _frames("data/20261202_串口帧/frames/*.pgm")[:2]),
    ]
    total = 0
    for label, files in sets:
        if not files:
            print("  SKIP  %s（没找到帧）" % label)
            continue
        port = tp.TrackPort()
        for f in files:
            img = tp.load_frame(f)
            fr = port.process(img)
            total += 1
            name = os.path.basename(f)
            ok(img.shape == (tp.TRACK_H, tp.TRACK_W), "%s %s 形状 %s" % (label, name, img.shape))
            ok(50 <= fr.thr <= 235, "%s %s thr=%d ∈[50,235]" % (label, name, fr.thr))
            ok(0 <= fr.open_rows <= (tp.TRACK_OPEN_ROW_HI - tp.TRACK_OPEN_ROW_LO + 1),
               "%s %s open_rows=%d ∈[0,61]" % (label, name, fr.open_rows))
            ok(isinstance(fr.w_fit, int) and 0 <= fr.w_fit <= 100,
               "%s %s w_fit=%d ∈[0,100]" % (label, name, fr.w_fit))
            ok(isinstance(fr.w_resid, int) and 0 <= fr.w_resid <= 100,
               "%s %s w_resid=%d ∈[0,100]" % (label, name, fr.w_resid))
            ok(fr.path_state in (0, 1, 2, 3, 4),
               "%s %s path_state=%d 合法" % (label, name, fr.path_state))
            ok(-200 <= fr.dev <= 200 and -200 <= fr.trend <= 200,
               "%s %s dev=%d trend=%d 量级合理" % (label, name, fr.dev, fr.trend))
            ok(fr.left.shape == (tp.TRACK_H,) and fr.left.dtype == np.uint8,
               "%s %s 逐行数组 (120,) uint8" % (label, name))
            ok(fr.edge_valid[0] in (0, 1) and fr.mid_src[59] in (0, 1, 2, 3, 4, 5),
               "%s %s src 枚举合法" % (label, name))
    ok(total >= 6, "真实帧共跑 %d 帧（>=6）" % total)

    # 白场七帧：整幅全白 -> 开口带内几乎全是 WHITEOUT
    white = _frames("data/20261127_白场七帧/*.pgm")
    if white:
        port = tp.TrackPort()
        fr = port.process(tp.load_frame(white[0]))
        ok(fr.open_rows >= 20, "白场帧 open_rows=%d 很大（>=20）" % fr.open_rows)
        ok(fr.open_pct == 250, "白场帧 open_pct=250（整行全白记 250）")
        ok(fr.open_white >= 20, "白场帧 open_white=%d（>=20）" % fr.open_white)

    # 同一帧两个新实例结果一致（无隐藏全局状态）
    if white:
        img = tp.load_frame(white[0])
        a = tp.TrackPort().process(img)
        b = tp.TrackPort().process(img)
        same = all(getattr(a, k) == getattr(b, k) for k in tp.SCALARS)
        ok(same, "两实例同帧标量完全一致（确定性）")


def test_geom_scan():
    print("[4] geom_scan（合成图）")
    # 4a 全白
    p = tp.TrackPort()
    fr = p.process(np.full((tp.TRACK_H, tp.TRACK_W), 255, np.uint8))
    ok(fr.geom_full_rows >= 100, "全白图 geom_full_rows=%d（>=100）" % fr.geom_full_rows)
    ok(fr.geom_lane_rows == 0, "全白图 geom_lane_rows=0（实际 %d）" % fr.geom_lane_rows)

    # 4b 正常定宽赛道：白路居中, 宽 w(y)=a*(y-v_vp), 背景 40, 路面 240
    img = np.full((tp.TRACK_H, tp.TRACK_W), 40, np.uint8)
    for y in range(tp.TRACK_H):
        w = (tp.TRACK_W_A_DEFAULT * (y - tp.TRACK_W_VVP)) // 1000
        w = min(w, tp.TRACK_W - 4)
        l = tp.TRACK_W // 2 - w // 2
        r = l + w
        img[y, max(0, l):min(tp.TRACK_W, r)] = 240
    p = tp.TrackPort()
    fr = p.process(img)
    ok(fr.thr == 40 or 50 <= fr.thr <= 235, "合成赛道阈值可用（%d）" % fr.thr)
    ok(fr.geom_lane_rows >= 50,
       "合成赛道 geom_lane_rows=%d（>=50）" % fr.geom_lane_rows)
    ok(fr.w_fit >= 80, "合成赛道 w_fit=%d（>=80, 与 a=1390 自洽）" % fr.w_fit)
    ok(abs(fr.dev) <= 12, "合成赛道 dev=%d 接近 0（|dev|<=12）" % fr.dev)
    ok(fr.path_state == tp.PATH_NORMAL or fr.path_state == tp.PATH_RECOVERY,
       "合成赛道 path_state=%d（NORMAL/RECOVERY）" % fr.path_state)
    ok(fr.control_valid == 1, "合成赛道 control_valid=1")
    # 中线上每行都该在路面内
    cy = 60
    ok(int(fr.left[cy]) < int(fr.mid_fixed[cy]) < int(fr.right[cy]),
       "y=60 左右边含中线：%d < %d < %d" % (fr.left[cy], fr.mid_fixed[cy], fr.right[cy]))

    # 4c 文档里的已知直道帧（28cm、a=1390/v_vp=-27 的裁决帧）：直道 w_fit/w_resid 应 >80、dev≈0
    f152 = os.path.join(ROOT, "data", "20261202_串口帧", "frames", "f_152184.pgm")
    if os.path.isfile(f152):
        fr = tp.TrackPort().process(tp.load_frame(f152))
        ok(fr.w_fit >= 80, "已知直道帧 f_152184 w_fit=%d（>=80，与文档判据一致）" % fr.w_fit)
        ok(fr.w_resid >= 80, "已知直道帧 f_152184 w_resid=%d（>=80，a=1390 与实帧自洽）"
           % fr.w_resid)
        ok(abs(fr.dev) <= 12, "已知直道帧 f_152184 dev=%+d（|dev|<=12）" % fr.dev)
        ok(fr.path_state != tp.PATH_LOST, "已知直道帧 f_152184 不是 LOST")


def test_vid_scan_collect():
    print("[5] vid_scan.collect 帧号排序")
    files = _frames("data/20261129_v544/*/*.pgm")
    if len(files) < 2:
        print("  SKIP  v544 帧不足")
        return
    frames = vid_scan.collect([os.path.join(ROOT, "data/20261129_v544/*/*.pgm")])
    idxs = [i for i, _ in frames]
    ok(idxs == sorted(idxs), "collect 按帧号升序：%s" % (idxs,))
    ok(tp.frame_index("/x/y/frame_164399.pgm") == 164399, "frame_index 取第一组数字")
    ok(tp.frame_index("/x/y/clean_0015.png") == 15, "frame_index 兼容 clean_0015")
    ok(tp.frame_index("/x/y/frame_0067_mean214_3x.png") == 67,
       "frame_index 不会被 _mean214 带偏（=67）")
    ok(tp.frame_index("/x/y/frame_210378_3x.png") == 210378,
       "frame_index 不会把 3x 缩放标记当帧号（=210378）")
    ok(tp.frame_index("/x/y/noname.png") is None, "frame_index 无数字 -> None")


def _track_image(center=94, open_lo=None, open_hi=None, open_w=176):
    """合成"白路 + 蓝底"图：宽 w(y)=a*(y-v_vp)，可指定一段横向张开的行（十字口）。"""
    img = np.full((tp.TRACK_H, tp.TRACK_W), 40, np.uint8)
    for y in range(tp.TRACK_H):
        w = (tp.TRACK_W_A_DEFAULT * (y - tp.TRACK_W_VVP)) // 1000
        if (open_lo is not None) and (open_lo <= y <= open_hi):
            w = max(w, open_w)
        w = min(w, tp.TRACK_W * 2)          # 允许近处行超出画面（几何上本来就会）
        l = center - w // 2
        r = l + w
        img[y, max(0, l):min(tp.TRACK_W, r)] = 240
    return img


def test_cross_scan_quirk():
    """固件 bug 回归：cross_scan 在 complete 之前跑，锚点读到的 mid_fixed 恒 94。

    合成图：路面中心在线 x=110（不是 94），中间一段横向张开当十字口。
    固件行为（本移植照抄）：
        cross_x_entry == 94（不是真实中心 110）、cross_slope == 0、
        cross_type == STRAIGHT（斜入/偏移都判不出来）。
    """
    print("[6] cross_scan 固件 bug 回归（锚点读 status=94 的 mid_fixed）")
    img = _track_image(center=110, open_lo=45, open_hi=64, open_w=176)
    port = tp.TrackPort()
    fr = port.process(img)

    ok(fr.cross_gap_len >= tp.TRACK_CROSS_GAP_MIN,
       "十字口找到：gap_len=%d lo=%d hi=%d" % (fr.cross_gap_len, fr.cross_gap_lo,
                                               fr.cross_gap_hi))
    ok(fr.cross_entry_ok == 1, "入口锚点成立 entry_ok=1")
    ok(fr.cross_x_entry == tp.TRACK_W // 2 == 94,
       "锚点 x_entry=%d == 94（固件 bug 照抄，不是真实中心 %d）"
       % (fr.cross_x_entry, int(fr.mid[fr.cross_y_entry])))
    ok(fr.cross_slope == 0, "入口斜率 slope=%d == 0（固件 bug）" % fr.cross_slope)
    ok(fr.cross_type == tp.CROSS_TYPE_STRAIGHT,
       "type=%d == STRAIGHT（斜入判不出来，固件 bug）" % fr.cross_type)
    ok(int(fr.mid[fr.cross_y_entry]) > 100,
       "对照：真实 track_mid[%d]=%d 在 110 附近（证明锚点确实取错了）"
       % (fr.cross_y_entry, int(fr.mid[fr.cross_y_entry])))


def test_quiet_public_api():
    print("[7] 对外 API")
    white = _frames("data/20261127_白场七帧/*.pgm")
    if not white:
        print("  SKIP  没有白场帧")
        return
    img = tp.load_frame(white[0])
    tp.reset_default_port()
    a = tp.track_process(img)            # 模块级：内部默认实例
    b = tp.track_process(img)            # 第二帧：状态延续（不抛异常）
    ok(a.tick_ms == 0 and b.tick_ms == 20,
       "模块级 track_process 默认每帧 +20 ms（%d, %d）" % (a.tick_ms, b.tick_ms))
    fresh = tp.TrackPort().process(img)
    ok(a.dev == fresh.dev and a.open_rows == fresh.open_rows,
       "默认实例首帧 == 新建实例首帧（dev=%d open_rows=%d）" % (a.dev, a.open_rows))
    ok(tp.make_port() is not tp.make_port(), "make_port() 每次返回独立实例")


def main():
    print("=" * 78)
    print("track_port 自测（Python %s, numpy %s）" % (sys.version.split()[0], np.__version__))
    print("=" * 78)
    test_row_runs()
    test_otsu()
    test_real_frames()
    test_geom_scan()
    test_vid_scan_collect()
    test_cross_scan_quirk()
    test_quiet_public_api()
    print("=" * 78)
    print("全部通过：%d 条断言" % PASS[0])
    return 0


if __name__ == "__main__":
    sys.exit(main())

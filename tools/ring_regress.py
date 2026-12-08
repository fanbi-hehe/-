#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ring_regress.py -- 用 csim 引擎（编译一次）批量扫帧目录，报环岛状态机的落点。

背景：基础循迹 2026-12-08 夜间重构过（拟合/dev 实测/trend 看前方/D 项/LOST 保持），
环岛判据依赖 track_left/right/mid_fixed/open_rows 与 dev/trend 的量纲。
这个脚本拿"环岛完美那版（v5.32 13:07）"的现场帧，比较**新旧 track.c** 下
element_ref.c 的相位序列，确认移植后判据不漂。

用法：
  python tools/ring_regress.py --dirs "..\\frames\\*" [--ref v5.32-ring-best]
  python tools/ring_regress.py --dirs "..\\frames\\20261208_131*" --trace

选项：
  --ref TAG   先用 git worktree 把 TAG 那版代码取到临时目录，那一版也跑一遍做 A/B
  --csv DIR   逐帧 CSV 落到这个目录（每段一个文件）
"""
import argparse
import csv
import glob
import io
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)


def log(*a):
    print(*a)


def build_engine(proj):
    """复用 csim.py 的 build()（把 proj 临时换掉）。"""
    sys.path.insert(0, HERE)
    import csim
    old = csim.PROJ
    csim.PROJ = proj
    try:
        tmp = tempfile.mkdtemp(prefix="ringreg_")
        exe = csim.build(tmp)
    finally:
        csim.PROJ = old
    return exe, tmp


def run_engine(exe, tmp, files, out_csv):
    lst = os.path.join(tmp, "frames.lst")
    open(lst, "w", encoding="gbk").write("\n".join(os.path.abspath(f) for f in files))
    r = subprocess.run([exe, "@" + lst, out_csv], capture_output=True, text=True, encoding="utf-8",
                       errors="replace")
    if r.returncode != 0:
        raise SystemExit("csim 运行失败: " + r.stdout + r.stderr)
    for enc in ("gbk", "utf-8"):
        try:
            return list(csv.DictReader(open(out_csv, encoding=enc)))
        except UnicodeDecodeError:
            continue
    return []


def fno(name):
    m = re.findall(r"\d+", os.path.basename(name))
    return int(m[0]) if m else -1


def summarize(rows):
    """相位切换点 + 每相位帧数 + 元素层 base_scale 序列。"""
    seq = []
    prev = None
    for r in rows:
        v = int(r["ring_ph"])
        if v != prev:
            seq.append([v, fno(r["frame"]), 0])
            prev = v
    # 计每段长度
    for i in range(len(seq)):
        end = seq[i + 1][1] if i + 1 < len(seq) else (fno(rows[-1]["frame"]) + 1)
        seq[i][2] = end - seq[i][1]
    el = []
    pe = None
    for r in rows:
        k = (int(r["el_act"]), int(r["el_ty"]), int(r["el_base"]), int(r["el_hold"]))
        if k != pe:
            el.append([fno(r["frame"]), k])
            pe = k
    return seq, el


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dirs", action="append", required=True)
    ap.add_argument("--ref", help="git 引用（tag/commit），做 A/B")
    ap.add_argument("--ref-enable", action="store_true", dest="ref_enable",
                    help="在参考版 worktree 里把 ELEMENT_ENABLE / ELEMENT_REF_FUSE 打开")
    ap.add_argument("--csv", help="CSV 落盘目录")
    a = ap.parse_args()

    dirs = []
    for pat in a.dirs:
        dirs += sorted(d for d in glob.glob(pat) if os.path.isdir(d))
    if not dirs:
        raise SystemExit("没有匹配到目录")

    variants = [("HEAD", PROJ)]
    tmpdirs = []
    if a.ref:
        wt = tempfile.mkdtemp(prefix="ref_")
        subprocess.run(["git", "worktree", "add", "--detach", wt, a.ref],
                       cwd=PROJ, check=True, capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
        tmpdirs.append(wt)
        if a.ref_enable:
            # 参考版源码里 ELEMENT_ENABLE / ELEMENT_REF_FUSE 可能是 0（12-08 夜间被人关过），
            # 但"13:07 那版实车"是开着的 —— 只在 worktree 里打开，用来做真正的 A/B 基准。
            p = os.path.join(wt, "code", "element.h")
            t = io.open(p, "rb").read().decode("gbk")
            for mac in ("ELEMENT_ENABLE", "ELEMENT_REF_FUSE"):
                t = re.sub(r"(#define\s+" + mac + r"\s+)\(0\)", r"\1(1)", t, count=1)
            io.open(p, "wb").write(t.encode("gbk"))
            log("# 参考版已在 worktree 里打开 ELEMENT_ENABLE / ELEMENT_REF_FUSE")
        variants.append((a.ref, wt))

    engines = {}
    for name, proj in variants:
        exe, tmp = build_engine(proj)
        engines[name] = (exe, tmp)
        tmpdirs.append(tmp)

    try:
        for d in dirs:
            files = sorted(glob.glob(os.path.join(d, "*.pgm")))
            if not files:
                continue
            log("\n#### %s  (%d 帧)" % (os.path.basename(d), len(files)))
            for name in engines:
                exe, tmp = engines[name]
                out = os.path.join(a.csv or tmp, os.path.basename(d) + "_" + name + ".csv")
                rows = run_engine(exe, tmp, files, out)
                seq, el = summarize(rows)
                act = sum(1 for r in rows if int(r["ring_act"]))
                log("  [%s] 环岛相位: %s" % (name, " -> ".join(
                    "f%d:%d(%d)" % (s[1], s[0], s[2]) for s in seq[:10]) or "无"))
                log("  [%s] el(act,type,base,hold): %s" % (name,
                    "  ".join("f%d%s" % (e[0], e[1]) for e in el[:8])))
                log("  [%s] 环岛激活 %.1f%%" % (name, 100.0 * act / len(rows)))
    finally:
        for wt in tmpdirs:
            if wt and os.path.isdir(wt):
                if wt.startswith(tempfile.gettempdir()) and "_" in os.path.basename(wt):
                    subprocess.run(["git", "worktree", "remove", "--force", wt],
                                   cwd=PROJ, capture_output=True, text=True,
                                   encoding="utf-8", errors="replace")
                    shutil.rmtree(wt, ignore_errors=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())

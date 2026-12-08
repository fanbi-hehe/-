# -*- coding: utf-8 -*-
"""patch_docs_clean.py -- 记录这次清理 + 更新按键表"""

import io

CR = "\r\n"


def sub(t, old, new, tag):
    old = old.replace("\r\n", "\n").replace("\n", CR)
    new = new.replace("\r\n", "\n").replace("\n", CR)
    if new in t:
        print("  [skip] %s" % tag)
        return t
    if t.count(old) != 1:
        print("  [WARN] %s -> %d hits, skipped" % (tag, t.count(old)))
        return t
    print("  [ok]   %s" % tag)
    return t.replace(old, new)


# ------------------------------------------------------------- 调试文档
p = "docs/调试文档.md"
t = io.open(p, encoding="utf-8", newline="").read()

t = sub(t, "| `8` | 前馈表开关 | 需双轮标定 |\n", "", "2.2 remove 8")
t = sub(t, "| `9` | **曲率联动开关**（V5.9：一处接管限速 + 前瞻 + 前馈；见 §3.8） | — |\n", "", "2.2 remove 9")
t = sub(t, "| `!` | **曲率自适应前瞻开关**（三档 `S0`65 / `S1`56 / `S2`47 = 368/420/484 mm，直道看近、弯道看远；须 IDLE 才切） | — | 关 |\n", "", "2.3 remove !")
t = sub(t, "| `6` | **随速基准前瞻开关**（V5.8：基准行按 base 查表，目标提前量恒 ~1.0 s；与 `!` 同时开会以本项为准；须 IDLE 才切） | — | 关 |\n", "", "2.3 remove 6")

t = sub(t, "| `[` / `]` | 前瞻行 −2 / +2（**行号小 = 看得远**；实测距离表见 §3.6） | 2 | 59 |",
        "| `[` / `]` | 前瞻行 −2 / +2（**行号小 = 看得远**）。2026-12-08 起前瞻**只有这一条路**，`!`/`6` 已删除 | 2 | 59 |",
        "2.3 LA row")

t = sub(t, "| `{` / `}` | 超前时间 `T` −/+（ζ ≈ T·ω_n/2，实测 ω_n = 5.34 → T=0.25 约合 ζ=0.67） | 0.05 s | **0.25** |",
        "| `{` / `}` | 超前时间 `T` −/+（ζ ≈ T·ω_n/2，实测 ω_n = 5.34 → T=0.25 约合 ζ=0.67） | 0.05 s | **0.25** |\n"
        "| `&` | **中线拟合开关**（2026-12-08：整条线最小二乘二次拟合，代替两点 trend；关掉退回旧两点法，用于 A/B） | — | **开** |",
        "2.3 add &")

t = sub(t, "| `e` | 参数一览 + LA/auto/limit/dt/vision_us/max/backlog + `w_est`/`la_src` |",
        "| `e` | 参数一览 + LA/limit/dt/vision_us/max/backlog + `w_est`/`la_src` |", "2.4 e row")
io.open(p, "w", encoding="utf-8", newline="").write(t)
print("  调试文档 done")

# ------------------------------------------------------------- BASELINE
p = "docs/BASELINE.md"
t = io.open(p, encoding="utf-8", newline="").read()
for old, tag in [
    ("| 曲率联动（限速/前瞻/前馈同源） | `CTRL_SPEED_PLANNER_DEFAULT=0` | **保留为主力功能**（2026-12-01 定案）。默认仍为关，IDLE 按 `9` 打开；20 cm 机位实测效果好，28 cm 机位待复验 T/D |\n", "planner"),
    ("| 随速基准前瞻 | `CTRL_LA_SPEED_EN_DEFAULT=0` | 关（`6` 切） |\n", "speedLA"),
    ("| 轮速前馈 LUT | `CTRL_FF_LUT_DEFAULT=0` | 关（`8` 切） |\n", "fflut"),
    ("| 自动前瞻（曲率三档） | `CTRL_AUTO_LOOKAHEAD_DEFAULT=0` | 关（`!` 切） |\n", "autoLA"),
]:
    if old.replace("\r\n", "\n").replace("\n", CR) in t:
        t = t.replace(old.replace("\r\n", "\n").replace("\n", CR), "")
        print("  [ok] BASELINE remove %s" % tag)
    else:
        print("  [skip] BASELINE %s" % tag)

t = sub(t, "即：**不按任何键时，这台车跑的是 V5.4.6 的行为**。",
        "即：**不按任何键时，这台车跑的是 V5.4.6 的行为 + 2026-12-08 的阻尼/拟合/随速调度**。\n"
        "\n"
        "> **2026-12-08 删除**：`!` 曲率自适应前瞻、`6` 随速基准前瞻、`9` 曲率联动、`8` 轮速前馈 LUT。\n"
        "> 理由：这四套都在改「前瞻行」或「限速」，与随速调度（d2→base）功能重叠，而且历史上都动过前瞻\n"
        "> —— 用户已明确「改前瞻不太好」。删掉后**前瞻只有 `[`/`]` 一条路**，限速只有「随速调度 + 元素层」两条。",
        "BASELINE note")
io.open(p, "w", encoding="utf-8", newline="").write(t)
print("  BASELINE done")

# --------------------------------------------------------- 待修改清单
p = "docs/待修改清单.md"
t = io.open(p, encoding="utf-8", newline="").read()
head = "## 20261208 清理并行方案 + 中线整体拟合"
if head in t:
    print("  [skip] 待修改清单")
else:
    sect = CR.join([
        "",
        head,
        "",
        "### 为什么只清这么多（先看数据再决定要不要大重构）",
        "",
        "| 项 | 数字 | 结论 |",
        "| --- | --- | --- |",
        "| 总代码量 | 10 213 行（track 2890 / element_ref 1890 / control 1579 / cpu0 701 / link 690 / 其余） | — |",
        "| 真正没被引用的函数 | **2 个**（`core0_main`/`core1_main`，都是入口） | 没有“死代码”可清 |",
        "| 元素层 | 2580 行，被 `ELEMENT_ENABLE=0` 整层挡住 | **保留不动**，随时开 |",
        "| 元素层对 track.c 的依赖 | 12 个全局（`track_left/right/mid_*/half_width/open_rows/w_fit/threshold`） | **重写 track.c = 断元素层** → 不做 |",
        "| 互斥/并行的“同一件事” | 4 套改前瞻或改限速的方案，约 300 行 | **这才是多余的部分，已删** |",
        "",
        "所以：不做大重构（改了也换不来性能，还会把元素层一起打断）。做两件有数字支撑的事 ——",
        "**加阻尼**（上一节）和**用整条线拟合**（本节）。",
        "",
        "### 删掉的（2026-12-08）",
        "",
        "- [x] `!` 曲率自适应前瞻（三档 S0/S1/S2 + 滞回 + 确认）",
        "- [x] `6` 随速基准前瞻（`ctrl_la_speed_row`）",
        "- [x] `9` 曲率联动（`ctrl_link_cap_target/update`，改限速 + 改前瞻 + 改前馈）",
        "- [x] `8` 轮速前馈 LUT（`ctrl_feedforward` 查表）",
        "- [x] 连带的宏/原型/静态量/按键/`e` 回显 共 27 处，残余引用 0（`tools/_chk_gone.py` 全树扫）",
        "- 保留：`7` 扩展限速（base 24 需要）、`[`/`]` 手动前瞻、曲率前馈 `>`/`<`（`kc` 默认 0）",
        "",
        "### 新加的中线拟合（`&` 开关，默认开）",
        "",
        "- `track_fit_scan()`：前瞻行附近 `[la-20, la+28]` 里，**每一行真实中线**（双边实测/单边补线，", 
        "  外推行与元素层画的线不参与）都是一个观测，最小二乘二次拟合 `x(u)=c0+c1u+c2u²`，u=y−la。",
        "- 一次给出三个量，出自同一份数据：`dev=c0−W/2`、`trend=x(la)−x(la+30)`（与旧 trend 同量纲，", 
        "  **Kt/Kff 不用重调**）、`curv=2c2`（px/行²×1000）。",
        "- 质量门槛：`fit_rows>=10`、跨度 `>=16` 行、残差 `<=3.5 px`；任一不合格 → 这一帧退回旧两点法。",
        "  （拟合不能把“看不清”变成“看起来很顺”。）",
        "- 回报：`&` 打印 `fit/rows/rms/dev/trend/curv`；`v` 扫线表上游显示 `F=track_fit_ok`。",
        "- 未做：随速调度仍用三点二阶差分 `d2`（单位是 `~9500/R`），没有和 `curv` 建立标定关系，", 
        "  换了就是未标定的回归 —— 下一轮拿到 `ch10=curv_d2` 和 `&` 的 `curv` 同帧数据就能直接标。",
        "",
        "- [ ] 上车 A/B：同一条直道，`&` 开/关各跑一趟，看 `dev` 峰峰值和 `osc_loop_id` 的 `dec`。",
        "- [ ] 曲率前馈 `kc`：用下一轮的 `dev`（或拟合 `curv`）回归标定，估算 `kc ≈ 0.0045/px`。",
        "",
    ])
    io.open(p, "w", encoding="utf-8", newline="").write(t.rstrip("\n") + CR + sect)
    print("  [ok] 待修改清单")

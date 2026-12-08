import io

p = "code/track.c"
t = io.open(p, encoding="gbk", newline="").read()
old = "    track_debug_la_src = TRACK_MID_INVALID;     // V5.4.2: 每帧先清, 避免无效帧显示上一帧的旧来源"
new = old + "\r\n    track_fit_ok = 0;                          // 2026-12-08: 同上, 本帧没跑拟合就别留上一帧的状态"
assert t.count(old) == 1
io.open(p, "w", encoding="gbk", newline="").write(t.replace(old, new))
print("ok clear fit_ok")

p = "docs/调试文档.md"
t = io.open(p, encoding="utf-8", newline="").read()
old = "| `e` | 参数一览 + LA/limit/dt/vision_us/max/backlog + `w_est`/`la_src` |"
new = ("| `e` | 参数一览 + LA/limit/dt/vision_us/max/backlog + `w_est`/`la_src`；"
       "再两行：`D en=/T=/rate=/term=`（微分项）与 `FIT rows/rms`（拟合质量） |")
if t.count(old) == 1:
    t = t.replace(old, new)
drop = "| `e` | 上面那行之后多一行 `D en=/T=/rate=/term=`：微分项开关、超前时间、当前 dev 速率(px/s)、折算的 ratio 千分 |\n"
t = t.replace(drop, "")
io.open(p, "w", encoding="utf-8", newline="").write(t)
print("ok merge e row")

# 版本快照索引（archive/versions）

> 这里只放每个版本的 `code/ user/ docs/` 与工程文件；`libraries/` 全版本相同，
> 用仓库根目录的同名目录即可（已用 `git diff` 核对过无差异）。

| 目录 | EREF 版本串 | 元素层 | D 项 | 灵敏度 | 盲区保持 | 十字补线 | 环岛封顶 | 文件数 | 文件最新时间 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| snap_1957 | V5.32 | 1 | 有 | 95 | 有 | 1 | 0.24f | 14 | 2026-12-10 22:05 |
| znc2-1208-2303 | V5.32 | 1 | 有 | 无 | 无 | 无 | 0.20f | 80 | 2026-12-10 11:29 |
| znc2-1208-2305 | V5.32 | 1 | 有 | 无 | 无 | 无 | 0.20f | 80 | 2026-12-10 11:35 |
| znc2-1307-best | V5.32 | 1 | 无 | 无 | 无 | 无 | 无 | 26 | 2026-12-10 21:37 |
| znc2-clean-ring | V5.32 | 1 | 有 | 无 | 无 | 无 | 0.24f | 80 | 2026-12-10 20:07 |

## 各快照的来历

- `znc2-1208-2303` / `znc2-1208-2305`：12-08 夜间 23:03 / 23:05 的工作副本（环岛锁定前后的两版，用于对比）
- `znc2-1307-best`：12-08 **13:07 最好那次**的复原 = git tag `v5.32-ring-best` + `ELEMENT_ENABLE=1` + `CTRL_BASE_DEFAULT=18`
- `znc2-clean-ring`：12-10 `try/clean-ring-1208` 分支（认可版 c268971 + 只有环岛改动），用来隔离基础律变量
- `snap_1957`：12-10 19:53 构建，带**可烧录固件** `firmware_19_53build.elf/.hex` 与当次 osc/serial

## 完整工程怎么还原

```
copy /Y 主工程\libraries  ->  目标工程\libraries
copy /Y 主工程\.cproject .project .settings Lcf_Tasking_Tricore_Tc.lsl  ->  目标工程\
copy archive\versions\<版本>\code user  ->  目标工程\code user
```

（`znc2-1307-best` 目录本身就是完整可导入的工程，工程名 `znc2_1307_best`。）

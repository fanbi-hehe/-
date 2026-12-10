# 归档说明 · 2026-12-11

考核结束后的收尾归档：把**所有版本、所有数据**核对一遍，能进 git 的全进，进不了的做指纹清单。

仓库：`git@gitee.com:kuihao/znc2.git`，分支 `rework/element-v2`。

---

## 1. 目录结构

```
archive/
├── versions/              5 个版本快照（code/ user/ docs/ + 工程文件，不含 libraries）
│   ├── INDEX.md           索引：每个版本的版本串、开关、来历
│   ├── znc2-1307-best/    12-08 13:07「最好那次」的复原（可烧）
│   ├── znc2-1208-2303/    12-08 23:03 工作副本
│   ├── znc2-1208-2305/    12-08 23:05 工作副本
│   ├── znc2-clean-ring/   12-10 clean-ring 分支（认可版 + 只有环岛改动）
│   └── snap_1957/         12-10 19:53 构建，**带可烧固件** .elf/.hex + 当次 osc/serial
├── working-copies/        现场留下的 .v1925 / .v1953 工作副本（10 个文件）
├── videos/                每段采集一个 mp4（188x120 灰度，×3 放大 = 564x360）
│   ├── INDEX.tsv          段名 / 帧数 / 大小 / 转码耗时
│   └── SHA256SUMS         127 个视频的校验和
│                          H.264 / CRF 30 / 30 fps / 共 76.5 MB（原始 3.7 GB，约 1/49）
└── data/
    ├── logs_all_20261128-20261211.tar.gz   全部串口/示波器日志（142 log + 153 csv + 51 png）
    ├── out_all_20261211.tar.gz             全部分析中间产物（报告、图、脚本输出）
    ├── MANIFEST_frames.tsv.gz              frames 逐文件指纹（路径/字节/sha256）
    └── SHA256SUMS                          上面三个包的校验和
```

`libraries/` 全版本完全相同（`git diff tag..HEAD -- libraries` 为空），不重复归档；
还原方法见 §4。

---

## 2. 核对结果

| 项 | 方法 | 结果 |
| --- | --- | --- |
| `archive/versions/znc2-1307-best` | 与 tag `v5.32-ring-best` 逐 blob `git hash-object` 比对 | 21 个文件：**19 个完全一致**，2 个各差 1 行（`ELEMENT_ENABLE 0→1`、`CTRL_BASE_DEFAULT 14→18`，为复原 13:07 当时状态） |
| 各版本之间 | 读 `element_ref.h` 版本串 + 关键宏，出 `versions/INDEX.md` | 见索引表 |
| 数据包 | `sha256sum -c SHA256SUMS` | 见下 |
| frames 原图 | 逐文件 sha256（17 万帧 / 3.7 GB） | `MANIFEST_frames.tsv.gz` |
| 远端 tag | `git ls-remote --tags origin` | 与本机 35 个 tag 一致 |

数据包校验和：

```
1e7e96967b860e211ea9a66d31397e65b4ae62979aec5d5166ff775f57afd165  logs_all_20261128-20261211.tar.gz
e5d629c07776efeb91327c8938158992bad032c2f20315fbb2c1d016abeaa12f  out_all_20261211.tar.gz
```

---

## 3. 没进 git 的东西（以及为什么）

| 东西 | 大小 | 位置 | 原因 |
| --- | --- | --- | --- |
| `frames/` 原始逐帧图（17 万张 PGM/PNG） | **3.7 GB** | `C:\car\archive-20261211\frames\` | 超过 Gitee 单仓 500 MB 上限；已**全部转成 mp4 放进 `archive/videos/`**，逐文件 sha256 清单在 `archive/data/MANIFEST_frames.tsv.gz` |
| 各版本完整工程副本（含 `libraries/`） | 32~370 MB | `C:\car\reworkelement-v2\znc2-*` | 与主工程 libraries 100% 相同，重复归档无意义 |
| `Debug/` 编译产物 | ~72 MB | 主工程 | `.gitignore` 排除，可重新 Build |

> 需要 frames 原图的话，把它压缩后放网盘，或改用 Git LFS 单开一个数据仓库；
> 清单在 `archive/data/MANIFEST_frames.tsv.gz`，可用它核对任何一份拷贝是否完整。

---

## 4. 还原任意一个版本

前提：仓库根目录已 checkout。

```powershell
# 以 znc2-1307-best 为例
$v = 'znc2-1307-best'
$dst = "C:\car\restore-$v"
robocopy libraries            "$dst\libraries"  /E
robocopy .                    "$dst"            .cproject .project .settings Lcf_Tasking_Tricore_Tc.lsl
robocopy "archive\versions\$v" "$dst"           /E
# 然后用 ADS 导入 $dst，Debug Build
```

`archive/versions/snap_1957` 里有 `firmware_19_53build.elf/.hex`，不改代码可以直接烧。

---

## 5. 校验数据包

```powershell
cd archive\data
sha256sum -c SHA256SUMS          # 或： Get-FileHash *.tar.gz -Algorithm SHA256
tar -tzf logs_all_20261128-20261211.tar.gz | head
```

核对 frames 拷贝是否完整（对任意一份 frames 目录）：

```powershell
python -c "import hashlib,io,sys,os; ..."   # 见 archive/data/MANIFEST_frames.tsv.gz 的口径：path<TAB>bytes<TAB>sha256
```

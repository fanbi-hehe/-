# -*- coding: utf-8 -*-
"""为 archive/versions 下每个快照生成身份索引。"""
import io
import os
import re
import datetime

BASE = r'C:\car\reworkelement-v2\znc2-20261202\archive\versions'

def rd(p):
    try:
        return io.open(p, encoding='gbk', errors='replace').read()
    except OSError:
        return ''

def first(pattern, text, default='-'):
    m = re.search(pattern, text)
    return m.group(1).strip() if m else default

def newdef(pat, text, default='-'):
    m = re.search(r'#define\s+' + pat + r'\s+\(?\s*([0-9xA-Fa-f.]+)', text)
    return m.group(1) if m else default

rows = []
for name in sorted(os.listdir(BASE)):
    d = os.path.join(BASE, name)
    if not os.path.isdir(d):
        continue
    eh = rd(os.path.join(d, 'code', 'element_ref.h'))
    ch = rd(os.path.join(d, 'code', 'control.h'))
    th = rd(os.path.join(d, 'code', 'track.h'))
    hh = rd(os.path.join(d, 'code', 'element.h'))
    ver = first(r'EREF_VERSION_STR\s+"([^"]+)"', eh)
    d_rate = '有' if 'CTRL_DEV_RATE_ENABLE' in ch else '无'
    sens = newdef('CTRL_STEER_SENS_DEFAULT', ch, '无')
    blind = '有' if 'TRACK_BLIND_HOLD_EN' in th else '无'
    fill = newdef('TRACK_CROSS_FILL_EN', th, '无')
    ringcap = newdef('CTRL_RING_TURN_CAP', ch, '无')
    elem = newdef('ELEMENT_ENABLE', hh, '?')
    nfiles = 0
    latest = 0
    for root, _, files in os.walk(d):
        for fn in files:
            nfiles += 1
            latest = max(latest, os.path.getmtime(os.path.join(root, fn)))
    ts = datetime.datetime.fromtimestamp(latest).strftime('%Y-%m-%d %H:%M') if latest else '-'
    rows.append((name, ver, elem, d_rate, sens, blind, fill, ringcap, nfiles, ts))

lines = []
lines.append('# 版本快照索引（archive/versions）\n')
lines.append('> 这里只放每个版本的 `code/ user/ docs/` 与工程文件；`libraries/` 全版本相同，')
lines.append('> 用仓库根目录的同名目录即可（已用 `git diff` 核对过无差异）。\n')
lines.append('| 目录 | EREF 版本串 | 元素层 | D 项 | 灵敏度 | 盲区保持 | 十字补线 | 环岛封顶 | 文件数 | 文件最新时间 |')
lines.append('| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |')
for r in rows:
    lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %d | %s |' % r)

lines.append('')
lines.append('## 各快照的来历\n')
lines.append('- `znc2-1208-2303` / `znc2-1208-2305`：12-08 夜间 23:03 / 23:05 的工作副本（环岛锁定前后的两版，用于对比）')
lines.append('- `znc2-1307-best`：12-08 **13:07 最好那次**的复原 = git tag `v5.32-ring-best` + `ELEMENT_ENABLE=1` + `CTRL_BASE_DEFAULT=18`')
lines.append('- `znc2-clean-ring`：12-10 `try/clean-ring-1208` 分支（认可版 c268971 + 只有环岛改动），用来隔离基础律变量')
lines.append('- `snap_1957`：12-10 19:53 构建，带**可烧录固件** `firmware_19_53build.elf/.hex` 与当次 osc/serial')
lines.append('')
lines.append('## 完整工程怎么还原\n')
lines.append('```')
lines.append('copy /Y 主工程\\libraries  ->  目标工程\\libraries')
lines.append('copy /Y 主工程\\.cproject .project .settings Lcf_Tasking_Tricore_Tc.lsl  ->  目标工程\\')
lines.append('copy archive\\versions\\<版本>\\code user  ->  目标工程\\code user')
lines.append('```')
lines.append('')
lines.append('（`znc2-1307-best` 目录本身就是完整可导入的工程，工程名 `znc2_1307_best`。）')

io.open(os.path.join(BASE, 'INDEX.md'), 'w', encoding='utf-8', newline='\n').write('\n'.join(lines) + '\n')
print('ok rows=%d' % len(rows))

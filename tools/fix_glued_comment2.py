# -*- coding: utf-8 -*-
"""fix_glued_comment2.py -- 用位置判断, 不靠字面匹配.

凡是同一行里 `//` 出现在 `/*` 之前, 就在 `/*` 前插入换行.
"""
import io

P = r'code\track.h'
s = io.open(P, 'r', encoding='gbk', newline='').read()

n = 0
while True:
    i = s.find('/* 2026-12-10')
    if i < 0:
        break
    line_start = s.rfind('\r\n', 0, i)
    if line_start < 0:
        line_start = 0
    cmt = s.rfind('//', line_start, i)
    if cmt < 0:
        # 这一处没问题, 找下一处
        nxt = s.find('/* 2026-12-10', i + 1)
        if nxt < 0:
            break
        # 用占位避免死循环: 直接改 s 里不可行, 简单打标记
        if nxt == i:
            break
        # 临时替换已经看过的位置
        s = s[:i] + '/* 2026-12-10'[0:0] + s[i:]
        # 直接跳到下一处: 用另一次搜索
        j = s.find('/* 2026-12-10', i + 1)
        if j == i:
            break
        # 这里无法简单循环, 交给下面的集合处理
        break
    s = s[:i] + '\r\n' + s[i:]
    n += 1

# 上面循环只处理第一处, 再补一遍全量扫描
lines = s.split('\r\n')
out = []
for ln in lines:
    p = ln.find('//')
    q = ln.find('/*', p) if p >= 0 else -1
    if p >= 0 and q > p:
        out.append(ln[:q])
        out.append(ln[q:])
        n += 1
    else:
        out.append(ln)

io.open(P, 'w', encoding='gbk', newline='').write('\r\n'.join(out))
print('断开 %d 处 // + /* 粘连' % n)

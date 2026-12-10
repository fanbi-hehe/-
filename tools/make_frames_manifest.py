# -*- coding: utf-8 -*-
"""生成 frames 全量指纹清单（路径、字节、sha256），用于归档核对。"""
import hashlib
import io
import os
import sys
import time

ROOT = r'C:\car\reworkelement-v2\frames'
OUT = r'C:\car\archive-20261211\frames\MANIFEST_frames.tsv'

t0 = time.time()
n = 0
total = 0
with io.open(OUT, 'w', encoding='utf-8', newline='\n') as f:
    f.write('# path\tbytes\tsha256\n')
    for dirpath, dirnames, filenames in os.walk(ROOT):
        dirnames.sort()
        for fn in sorted(filenames):
            p = os.path.join(dirpath, fn)
            try:
                h = hashlib.sha256()
                size = 0
                with open(p, 'rb') as g:
                    while True:
                        b = g.read(1 << 20)
                        if not b:
                            break
                        size += len(b)
                        h.update(b)
                f.write('%s\t%d\t%s\n' % (os.path.relpath(p, ROOT).replace('\\', '/'), size, h.hexdigest()))
                n += 1
                total += size
            except OSError as e:
                f.write('%s\t0\tERR:%s\n' % (os.path.relpath(p, ROOT).replace('\\', '/'), e))
print('files=%d bytes=%d MB=%.1f elapsed=%.1fs' % (n, total, total / 1048576.0, time.time() - t0))

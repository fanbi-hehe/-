# -*- coding: utf-8 -*-
"""把 frames/<段>/*.pgm 合成 mp4（ffmpeg 优先），并写视频索引。

用法:
    python make_videos.py --ffmpeg <ffmpeg.exe> [--only <段名>] [--crf 26] [--scale 4] [--fps 50]
"""
import argparse
import io
import os
import subprocess
import sys
import time

FRAMES = r'C:\car\reworkelement-v2\frames'
OUTDIR = r'C:\car\reworkelement-v2\znc2-20261202\archive\videos'


def seg_files(d):
    fs = [f for f in os.listdir(d) if f.lower().endswith('.pgm')]
    fs.sort()
    return [os.path.join(d, f) for f in fs]


def concat_list(paths, dst):
    with io.open(dst, 'w', encoding='utf-8', newline='\n') as f:
        for p in paths:
            f.write("file '%s'\n" % p.replace('\\', '/').replace("'", "'\\''"))
    return dst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ffmpeg', required=True)
    ap.add_argument('--only', default=None)
    ap.add_argument('--crf', type=int, default=26)
    ap.add_argument('--scale', type=int, default=4)
    ap.add_argument('--fps', type=int, default=50)
    ap.add_argument('--min-frames', type=int, default=60)
    ap.add_argument('--max-mb', type=float, default=95.0)
    args = ap.parse_args()

    os.makedirs(OUTDIR, exist_ok=True)
    segs = sorted(os.listdir(FRAMES))
    if args.only:
        segs = [s for s in segs if s == args.only]

    tmp = os.path.join(OUTDIR, '_list.txt')
    rows = []
    total_mb = 0.0
    for s in segs:
        d = os.path.join(FRAMES, s)
        if not os.path.isdir(d):
            continue
        files = seg_files(d)
        if len(files) < args.min_frames:
            continue
        mp4 = os.path.join(OUTDIR, s + '.mp4')
        if os.path.exists(mp4) and os.path.getsize(mp4) > 0:
            mb = os.path.getsize(mp4) / 1048576.0
            rows.append((s, len(files), mb, 'skip'))
            total_mb += mb
            continue
        concat_list(files, tmp)
        vf = 'scale=iw*%d:ih*%d:flags=neighbor' % (args.scale, args.scale)
        cmd = [args.ffmpeg, '-y', '-hide_banner', '-loglevel', 'error',
               '-f', 'concat', '-safe', '0', '-r', str(args.fps), '-i', tmp,
               '-vf', vf, '-c:v', 'libx264', '-preset', 'veryfast',
               '-crf', str(args.crf), '-pix_fmt', 'yuv420p',
               '-movflags', '+faststart', mp4]
        t0 = time.time()
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if r.returncode != 0:
            print('FAIL %s: %s' % (s, r.stderr.decode('utf-8', 'replace')[-300:]))
            continue
        mb = os.path.getsize(mp4) / 1048576.0
        total_mb += mb
        rows.append((s, len(files), mb, '%.1fs' % (time.time() - t0)))
        print('%-28s %6d frames -> %6.2f MB  (%.1fs)  total %.1f MB' %
              (s, len(files), mb, time.time() - t0, total_mb), flush=True)
        if total_mb > args.max_mb:
            print('reach --max-mb %.1f, stop' % args.max_mb)
            break

    idx = os.path.join(OUTDIR, 'INDEX.tsv')
    with io.open(idx, 'w', encoding='utf-8', newline='\n') as f:
        f.write('# segment\tframes\tmb\telapsed\n')
        for r in rows:
            f.write('%s\t%d\t%.3f\t%s\n' % r)
    print('segments=%d total=%.1f MB' % (len(rows), total_mb))


if __name__ == '__main__':
    main()

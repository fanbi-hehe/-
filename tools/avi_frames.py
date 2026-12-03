#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""avi_frames.py -- pull frames out of a Seekfree Assistant MJPEG AVI.

The Assistant saves its camera widget as MJPEG-in-AVI (RIFF).  There is no
ffmpeg on this machine, so this walks the RIFF chunks and decodes each '00dc'
payload with Pillow, then writes 8-bit PGM that the rest of the toolchain
(replay_track / fit_a / cam_align) already understands.

Usage:
    python tools/avi_frames.py video.avi --out data/20261203_xxx --every 25
    python tools/avi_frames.py video.avi --list          # just header info
"""
import argparse
import io
import os
import struct
import sys

from PIL import Image


def walk(data):
    """Yield (fcc, payload) for the top-level chunks and the movi LIST."""
    if data[0:4] != b"RIFF" or data[8:12] != b"AVI ":
        raise SystemExit("not a RIFF/AVI file")
    end = min(len(data), 8 + struct.unpack("<I", data[4:8])[0])
    i = 12
    while i + 8 <= end:
        fcc = data[i:i + 4]
        size = struct.unpack("<I", data[i + 4:i + 8])[0]
        body = i + 8
        if fcc == b"LIST":
            yield fcc, data[body + 4:body + size], data[body:body + 4]
        else:
            yield fcc, data[body:body + size], None
        i = body + size + (size & 1)


def iter_frames(data):
    for fcc, payload, kind in walk(data):
        if fcc != b"LIST" or kind != b"movi":
            continue
        j = 0
        while j + 8 <= len(payload):
            cfcc = payload[j:j + 4]
            csize = struct.unpack("<I", payload[j + 4:j + 8])[0]
            chunk = payload[j + 8:j + 8 + csize]
            if cfcc in (b"00dc", b"00db") and chunk[0:2] == b"\xff\xd8":
                yield chunk
            j += 8 + csize + (csize & 1)


def header(data):
    for fcc, payload, kind in walk(data):
        if fcc == b"LIST" and kind == b"hdrl":
            avih = payload.find(b"avih")
            if avih >= 0:
                d = payload[avih + 8:avih + 8 + 56]
                us, _, flags, total, _, streams = struct.unpack("<IIIIII", d[0:24])
                w, h = struct.unpack("<II", d[32:40])
                return {"fps": 1e6 / us if us else 0, "frames": total, "w": w, "h": h}
    return {}


def to_pgm(jpeg, expect=(188, 120)):
    im = Image.open(io.BytesIO(jpeg)).convert("L")
    if expect and im.size != expect:
        im = im.resize(expect, Image.BILINEAR)   # widget may scale; keep 1:1 rows
    buf = bytearray()
    buf += b"P5\n%d %d\n255\n" % (im.width, im.height)
    buf += im.tobytes()
    return bytes(buf), im


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("avi")
    ap.add_argument("--out", help="output directory for PGMs")
    ap.add_argument("--every", type=int, default=25, help="keep every Nth frame")
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()

    data = open(a.avi, "rb").read()
    info = header(data)
    print("header:", info)
    if a.list:
        return 0

    frames = list(iter_frames(data))
    print(f"decoded {len(frames)} jpeg frames")
    if not frames:
        return 1
    if not a.out:
        print("give --out to write PGMs")
        return 0

    os.makedirs(a.out, exist_ok=True)
    kept = 0
    for idx in range(0, len(frames), max(1, a.every)):
        pgm, im = to_pgm(frames[idx])
        path = os.path.join(a.out, "v%04d.pgm" % idx)
        open(path, "wb").write(pgm)
        kept += 1
    print(f"wrote {kept} PGMs to {a.out} ({im.width}x{im.height})")
    return 0


if __name__ == "__main__":
    sys.exit(main())

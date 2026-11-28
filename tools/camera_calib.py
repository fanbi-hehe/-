#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MT9V03X (188x120) camera calibration helper.

Three ways to get numbers out of the image:

  rect    A planar rectangle of known size (here: a phone body) seen from an
          arbitrary pose in one frame.  Uses the single-view homography method
          (Zhang 2000, one homography + known aspect ratio + principal point at
          the image centre) to solve the focal length in pixels.
          Needs no distance measurement, but is sensitive to corner error.

  dist    The rectangle is placed fronto-parallel at a measured distance D.
          f = (pixel size / real size) * D.  Most reliable, 5 minutes of work.

  ground  The rectangle lies flat on the floor at several measured distances.
          Fits camera height h, pitch angle and f from the row the object
          touches, i.e. the row -> ground-distance map the car actually needs.

All lengths in millimetres unless stated otherwise.

Accuracy seen on 188x120 frames
  dist    ~1 %   sub-pixel gradient edges; needs the whole target in frame and
                 fronto-parallel at a tape-measured distance.
  rect    5-8 %  and biased low on small blurry blobs (blur rounds the corners,
                 the fitted quad comes out short).  Also needs a tilted pose:
                 a fronto-parallel rectangle does not constrain f at all.
  ground  set by the row readings, typically a few mm at 300-600 mm.

Usage
  python tools/camera_calib.py rect  --frames frames/*.pgm --w 160.26 --h 74.95
  python tools/camera_calib.py dist  --frame frames/x.pgm --w 160.26 --d 500
  python tools/camera_calib.py ground --pairs 300:96,500:80,800:66 --height 120
"""

import argparse
import math
import os
import sys

import numpy as np

try:
    from PIL import Image, ImageDraw
    HAVE_PIL = True
except Exception:  # pragma: no cover
    HAVE_PIL = False


# --------------------------------------------------------------------------
# image io
# --------------------------------------------------------------------------
def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    if not data.startswith(b'P5'):
        raise ValueError('not a binary PGM: %s' % path)
    fields, pos = [], 2
    while len(fields) < 3:
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        fields.append(int(data[start:pos]))
    pos += 1
    w, h, _maxval = fields
    img = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos)
    return img.reshape(h, w).copy()


def blur3(img):
    """3x3 binomial blur, edges replicated."""
    p = np.pad(img.astype(np.float32), 1, mode='edge')
    k = np.array([[1, 2, 1], [2, 4, 2], [1, 2, 1]], dtype=np.float32) / 16.0
    out = np.zeros_like(p[1:-1, 1:-1])
    for dy in range(3):
        for dx in range(3):
            out += k[dy, dx] * p[dy:dy + img.shape[0], dx:dx + img.shape[1]]
    return out


# --------------------------------------------------------------------------
# segmentation
# --------------------------------------------------------------------------
def otsu(img):
    hist = np.bincount(img.astype(np.uint8).ravel(), minlength=256).astype(np.float64)
    total = hist.sum()
    omega = np.cumsum(hist) / total
    mu = np.cumsum(hist * np.arange(256)) / total
    mu_t = mu[-1]
    denom = omega * (1.0 - omega)
    denom[denom <= 0] = 1e-12
    sigma = (mu_t * omega - mu) ** 2 / denom
    return int(np.argmax(sigma))


def largest_component(mask):
    """Iterative flood fill, returns bool mask of the biggest 4-connected blob."""
    h, w = mask.shape
    seen = np.zeros_like(mask)
    best = None
    best_n = 0
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys, xs):
        if seen[y0, x0]:
            continue
        stack = [(y0, x0)]
        seen[y0, x0] = True
        comp = []
        while stack:
            y, x = stack.pop()
            comp.append((y, x))
            for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(comp) > best_n:
            best_n = len(comp)
            best = comp
    out = np.zeros_like(mask)
    if best:
        for y, x in best:
            out[y, x] = True
    return out


def boundary_points(mask):
    p = np.pad(mask, 1, mode='constant', constant_values=False)
    core = p[1:-1, 1:-1]
    neigh = (p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:])
    b = core & ~neigh
    ys, xs = np.nonzero(b)
    return np.stack([xs, ys], axis=1).astype(np.float64)  # (x, y)


def convex_hull(pts):
    pts = sorted(set(map(tuple, pts)))
    if len(pts) < 3:
        return np.array(pts, dtype=np.float64)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], dtype=np.float64)


def quad_area(q):
    x, y = q[:, 0], q[:, 1]
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def best_quad(hull):
    """Max-area quadrilateral inscribed in the convex hull (brute force, small n)."""
    n = len(hull)
    if n < 4:
        return hull if n else None
    step = max(1, int(math.ceil(n / 20.0)))
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    sub = hull[idx]
    m = len(sub)
    best, best_a = None, -1.0
    for a in range(m):
        for b in range(a + 1, m):
            for c in range(b + 1, m):
                for d in range(c + 1, m):
                    q = np.array([sub[a], sub[b], sub[c], sub[d]])
                    ar = quad_area(q)
                    if ar > best_a:
                        best_a, best = ar, q
    return best


def order_quad(q):
    """CCW order around the centroid."""
    c = q.mean(axis=0)
    ang = np.arctan2(q[:, 1] - c[1], q[:, 0] - c[0])
    return q[np.argsort(ang)]


# --------------------------------------------------------------------------
# geometry
# --------------------------------------------------------------------------
def homography(src, dst):
    """Exact H with dst ~ H @ src for 4 correspondences (numpy SVD)."""
    A = []
    for (x, y), (u, v) in zip(src, dst):
        A.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        A.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.array(A, dtype=np.float64))
    return vt[-1].reshape(3, 3)


def focal_from_h(H, pp):
    """Zhang single-view: two constraints on the image of the absolute conic."""
    T = np.array([[1, 0, -pp[0]], [0, 1, -pp[1]], [0, 0, 1]], dtype=np.float64)
    Hn = T @ H
    Hn = Hn / np.linalg.norm(Hn[:, 0])
    h1, h2 = Hn[:, 0], Hn[:, 1]

    out = {}
    num = -(h1[0] * h2[0] + h1[1] * h2[1])
    den = h1[2] * h2[2]
    out['orth'] = math.sqrt(num / den) if num / den > 0 else float('nan')

    num2 = -((h1[0] ** 2 + h1[1] ** 2) - (h2[0] ** 2 + h2[1] ** 2))
    den2 = h1[2] ** 2 - h2[2] ** 2
    out['norm'] = math.sqrt(num2 / den2) if num2 / den2 > 0 else float('nan')
    return out


def pose_from_h(H, f):
    K = np.array([[f, 0, 188 / 2.0], [0, f, 120 / 2.0], [0, 0, 1]], dtype=np.float64)
    # principal point offset already removed by caller if needed; keep simple
    A = np.linalg.inv(K) @ H
    lam = 1.0 / np.linalg.norm(A[:, 0])
    r1 = A[:, 0] * lam
    r2 = A[:, 1] * lam
    t = A[:, 2] * lam
    r3 = np.cross(r1, r2)
    R = np.stack([r1, r2, r3], axis=1)
    u, _, vt = np.linalg.svd(R)
    R = u @ vt
    return R, t


def fov_deg(f, w=188.0, h=120.0):
    hf = 2.0 * math.degrees(math.atan(w / (2.0 * f)))
    vf = 2.0 * math.degrees(math.atan(h / (2.0 * f)))
    df = 2.0 * math.degrees(math.atan(math.hypot(w, h) / (2.0 * f)))
    return hf, vf, df


def model_quad(long_mm, short_mm, order):
    """Build the metric rectangle matching the ordered image quad."""
    e01 = np.linalg.norm(order[1] - order[0])
    e12 = np.linalg.norm(order[2] - order[1])
    if e01 >= e12:
        L, S = long_mm, short_mm
        return np.array([[0, 0], [L, 0], [L, S], [0, S]], dtype=np.float64)
    L, S = long_mm, short_mm
    return np.array([[0, 0], [S, 0], [S, L], [0, L]], dtype=np.float64)


def _parab_offset(gm1, g0, gp1):
    """Sub-pixel offset of a gradient extremum, g0 being the peak sample."""
    den = gm1 - 2.0 * g0 + gp1
    if abs(den) < 1e-9:
        return 0.0
    return float(0.5 * (gm1 - gp1) / den)


def subpixel_extent(img, bbox):
    """Measure the blob's outer extent with 50% style sub-pixel gradient peaks.

    A plain threshold cross-section is biased inward by ~1-2 px on every side of
    a blurred edge, which is 5-10 % of a small target.  The gradient peak of a
    blurred step sits on the true edge, so this stays unbiased.
    """
    x0, x1, y0, y1 = bbox
    sm = blur3(img)
    gx = np.zeros_like(sm)
    gy = np.zeros_like(sm)
    gx[:, 1:-1] = (sm[:, 2:] - sm[:, :-2]) * 0.5
    gy[1:-1, :] = (sm[2:, :] - sm[:-2, :]) * 0.5

    def peaks(prof_axis, fixed_vals, win_lo, win_hi, sign):
        vals = []
        for fv in fixed_vals:
            seg = prof_axis(fv)
            lo = max(1, win_lo)
            hi = min(len(seg) - 2, win_hi)
            if hi - lo < 3:
                continue
            sub = sign * seg[lo:hi + 1]
            i = int(np.argmax(sub)) + lo
            if i <= 1 or i >= len(seg) - 2:
                continue
            d = _parab_offset(sign * seg[i - 1], sign * seg[i], sign * seg[i + 1])
            vals.append(i + d)
        return vals

    h = y1 - y0
    w = x1 - x0
    rows = [y for y in range(y0 + h // 3, y1 - h // 3 + 1)]
    cols = [x for x in range(x0 + w // 3, x1 - w // 3 + 1)]
    left = peaks(lambda y: gx[y, :], rows, x0 - 4, x0 + 5, -1.0)
    right = peaks(lambda y: gx[y, :], rows, x1 - 5, x1 + 5, +1.0)
    top = peaks(lambda x: gy[:, x], cols, y0 - 4, y0 + 5, -1.0)
    bot = peaks(lambda x: gy[:, x], cols, y1 - 5, y1 + 5, +1.0)
    if not (left and right and top and bot):
        return None
    l = float(np.median(left))
    r = float(np.median(right))
    t = float(np.median(top))
    b = float(np.median(bot))
    return r - l, b - t, (l + r) / 2.0, (t + b) / 2.0


# --------------------------------------------------------------------------
# per-frame solve
# --------------------------------------------------------------------------
def solve_frame(img, long_mm, short_mm, thresh=None):
    sm = blur3(img)
    if thresh is None:
        thresh = min(otsu(sm.astype(np.uint8)), 170)
    mask = sm < thresh
    clipped = bool(mask[0, :].any() or mask[-1, :].any() or
                   mask[:, 0].any() or mask[:, -1].any())
    mask[:3, :] = False          # kill the vignette border, it dominates otherwise
    mask[-3:, :] = False
    mask[:, :3] = False
    mask[:, -3:] = False
    comp = largest_component(mask)
    area = int(comp.sum())
    if area < 80:
        return None
    hull = convex_hull(boundary_points(comp))
    ys, xs = np.nonzero(comp)
    bbox = (int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max()))
    q = best_quad(hull)
    if q is None or len(q) < 4:
        return None
    q = order_quad(q)
    model = model_quad(long_mm, short_mm, q)
    pp = (188 / 2.0, 120 / 2.0)
    H = homography(model, q)
    fs = focal_from_h(H, pp)

    # corner noise -> f uncertainty (bootstrap)
    rng = np.random.default_rng(7)
    samples = []
    for _ in range(160):
        qq = q + rng.normal(0.0, 0.7, q.shape)
        mm = model_quad(long_mm, short_mm, order_quad(qq))
        Hn = homography(mm, qq)
        ff = focal_from_h(Hn, pp)
        vals = [v for v in ff.values() if np.isfinite(v)]
        if vals:
            samples.append(float(np.mean(vals)))
    samples = np.array(samples)
    return {
        'area': area,
        'clipped': clipped,
        'bbox': bbox,
        'thresh': thresh,
        'quad': q,
        'f_orth': fs['orth'],
        'f_norm': fs['norm'],
        'f_boot': float(np.median(samples)) if len(samples) else float('nan'),
        'f_std': float(np.std(samples)) if len(samples) else float('nan'),
        'long_px': float(max(np.linalg.norm(q[1] - q[0]), np.linalg.norm(q[2] - q[1]))),
        'short_px': float(min(np.linalg.norm(q[1] - q[0]), np.linalg.norm(q[2] - q[1]))),
    }


def annotate(img, quad, out_path, text):
    if not HAVE_PIL:
        return
    rgb = np.stack([img] * 3, axis=-1).astype(np.uint8)
    im = Image.fromarray(rgb).resize((188 * 4, 120 * 4), Image.NEAREST)
    d = ImageDraw.Draw(im)
    pts = [(float(x) * 4, float(y) * 4) for x, y in quad]
    for i in range(4):
        d.line([pts[i], pts[(i + 1) % 4]], fill=(255, 64, 64), width=2)
        d.ellipse([pts[i][0] - 3, pts[i][1] - 3, pts[i][0] + 3, pts[i][1] + 3],
                  fill=(255, 0, 0))
    d.text((6, 6), text, fill=(255, 255, 0))
    im.save(out_path)


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['rect', 'dist', 'ground'])
    ap.add_argument('--frames', nargs='+', default=[])
    ap.add_argument('--frame', default=None)
    ap.add_argument('--w', type=float, default=160.26, help='long side mm')
    ap.add_argument('--h', type=float, default=74.95, help='short side mm')
    ap.add_argument('--d', type=float, default=None, help='distance mm (dist mode)')
    ap.add_argument('--thresh', type=int, default=None)
    ap.add_argument('--outdir', default='frames/calib')
    ap.add_argument('--pairs', default='', help='row:dist_mm,...  (ground mode)')
    ap.add_argument('--height', type=float, default=None, help='camera height mm')
    ap.add_argument('--f', type=float, default=None, help='fix focal length px')
    ap.add_argument('--fov', type=float, default=None,
                    help='diagonal field of view in degrees, derives f')
    a = ap.parse_args(argv)

    if a.mode == 'ground':
        if a.fov and not a.f:
            a.f = math.hypot(188.0, 120.0) / 2.0 / math.tan(math.radians(a.fov / 2.0))
            print('f from %.0f deg diagonal FOV : %.1f px' % (a.fov, a.f))
        return ground(a)

    files = a.frames or ([a.frame] if a.frame else [])
    if not files:
        ap.error('need --frames or --frame')

    if a.mode == 'dist':
        if a.d is None:
            ap.error('dist mode needs --d (measured distance in mm)')
        img = read_pgm(files[0])
        r = solve_frame(img, a.w, a.h, a.thresh)
        if r is None:
            print('no usable dark blob found')
            return 1
        ext = subpixel_extent(img, r['bbox'])
        if ext is None:
            print('sub-pixel edges failed, falling back to threshold extents')
            ext = (r['long_px'], r['short_px'], 0, 0)
        w_px, h_px, _, _ = ext
        long_px = max(w_px, h_px)
        short_px = min(w_px, h_px)
        f_mm = long_px * a.d / a.w
        f2 = short_px * a.d / a.h
        print('frame      : %s' % os.path.basename(files[0]))
        print('blob area  : %d px   bbox %s%s' %
              (r['area'], r['bbox'], '  CLIPPED' if r['clipped'] else ''))
        print('long  side : %.2f px  -> %.6f px/mm' % (long_px, long_px / a.w))
        print('short side : %.2f px  -> %.6f px/mm' % (short_px, short_px / a.h))
        print('f (long)   : %.1f px' % f_mm)
        print('f (short)  : %.1f px' % f2)
        hf, vf, df = fov_deg(np.mean([f_mm, f2]))
        print('FOV        : H %.1f deg  V %.1f deg  D %.1f deg' % (hf, vf, df))
        annotate(img, r['quad'], os.path.join(a.outdir, 'dist_quad.png'),
                 'f=%.1fpx' % np.mean([f_mm, f2]))
        return 0

    os.makedirs(a.outdir, exist_ok=True)
    print('%-22s %6s %6s %8s %8s %8s %7s %s' %
          ('frame', 'area', 'longpx', 'f_orth', 'f_norm', 'f_boot', 'f_std', 'note'))
    fs = []
    for path in files:
        img = read_pgm(path)
        try:
            r = solve_frame(img, a.w, a.h, a.thresh)
        except Exception as exc:  # keep the batch going
            print('%-22s  failed: %s' % (os.path.basename(path), exc))
            continue
        if r is None:
            print('%-22s  no blob' % os.path.basename(path))
            continue
        vals = [v for v in (r['f_orth'], r['f_norm'], r['f_boot']) if np.isfinite(v)]
        med = float(np.median(vals)) if vals else float('nan')
        note = 'clipped, ignored' if r['clipped'] else ''
        if np.isfinite(med) and not r['clipped']:
            fs.append(med)
        print('%-22s %6d %6.1f %8.1f %8.1f %8.1f %7.1f %s' %
              (os.path.basename(path), r['area'], r['long_px'],
               r['f_orth'], r['f_norm'], r['f_boot'], r['f_std'], note))
        annotate(img, r['quad'],
                 os.path.join(a.outdir, os.path.splitext(os.path.basename(path))[0] + '_quad.png'),
                 'f~%.0f' % med if np.isfinite(med) else '')

    if fs:
        fs = np.array(fs)
        print('')
        print('frames used : %d' % len(fs))
        print('f median    : %.1f px' % np.median(fs))
        print('f mean+-std : %.1f +- %.1f px' % (fs.mean(), fs.std()))
        hf, vf, df = fov_deg(float(np.median(fs)))
        print('FOV @median : H %.1f deg  V %.1f deg  D %.1f deg' % (hf, vf, df))
    return 0


def ground(a):
    """Fit camera height, pitch and focal length from (image row, ground distance) pairs.

    Camera sits h mm above the floor, optical axis pitched down by th degrees.
    A floor point D mm ahead projects to row
        v = cy + f * (h*cos(th) - D*sin(th)) / (D*cos(th) + h*sin(th))
    """
    pairs = []
    for item in a.pairs.split(','):
        item = item.strip()
        if not item:
            continue
        row, dist = item.split(':')
        pairs.append((float(row), float(dist)))
    if len(pairs) < 2:
        print('need at least 2 row:dist pairs')
        return 1
    cy = 120 / 2.0
    rows = np.array([p[0] for p in pairs], dtype=np.float64)
    dists = np.array([p[1] for p in pairs], dtype=np.float64)

    def fit_for(h, th):
        c, s = math.cos(th), math.sin(th)
        g = (h * c - dists * s) / (dists * c + h * s)
        den = float(np.dot(g, g))
        if den <= 1e-12:
            return None
        f = float(np.dot(g, rows - cy) / den)
        if not np.isfinite(f) or f <= 0:
            return None
        res = float(np.sum((rows - cy - f * g) ** 2))
        return f, res

    best = None
    heights = ([a.height] if a.height else list(np.arange(20, 400, 2.0)))
    if a.f:
        # f known (lens spec or a dist run): only the pitch is left
        for th_deg in np.arange(0.0, 80.0, 0.01):
            th = math.radians(th_deg)
            for h in heights:
                c, s = math.cos(th), math.sin(th)
                g = (h * c - dists * s) / (dists * c + h * s)
                res = float(np.sum((rows - cy - a.f * g) ** 2))
                if best is None or res < best[0]:
                    best = (res, a.f, float(h), th_deg)
    else:
        for th_deg in np.arange(0.0, 60.0, 0.25):
            th = math.radians(th_deg)
            for h in heights:
                r = fit_for(float(h), th)
                if r is None:
                    continue
                f, res = r
                if best is None or res < best[0]:
                    best = (res, f, float(h), th_deg)
    if best is None:
        print('fit failed')
        return 1
    res, f, h, th_deg = best
    rms = math.sqrt(res / len(pairs))
    hf, vf, df = fov_deg(f)

    print('pairs        : %d' % len(pairs))
    print('camera h     : %.1f mm' % h)
    print('pitch down   : %.2f deg' % th_deg)
    print('focal        : %.1f px  (HFOV %.1f, VFOV %.1f, DFOV %.1f)' % (f, hf, vf, df))
    print('row rms      : %.2f px' % rms)
    print('')
    print('row -> distance (mm)')
    for v in range(120, 20, -4):
        y = v - cy
        # invert: v = cy + f*(h c - D s)/(D c + h s)
        c, s = math.cos(math.radians(th_deg)), math.sin(math.radians(th_deg))
        num = f * h * c - y * h * s
        den = y * c + f * s
        d = num / den if abs(den) > 1e-9 else float('inf')
        if d > 0:
            print('  v=%3d  D=%6.0f' % (v, d))
        else:
            print('  v=%3d  D=   n/a (above horizon)' % v)
    return 0


if __name__ == '__main__':
    sys.exit(main())

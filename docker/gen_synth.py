#!/usr/bin/env python3
"""Synthetic 2D laser sequence with exact ground truth.
A 30 m x 20 m room with internal walls, boxes and pillars; the robot follows a figure-eight
(Lissajous) path at ~0.8 m/s, heading along the path; a 240 deg / 681-beam scanner
(Hokuyo-like) is ray-cast at 10 Hz. Writes the plain scan file format
   t gt_x gt_y gt_th n fov rmax r_0 .. r_{n-1}
Usage: gen_synth.py out.txt [noise_sigma_m] [seed] [laps]"""
import sys, math
import numpy as np

out = sys.argv[1]
sigma = float(sys.argv[2]) if len(sys.argv) > 2 else 0.01
seed = int(sys.argv[3]) if len(sys.argv) > 3 else 0
laps = int(sys.argv[4]) if len(sys.argv) > 4 else 1
rng = np.random.default_rng(seed)
N, FOV, RMAX, HZ, V = 681, math.radians(240.0), 30.0, 10.0, 0.8

segs = []
def poly(pts):
    for a, b in zip(pts, pts[1:] + pts[:1]):
        segs.append((*a, *b))
def box(cx, cy, w, h, ang=0.0):
    c, s = math.cos(ang), math.sin(ang)
    pts = [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]
    poly([(cx + c*x - s*y, cy + s*x + c*y) for x, y in pts])
def pillar(cx, cy, r, k=12):
    poly([(cx + r*math.cos(2*math.pi*i/k), cy + r*math.sin(2*math.pi*i/k)) for i in range(k)])

# path: figure eight
def path(u):
    return 9.0*np.sin(u), 5.0*np.sin(2*u)
uu = np.linspace(0, 2*math.pi, 20001)
px, py = path(uu)

def far_from_path(cx, cy, d):
    return np.min(np.hypot(px - cx, py - cy)) > d

poly([(-15, -10), (15, -10), (15, 10), (-15, 10)])          # outer walls
segs += [(-15, 3, -11, 3), (11, -3, 15, -3), (-4, 10, -4, 8), (4, -10, 4, -8)]  # wall stubs
placed = 0
while placed < 22:
    cx, cy = rng.uniform(-14, 14), rng.uniform(-9.5, 9.5)
    if rng.random() < 0.6:
        w, h, a = rng.uniform(0.3, 1.5), rng.uniform(0.3, 1.5), rng.uniform(0, math.pi)
        if far_from_path(cx, cy, 1.5 + max(w, h)) and abs(cx) < 14 - w and abs(cy) < 9.5 - h:
            box(cx, cy, w, h, a); placed += 1
    else:
        r = rng.uniform(0.1, 0.3)
        if far_from_path(cx, cy, 1.2 + r):
            pillar(cx, cy, r); placed += 1
S = np.array(segs)  # (M,4)

# resample path by arc length at V/HZ
d = np.hypot(np.diff(px), np.diff(py)); s = np.concatenate([[0], np.cumsum(d)])
L = s[-1]
st = np.arange(0, L*laps, V/HZ) % L
ui = np.interp(st, s, uu)
x, y = path(ui)
dx, dy = 9.0*np.cos(ui), 10.0*np.cos(2*ui)
th = np.unwrap(np.arctan2(dy, dx))

ang = -FOV/2 + np.arange(N)*FOV/(N-1)
def raycast(x0, y0, t0):
    a = t0 + ang
    dxr, dyr = np.cos(a)[:, None], np.sin(a)[:, None]
    ex, ey = (S[:, 2] - S[:, 0])[None], (S[:, 3] - S[:, 1])[None]
    wx, wy = (S[:, 0] - x0)[None], (S[:, 1] - y0)[None]
    den = dxr*ey - dyr*ex
    with np.errstate(divide="ignore", invalid="ignore"):
        tr = (wx*ey - wy*ex)/den        # range along ray
        us = (wx*dyr - wy*dxr)/den      # position along segment
    ok = (np.abs(den) > 1e-12) & (tr > 0) & (us >= 0) & (us <= 1)
    tr = np.where(ok, tr, np.inf).min(axis=1)
    return tr

with open(out, "w") as f:
    f.write(f"# synthetic: {len(S)} segments, {N} beams, fov 240 deg, {HZ} Hz, v {V} m/s, sigma {sigma} m, seed {seed}\n")
    for k in range(len(x)):
        r = raycast(x[k], y[k], th[k])
        r = r + rng.normal(0, sigma, N) if sigma > 0 else r
        r = np.where(np.isfinite(r) & (r < RMAX), r, 0.0)
        f.write(f"{k/HZ:.3f} {x[k]:.6f} {y[k]:.6f} {math.atan2(math.sin(th[k]), math.cos(th[k])):.8f} {N} {FOV:.12f} {RMAX} "
                + " ".join(f"{v:.4f}" for v in r) + "\n")
print(f"[gen_synth] {len(x)} scans, path {L*laps:.1f} m, {len(S)} segments, sigma={sigma} -> {out}")

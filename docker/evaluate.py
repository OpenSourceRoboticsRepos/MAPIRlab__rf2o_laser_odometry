#!/usr/bin/env python3
"""Accuracy/speed evaluation of laser-odometry trajectories (replication harness).
  evaluate.py synth  scans.txt name=traj.txt [name=traj.txt ...]
      ground truth = ref columns of scans.txt (exact). Reports per-scan relative pose error
      (mean / RMS, cm and deg), end-point drift (% of path length) and runtime per scan.
  evaluate.py relations scans.txt intel.relations name=traj.txt [...]
      Kuemmerle et al. relation metric against the Freiburg reference relations; the
      wheel odometry stored in the log (ref columns) is evaluated as an extra 'wheel_odom' row.
Prints a JSON summary on the last line, prefixed by 'SUMMARY '."""
import sys, json, math
import numpy as np

def wrap(a): return (a + np.pi) % (2*np.pi) - np.pi

def load_ref(path):
    rows = []
    for line in open(path):
        if line.startswith("#") or not line.strip(): continue
        tok = line.split(None, 4)
        rows.append([float(tok[0]), float(tok[1]), float(tok[2]), float(tok[3])])
    return np.array(rows)

def load_traj(path): return np.loadtxt(path, ndmin=2)

def rel(P, i, j):
    """pose of j expressed in frame i, P rows (t,x,y,th)"""
    dx, dy = P[j, 1] - P[i, 1], P[j, 2] - P[i, 2]
    c, s = math.cos(P[i, 3]), math.sin(P[i, 3])
    return np.array([c*dx + s*dy, -s*dx + c*dy, wrap(P[j, 3] - P[i, 3])])

def stats_runtime(T):
    ms = T[1:, 4] if T.shape[1] > 4 else np.array([np.nan])
    return float(np.mean(ms)), float(np.median(ms))

def synth(scans, trajs):
    G = load_ref(scans)
    G[:, 1:] -= 0  # absolute frame; compare relative motions only
    n = len(G)
    plen = float(np.sum(np.hypot(np.diff(G[:, 1]), np.diff(G[:, 2]))))
    out = {}
    for name, T in trajs.items():
        assert len(T) == n, f"{name}: {len(T)} poses vs {n} scans"
        et, er = [], []
        for k in range(2, n):  # skip pair 0->1 (rf2o initialises on scan 0 and has no previous pyramid)
            e = rel(T, k-1, k) - rel(G, k-1, k)
            et.append(math.hypot(e[0], e[1])); er.append(abs(wrap(e[2])))
        et, er = np.array(et), np.degrees(np.array(er))
        # end-point drift: compose from scan 1 (both start at scan 1)
        dg, dt = rel(G, 1, n-1), rel(T, 1, n-1)
        drift = math.hypot(*(dg[:2] - dt[:2]))
        mean_ms, med_ms = stats_runtime(T)
        out[name] = dict(trans_mean_cm=100*et.mean(), trans_rms_cm=100*math.sqrt((et**2).mean()),
                         rot_mean_deg=er.mean(), rot_rms_deg=math.sqrt((er**2).mean()),
                         endpoint_drift_m=drift, drift_pct=100*drift/plen,
                         heading_drift_deg=abs(math.degrees(wrap(dg[2]-dt[2]))),
                         ms_mean=mean_ms, ms_median=med_ms, finite=bool(np.all(np.isfinite(T[:, 1:4]))))
    print(f"scans={n} path_length={plen:.1f} m")
    print(f"{'method':<10} {'trans mean/rms [cm]':>20} {'rot mean/rms [deg]':>20} {'end drift [m] (%)':>20} {'heading drift':>14} {'ms/scan mean/med':>18}")
    for k, v in out.items():
        print(f"{k:<10} {v['trans_mean_cm']:9.3f}/{v['trans_rms_cm']:<9.3f} {v['rot_mean_deg']:9.4f}/{v['rot_rms_deg']:<9.4f} "
              f"{v['endpoint_drift_m']:10.3f} ({v['drift_pct']:5.2f}%) {v['heading_drift_deg']:11.2f} deg {v['ms_mean']:8.3f}/{v['ms_median']:<8.3f}")
    return out

def relations(scans, relfile, trajs):
    G = load_ref(scans)
    trajs = dict(wheel_odom=np.column_stack([G, np.zeros(len(G))]), **trajs)
    idx = {round(t, 6): i for i, t in enumerate(G[:, 0])}
    R = np.loadtxt(relfile, ndmin=2)
    pairs = [(idx.get(round(r[0], 6)), idx.get(round(r[1], 6)), r) for r in R]
    pairs = [(i, j, r) for i, j, r in pairs if i is not None and j is not None]
    print(f"relations: {len(R)} in file, {len(pairs)} matched to scan timestamps")
    out = {}
    for subset, maxdt in (("all", 1e9), ("local", 10.0)):
      sel = [(i, j, r) for i, j, r in pairs if abs(r[1] - r[0]) <= maxdt]
      print(f"--- {subset} relations ({len(sel)}{'' if subset == 'all' else ', |t2-t1| <= 10 s'})")
      print(f"{'method':<11} {'trans err [m] mean+-std':>24} {'max':>7} {'rot err [deg] mean+-std':>24} {'ms/scan mean/med':>18}")
      for name, T in trajs.items():
        et, er = [], []
        for i, j, r in sel:
            e = rel(T, i, j)
            et.append(math.hypot(e[0] - r[2], e[1] - r[3])); er.append(abs(wrap(e[2] - r[7])))
        et, er = np.array(et), np.degrees(np.array(er))
        mean_ms, med_ms = stats_runtime(T) if name != "wheel_odom" else (float("nan"), float("nan"))
        key = name if subset == "all" else name + "_local"
        v = out[key] = dict(trans_mean_m=et.mean(), trans_std_m=et.std(), rot_mean_deg=er.mean(), rot_std_deg=er.std(),
                         trans_max_m=et.max(), ms_mean=mean_ms, ms_median=med_ms,
                         finite=bool(np.all(np.isfinite(T[:, 1:4]))))
        k = name
        print(f"{k:<11} {v['trans_mean_m']:10.4f} +- {v['trans_std_m']:<9.4f} {v['trans_max_m']:7.3f} {v['rot_mean_deg']:10.3f} +- {v['rot_std_deg']:<9.3f} "
              f"{v['ms_mean']:8.3f}/{v['ms_median']:<8.3f}")
    return out

if __name__ == "__main__":
    mode = sys.argv[1]
    if mode == "synth":
        trajs = {a.split("=")[0]: load_traj(a.split("=")[1]) for a in sys.argv[3:]}
        res = synth(sys.argv[2], trajs)
    else:
        trajs = {a.split("=")[0]: load_traj(a.split("=")[1]) for a in sys.argv[4:]}
        res = relations(sys.argv[2], sys.argv[3], trajs)
    print("SUMMARY " + json.dumps(res))

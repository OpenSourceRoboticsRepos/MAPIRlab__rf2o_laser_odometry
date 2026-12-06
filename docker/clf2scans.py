#!/usr/bin/env python3
"""Convert a CARMEN .clf log (FLASER lines) into the plain scan file used by the harnesses:
   t ref_x ref_y ref_th n fov rmax r_0 .. r_{n-1}
ref = the robot's wheel odometry stored in each FLASER line. Readings >= rmax are invalid."""
import sys, math
src, dst = sys.argv[1], sys.argv[2]
rmax = float(sys.argv[3]) if len(sys.argv) > 3 else 80.0
n_out = 0
with open(src) as f, open(dst, "w") as o:
    for line in f:
        tok = line.split()
        if not tok or tok[0] != "FLASER":
            continue
        n = int(tok[1])
        r = tok[2:2 + n]
        x, y, th = tok[2 + n + 3:2 + n + 6]   # odom_x odom_y odom_theta
        t = tok[2 + n + 6]                    # ipc_timestamp (matches *.relations)
        o.write(f"{t} {x} {y} {th} {n} {math.pi:.12f} {rmax} {' '.join(r)}\n")
        n_out += 1
print(f"[clf2scans] {n_out} scans -> {dst}")

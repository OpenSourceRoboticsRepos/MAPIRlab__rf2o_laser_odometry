#!/bin/bash
# Headless RF2O replication demo: synthetic GT sequences + Intel lab log + live ROS 2 node check.
set -u
D=/ros2_ws/src/rf2o_laser_odometry/docker
W=${WORK:-/tmp/rf2o_demo}; mkdir -p $W; cd $W
echo "[demo] host load: $(cat /proc/loadavg)  nproc: $(nproc)"
fail=0

echo "=================== 1. Synthetic sequences (exact ground truth) ==================="
for sig in 0.0 0.01; do
  python3 $D/gen_synth.py synth_$sig.txt $sig 0 1
  rf2o_offline synth_$sig.txt rf2o_synth_$sig.txt
  csm_offline  synth_$sig.txt plicp_synth_$sig.txt
  echo "--- sensor noise sigma = $sig m"
  python3 $D/evaluate.py synth synth_$sig.txt rf2o=rf2o_synth_$sig.txt pl-icp=plicp_synth_$sig.txt | tee eval_synth_$sig.log | grep -v '^SUMMARY'
done

echo "=================== 2. Intel Research Lab (Freiburg relations) ==================="
[ -f /data/intel.clf ] || { mkdir -p /data; curl -fsSL -o /data/intel.clf http://ais.informatik.uni-freiburg.de/slamevaluation/datasets/intel.clf; \
                            curl -fsSL -o /data/intel.relations http://ais.informatik.uni-freiburg.de/slamevaluation/datasets/intel.relations; }
python3 $D/clf2scans.py /data/intel.clf intel.txt 80
rf2o_offline intel.txt rf2o_intel.txt
csm_offline  intel.txt plicp_intel.txt
python3 $D/evaluate.py relations intel.txt /data/intel.relations rf2o=rf2o_intel.txt pl-icp=plicp_intel.txt | tee eval_intel.log | grep -v '^SUMMARY'

echo "=================== 3. Upstream ROS 2 node on live /scan ==================="
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id laser > tf.log 2>&1 &
TFPID=$!
ros2 run rf2o_laser_odometry rf2o_laser_odometry_node --ros-args --params-file $D/rf2o_params.yaml > node.log 2>&1 &
NPID=$!
sleep 2
python3 $D/scan_player.py synth_0.01.txt 10 | tee player.log
kill $NPID $TFPID 2>/dev/null; wait $NPID $TFPID 2>/dev/null
echo "[demo] node log: $(grep -c 'execution time' node.log) scans processed, mean execution time $(grep -o 'execution time (ms): [0-9.]*' node.log | awk '{s+=$4;n++} END{if(n) printf "%.3f ms", s/n}')"

echo "=================== Verdict ==================="
python3 - <<'PY' || fail=1
import json, sys
def S(f): return json.loads([l for l in open(f) if l.startswith("SUMMARY ")][-1][8:])
s0, s1, it = S("eval_synth_0.0.log"), S("eval_synth_0.01.log"), S("eval_intel.log")
checks = {
  "all trajectories finite": all(v["finite"] for d in (s0, s1, it) for v in d.values()),
  "synthetic sigma=1cm: rf2o mean per-scan error < 1 cm and < 0.2 deg": s1["rf2o"]["trans_mean_cm"] < 1.0 and s1["rf2o"]["rot_mean_deg"] < 0.2,
  "synthetic sigma=1cm: rf2o end drift < 5% of path": s1["rf2o"]["drift_pct"] < 5.0,
  "intel all relations: rf2o translation error < wheel odometry": it["rf2o"]["trans_mean_m"] < it["wheel_odom"]["trans_mean_m"],
  "intel local relations: rf2o rotation error < wheel odometry": it["rf2o_local"]["rot_mean_deg"] < it["wheel_odom_local"]["rot_mean_deg"],
  "rf2o runtime < 5 ms/scan (intel)": it["rf2o"]["ms_mean"] < 5.0,
}
for k, v in checks.items(): print(f"[demo] check {'ok  ' if v else 'FAIL'} {k}")
print(f"[demo] speed: rf2o {it['rf2o']['ms_mean']:.3f} ms vs PL-ICP {it['pl-icp']['ms_mean']:.3f} ms per scan (intel, 180 beams); "
      f"rf2o {s1['rf2o']['ms_mean']:.3f} vs PL-ICP {s1['pl-icp']['ms_mean']:.3f} ms (synthetic, 681 beams)")
sys.exit(0 if all(checks.values()) else 1)
PY
grep -q "NODE_RESULT: PASS" player.log || { echo "[demo] check FAIL ROS 2 node"; fail=1; }
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail

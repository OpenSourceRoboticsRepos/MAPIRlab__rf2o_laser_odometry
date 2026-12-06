#!/usr/bin/env python3
"""ROS 2 check of the upstream rf2o_laser_odometry_node: publishes a scan file on /scan
(sensor_msgs/LaserScan, frame 'laser') at a fixed rate, records /odom_rf2o and compares the
node's final pose with the ground truth (ref columns), relative to the first processed scan.
Usage: scan_player.py scans.txt [rate_hz]"""
import sys, math, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

def yaw(q): return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

def main():
    path = sys.argv[1]; rate = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    rows = [l.split() for l in open(path) if l.strip() and not l.startswith("#")]
    rclpy.init()
    node = Node("rf2o_scan_player")
    pub = node.create_publisher(LaserScan, "/scan", 10)
    odoms = []
    node.create_subscription(Odometry, "/odom_rf2o", lambda m: odoms.append(m), 50)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f"[player] rf2o node subscribed: {pub.get_subscription_count() > 0}; publishing {len(rows)} scans at {rate} Hz", flush=True)
    time.sleep(1.0)
    stamp0 = node.get_clock().now()
    for k, r in enumerate(rows):
        n, fov, rmax = int(r[4]), float(r[5]), float(r[6])
        m = LaserScan()
        m.header.frame_id = "laser"
        m.header.stamp = (stamp0 + rclpy.duration.Duration(seconds=k/rate)).to_msg()
        m.angle_min, m.angle_max, m.angle_increment = -fov/2, fov/2, fov/(n-1)
        m.range_min, m.range_max, m.scan_time = 0.0, rmax, 1.0/rate
        m.ranges = [float(v) for v in r[7:7+n]]
        pub.publish(m)
        tn = time.time() + 1.0/rate
        while time.time() < tn:
            rclpy.spin_once(node, timeout_sec=max(0.0, tn - time.time()))
    tn = time.time() + 2.0
    while time.time() < tn:
        rclpy.spin_once(node, timeout_sec=0.1)
    ok = len(odoms) > 0.8*(len(rows) - 1)
    if odoms:
        o = odoms[-1].pose.pose
        g1, gN = [float(v) for v in rows[1][1:4]], [float(v) for v in rows[-1][1:4]]
        # GT pose of last scan expressed in frame of scan 0 (the node's odom origin)
        g0 = [float(v) for v in rows[0][1:4]]
        dx, dy = gN[0]-g0[0], gN[1]-g0[1]; c, s = math.cos(g0[2]), math.sin(g0[2])
        gx, gy, gth = c*dx + s*dy, -s*dx + c*dy, math.atan2(math.sin(gN[2]-g0[2]), math.cos(gN[2]-g0[2]))
        err = math.hypot(o.position.x - gx, o.position.y - gy)
        print(f"[player] odom msgs={len(odoms)} for {len(rows)} scans; final node pose=({o.position.x:.3f},{o.position.y:.3f},{math.degrees(yaw(o.orientation)):.1f}deg) "
              f"GT=({gx:.3f},{gy:.3f},{math.degrees(gth):.1f}deg) position error={err:.3f} m", flush=True)
        ok = ok and math.isfinite(err)
    print(f"[player] NODE_RESULT: {'PASS' if ok else 'FAIL'}", flush=True)
    node.destroy_node(); rclpy.shutdown()
    sys.exit(0 if ok else 1)

if __name__ == "__main__":
    main()

// Offline driver for the upstream rf2o::CLaserOdometry2D class (replication harness, not upstream code).
// Reads a scan file (one scan per line: t ref_x ref_y ref_th n fov rmax r_0 .. r_{n-1}),
// feeds the scans in order exactly like CLaserOdometry2DNode does (init on the first scan,
// odometryCalculation on every following scan), and writes "t x y th ms" per scan.
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include <chrono>
#include <iomanip>
#include <cmath>
#include <fstream>
#include <sstream>

int main(int argc, char** argv)
{
  if (argc < 3) { std::cerr << "usage: rf2o_offline scans.txt out.txt\n"; return 2; }
  rclcpp::init(argc, argv);
  rf2o::CLaserOdometry2D odo;
  // the class logs 3 INFO lines per scan; keep the harness quiet
  rcutils_logging_set_logger_level(odo.get_logger().get_name(), RCUTILS_LOG_SEVERITY_WARN);
  odo.setLaserPose(rf2o::Pose3d::Identity());

  std::ifstream in(argv[1]);
  std::ofstream out(argv[2]);
  std::string line;
  size_t k = 0, fails = 0;
  double total_ms = 0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    double t, rx, ry, rth, fov, rmax; int n;
    ss >> t >> rx >> ry >> rth >> n >> fov >> rmax;
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "laser";
    scan.header.stamp = rclcpp::Time(int64_t(t * 1e9));
    scan.angle_min = -fov / 2; scan.angle_max = fov / 2;
    scan.angle_increment = fov / (n - 1);
    scan.range_min = 0.0; scan.range_max = rmax;
    scan.ranges.resize(n);
    for (int i = 0; i < n; i++) { double r; ss >> r; scan.ranges[i] = (r > 0 && r < rmax) ? float(r) : 0.f; }
    odo.current_scan_time = scan.header.stamp;
    double ms = 0;
    if (k == 0) {
      geometry_msgs::msg::Pose p; p.orientation.w = 1.0;
      odo.init(scan, p);
    } else {
      auto t0 = std::chrono::steady_clock::now();
      if (!odo.odometryCalculation(scan)) fails++;
      ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      total_ms += ms;
    }
    const auto& P = odo.getPose();
    out << std::setprecision(15) << t << " " << P.translation()(0) << " " << P.translation()(1) << " "
        << rf2o::getYaw(P.rotation()) << " " << ms << "\n";
    k++;
  }
  std::cerr << "[rf2o_offline] scans=" << k << " failed=" << fails
            << " mean_ms=" << (k > 1 ? total_ms / (k - 1) : 0) << "\n";
  rclcpp::shutdown();
  return 0;
}

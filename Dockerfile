# RF2O laser odometry (ICRA 2016, "Planar odometry from a radial laser scanner. A range
# flow-based approach") -- ROS 2 Humble package + offline evaluation against Censi's PL-ICP (csm).
#
# Build:   docker build --progress=plain -t osrr/mapirlab__rf2o_laser_odometry:demo .
#
# Run the full headless demo (~1-2 min, CPU only):
#          docker run --rm --name osrr_rf2o -e ROS_DOMAIN_ID=216 osrr/mapirlab__rf2o_laser_odometry:demo
#   1. synthetic 240deg/681-beam scan sequence with exact ground truth (noise-free and 1 cm noise):
#      rf2o vs PL-ICP per-scan error, end-point drift, ms/scan
#   2. Intel Research Lab CARMEN log (Freiburg SLAM benchmark, 13631 scans) evaluated with the
#      Kuemmerle et al. reference relations: wheel odometry vs rf2o vs PL-ICP
#   3. the upstream ROS 2 node (rf2o_laser_odometry_node) fed live /scan messages, checked on /odom_rf2o
#   It ends with "[demo] RESULT: PASS|FAIL".
#
# Other entry points:
#          docker run --rm osrr/mapirlab__rf2o_laser_odometry:demo rf2o_offline scans.txt out.txt
#          docker run --rm -it -e ROS_DOMAIN_ID=216 osrr/mapirlab__rf2o_laser_odometry:demo \
#              ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git pkg-config curl \
        libeigen3-dev libboost-dev libgsl-dev \
        python3-numpy \
        ros-humble-tf2-geometry-msgs ros-humble-nav-msgs ros-humble-tf2-ros \
    && rm -rf /var/lib/apt/lists/*

# Baseline: Andrea Censi's CSM (PL-ICP), pinned commit, installed to /usr/local
RUN git clone https://github.com/AndreaCensi/csm /opt/csm \
    && cd /opt/csm && git checkout dff2557 \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build build -j3 && cmake --install build && ldconfig

# Public data: Intel Research Lab log + reference relations (Freiburg SLAM evaluation, ~16 MB)
RUN mkdir -p /data && cd /data \
    && curl -fsSLO http://ais.informatik.uni-freiburg.de/slamevaluation/datasets/intel.clf \
    && curl -fsSLO http://ais.informatik.uni-freiburg.de/slamevaluation/datasets/intel.relations

COPY . /ros2_ws/src/rf2o_laser_odometry

# Upstream ROS 2 package, unchanged
RUN . /opt/ros/humble/setup.sh && cd /ros2_ws \
    && colcon build --parallel-workers 3 --cmake-args -DCMAKE_BUILD_TYPE=Release \
       --event-handlers console_direct+ \
    && rm -rf build log

# Offline harnesses (rf2o core class from upstream source + csm PL-ICP)
RUN . /opt/ros/humble/setup.sh \
    && cmake -S /ros2_ws/src/rf2o_laser_odometry/docker/eval -B /opt/rf2o_eval -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/rf2o_eval -j3 \
    && ln -s /opt/rf2o_eval/rf2o_offline /opt/rf2o_eval/csm_offline /usr/local/bin/ \
    && chmod +x /ros2_ws/src/rf2o_laser_odometry/docker/*.sh /ros2_ws/src/rf2o_laser_odometry/docker/*.py

WORKDIR /ros2_ws
ENTRYPOINT ["/ros2_ws/src/rf2o_laser_odometry/docker/entrypoint.sh"]
CMD ["/ros2_ws/src/rf2o_laser_odometry/docker/run_demo.sh"]

FROM ros:lyrical-ros-core-resolute AS simulator

# Jetty は ROS Lyrical の vendor バイナリから導入する。
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        ffmpeg libegl1 libgl1 libglvnd0 libglx0 python3-yaml \
        ros-lyrical-gz-sim-vendor ros-lyrical-gz-tools-vendor \
        ros-lyrical-ros-gz-bridge ros-lyrical-tf2-ros \
        ros-lyrical-ros2bag ros-lyrical-rosbag2-storage-mcap ros-lyrical-rosbag2-py ros-lyrical-tf2-msgs \
        ros-lyrical-rclpy ros-lyrical-sensor-msgs ros-lyrical-rmw-fastrtps-cpp \
        ros-lyrical-rviz2 ros-lyrical-visualization-msgs \
        ros-lyrical-rclcpp-components ros-lyrical-nav-msgs ros-lyrical-tf2 \
    && rm -rf /var/lib/apt/lists/* \
    && source /opt/ros/lyrical/setup.bash \
    && gz sim --help >/dev/null \
    && python3 -c 'from gz.sim import Model; from gz.math import Pose3d; import rclpy, rosbag2_py, yaml' \
    && ros2 bag record --help >/dev/null \
    && python3 -c 'from rosbag2_py import get_registered_readers, get_registered_writers; assert "mcap" in get_registered_readers() and "mcap" in get_registered_writers()' \
    && ros2 pkg executables rviz2 | grep -Fx "rviz2 rviz2" \
    && test -x /opt/ros/lyrical/lib/ros_gz_bridge/parameter_bridge \
    && ffmpeg -hide_banner -h encoder=libx264 2>&1 | grep 'Encoder libx264 '

# atd_ftg は named build context から受け取り、コンパイラは走行用 stage に残さない。
FROM simulator AS ftg_build
RUN apt-get update \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
        cmake g++ make ros-lyrical-ament-cmake-auto \
    && rm -rf /var/lib/apt/lists/*
COPY --from=atd_ftg CMakeLists.txt package.xml README.md /tmp/atd_ftg/
COPY --from=atd_ftg include/ /tmp/atd_ftg/include/
COPY --from=atd_ftg src/ /tmp/atd_ftg/src/
RUN source /opt/ros/lyrical/setup.bash \
    && cmake -S /tmp/atd_ftg -B /tmp/ftg_build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/atd_ftg -DBUILD_TESTING=OFF \
    && cmake --build /tmp/ftg_build --parallel 2 \
    && cmake --install /tmp/ftg_build \
    && test -x /opt/atd_ftg/lib/atd_ftg/depth_ftg

FROM simulator AS gazebo
COPY --from=ftg_build /opt/atd_ftg/ /opt/atd_ftg/

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    FASTDDS_DEFAULT_PROFILES_FILE=/workspaces/atd/docker/middleware_profiles/fastdds.xml \
    ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT \
    GZ_IP=127.0.0.1
WORKDIR /workspaces/atd

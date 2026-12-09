# Dev image for twin_vo: ROS 2 Jazzy + GTSAM 4.3 + OpenCV
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8
SHELL ["/bin/bash", "-c"]

# -----------------------------------------------------------------------------
# 1. GTSAM apt repository (prebuilt 4.3; the code needs 4.3+ for its std::shared_ptr API)
# -----------------------------------------------------------------------------
RUN apt-get update && \
    apt-get install -y --no-install-recommends software-properties-common && \
    add-apt-repository -y ppa:borglab/gtsam-release-4.3

# -----------------------------------------------------------------------------
# 2. Dependencies (the VO draws with cv::imshow; RViz for the optional 3D view)
# -----------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        # GTSAM, plus what its GTSAMConfig.cmake needs but libgtsam-dev does not pull in
        libgtsam-dev \
        libboost-graph-dev \
        libboost-random-dev \
        libboost-serialization-dev \
        libboost-program-options-dev \
        libboost-timer-dev \
        libboost-chrono-dev \
        libmetis-dev \
        libeigen3-dev \
        libtbb-dev \
        # Vision
        libopencv-dev \
        ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-rviz2 \
        # Python tools (evaluate_kitti.py, build_osm_background.py)
        python3-numpy \
        python3-opencv \
        # git push over SSH (VS Code forwards the host's SSH agent)
        openssh-client \
    && rm -rf /var/lib/apt/lists/*

# -----------------------------------------------------------------------------
# 3. Workspace: shells source ROS and, once built, the workspace
# -----------------------------------------------------------------------------
WORKDIR /root/ros2_ws
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo '[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash' >> /root/.bashrc

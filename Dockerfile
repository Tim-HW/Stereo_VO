# Dev image for twin_vo: ROS 2 Jazzy + GTSAM 4.3 + ONNX Runtime GPU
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
# 2. C++ and Python dependencies (no RViz/Gazebo: the VO draws with cv::imshow)
# -----------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        # GTSAM
        libgtsam-dev \
        # GTSAMConfig.cmake needs these, but libgtsam-dev does not pull them in
        libboost-graph-dev \
        libboost-random-dev \
        libboost-serialization-dev \
        libboost-program-options-dev \
        libboost-timer-dev \
        libboost-chrono-dev \
        libmetis-dev \
        # ROS
        ros-${ROS_DISTRO}-cv-bridge \
        # Vision / math
        libopencv-dev \
        python3-opencv \
        libeigen3-dev \
        libtbb-dev \
        libboost-system-dev \
        libboost-filesystem-dev \
        # Embedded Python (pybind11 runs the LightGlue extractor)
        pybind11-dev \
        python3-dev \
        python3-venv \
        # git push over SSH (VS Code forwards the host's SSH agent)
        openssh-client \
    && rm -rf /var/lib/apt/lists/*

# -----------------------------------------------------------------------------
# 3. ONNX Runtime GPU
#    - The venv also sees the apt Python packages (colcon, catkin_pkg, empy, cv2).
#    - CUDA + cuDNN come as pip wheels, so no CUDA base image is needed;
#      the host's NVIDIA driver must support them.
# -----------------------------------------------------------------------------
ENV VIRTUAL_ENV=/opt/venv
ENV PATH=$VIRTUAL_ENV/bin:$PATH
RUN python3 -m venv --system-site-packages $VIRTUAL_ENV && \
    pip install --no-cache-dir "onnxruntime-gpu[cuda,cudnn]"

# -----------------------------------------------------------------------------
# 4. Workspace: shells source ROS and, once built, the workspace
# -----------------------------------------------------------------------------
WORKDIR /root/ros2_ws
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc && \
    echo '[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash' >> /root/.bashrc

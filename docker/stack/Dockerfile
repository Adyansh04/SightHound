# The sighthound stack: ROS 2 Jazzy (Ubuntu 24.04, GCC 13) with Cyclone DDS, which the B2's
# DDS requires, and Unitree's messages and C++ SDK. One image for amd64 and arm64. The source is
# mounted at /sighthound, never copied in.
ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8

# Toolchain and the ROS packages the stack and its tests use.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake ninja-build ccache gdb git curl ca-certificates \
        clang-format clang-tidy \
        libeigen3-dev nlohmann-json3-dev \
        python3-colcon-common-extensions python3-pytest python3-numpy python3-yaml \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-rosidl-generator-dds-idl \
        ros-jazzy-xacro \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-tf2-ros \
        ros-jazzy-tf2-tools \
        ros-jazzy-launch-testing-ament-cmake \
        ros-jazzy-sensor-msgs-py \
        ros-jazzy-rosbag2 \
        ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

# Localization and navigation: Nav2 with AMCL and map_server, slam_toolbox, the cloud to
# scan flattening, twist_mux, and PCL with its ROS glue, which FAST-LIO (built from source in the
# workspace, ros_ws/src/vendor/FAST_LIO) also needs, with Python's headers for its plotting.
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-dev libpcl-dev \
        ros-jazzy-navigation2 \
        ros-jazzy-slam-toolbox \
        ros-jazzy-pcl-ros \
        ros-jazzy-pcl-conversions \
        ros-jazzy-pointcloud-to-laserscan \
        ros-jazzy-twist-mux \
        ros-jazzy-tf2-eigen \
        ros-jazzy-tf2-sensor-msgs \
        ros-jazzy-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

# RViz, and a virtual display (Xvfb) with ffmpeg to record it headless in simulation runs
# (tests/sim/record.py).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rviz2 xvfb ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# canopy's world model and its detector client (ros_ws/src/canopy): ZeroMQ and msgpack for
# its model servers, Pillow for its images; msgpack-numpy has no Ubuntu package (canopy_perception's
# package.xml pins it). OpenCV for sighthound_perception's masks (already pulled in by Nav2). The
# anthropic SDK for sighthound_vlm's Claude backend (no Ubuntu package).
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-zmq python3-msgpack python3-pil python3-pip libopencv-dev \
    && pip install --no-cache-dir --break-system-packages msgpack-numpy==0.4.8 anthropic==2.8.0 \
    && rm -rf /var/lib/apt/lists/*

# Unitree's ROS 2 messages (unitree_api, unitree_go, unitree_hg; BSD-3-Clause), at a fixed commit:
# their DDS types are the robot's own, so ROS 2 nodes talk to the B2 without a bridge.
ARG UNITREE_ROS2_REF=668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
RUN git clone https://github.com/unitreerobotics/unitree_ros2.git /opt/unitree_ros2 \
    && git -C /opt/unitree_ros2 checkout "${UNITREE_ROS2_REF}" \
    && mkdir -p /opt/unitree_ws/src \
    && cp -r /opt/unitree_ros2/cyclonedds_ws/src/unitree/unitree_api \
        /opt/unitree_ros2/cyclonedds_ws/src/unitree/unitree_go \
        /opt/unitree_ros2/cyclonedds_ws/src/unitree/unitree_hg /opt/unitree_ws/src/ \
    && source /opt/ros/jazzy/setup.bash \
    && cd /opt/unitree_ws && colcon build --merge-install --parallel-workers 4 \
    && rm -rf /opt/unitree_ws/build /opt/unitree_ws/log /opt/unitree_ros2/.git

# Unitree's C++ SDK (BSD-3-Clause) with its examples, at a fixed commit: its b2_sport_client
# example checks that the simulator answers like the robot.
ARG UNITREE_SDK2_REF=aaf69cb56c9d5ed63d8b284008ec3a8ab999bec1
RUN git clone https://github.com/unitreerobotics/unitree_sdk2.git /opt/unitree_sdk2 \
    && git -C /opt/unitree_sdk2 checkout "${UNITREE_SDK2_REF}" \
    && cmake -S /opt/unitree_sdk2 -B /opt/unitree_sdk2/build -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_EXAMPLES=ON \
    && cmake --build /opt/unitree_sdk2/build -j 4 \
    && rm -rf /opt/unitree_sdk2/.git

# Nav2's semantic segmentation costmap layer (kiwicampus/semantic_segmentation_layer, Apache-2.0),
# at a fixed commit of its jazzy branch: no Jazzy package of it exists. It marks what SAM 3.1 names
# in the RGB-D cameras (sighthound_perception's semantic_masks) in the costmaps. vision_msgs is
# the one dependency of it that Nav2 does not bring.
ARG SEMANTIC_LAYER_REF=cf85d3e499af4d389f2aac31e6c8409b424fa417
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-vision-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && git clone https://github.com/kiwicampus/semantic_segmentation_layer.git \
        /opt/semantic_ws/src/semantic_segmentation_layer \
    && git -C /opt/semantic_ws/src/semantic_segmentation_layer checkout "${SEMANTIC_LAYER_REF}" \
    && source /opt/ros/jazzy/setup.bash \
    && cd /opt/semantic_ws && colcon build --merge-install --parallel-workers 4 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf /opt/semantic_ws/build /opt/semantic_ws/log \
        /opt/semantic_ws/src/semantic_segmentation_layer/.git

# NervROS (ros_ws/src/nervros), the agent: clang for r2r's bindings, mold, the Rerun viewer's window
# libraries (its GUI runs on the virtual display in simulation, recorded like RViz) with Mesa's
# software Vulkan, and the interface packages r2r generates types for (ros_ws/src/nervros/scripts/ros-env.sh).
RUN apt-get update && apt-get install -y --no-install-recommends \
        clang libclang-dev mold pkg-config libssl-dev libxkbcommon-dev libxkbcommon-x11-0 \
        libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev libudev-dev libwayland-dev \
        libvulkan1 mesa-vulkan-drivers \
        ros-jazzy-moveit-msgs ros-jazzy-object-recognition-msgs ros-jazzy-vision-msgs \
        ros-jazzy-octomap-msgs ros-jazzy-control-msgs ros-jazzy-controller-manager-msgs \
        ros-jazzy-robot-localization ros-jazzy-geographic-msgs ros-jazzy-example-interfaces \
    && rm -rf /var/lib/apt/lists/*

# WeasyPrint prints the review's protocol, HTML laid out as A4 pages, to PDF (nervros-core's
# review/protocol.rs runs `weasyprint` when it is installed).
RUN apt-get update && apt-get install -y --no-install-recommends weasyprint \
    && rm -rf /var/lib/apt/lists/*

# The label reader (sighthound_labels): Tesseract with its German model, and RapidOCR (PaddleOCR's
# PP-OCRv5 models on ONNX Runtime; Apache-2.0) and zxing-cpp (barcodes; Apache-2.0), which have no
# Ubuntu packages. RapidOCR goes in without its dependencies: its opencv-python-headless wheel needs
# numpy 2, which would shadow the numpy 1.26 that ROS and the image's OpenCV are built against.
RUN apt-get update && apt-get install -y --no-install-recommends tesseract-ocr tesseract-ocr-deu \
        python3-shapely python3-tqdm python3-requests python3-six \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir --break-system-packages onnxruntime==1.31.1 zxing-cpp==3.1.1 \
        pyclipper==1.4.0 omegaconf==2.3.0 colorlog==6.9.0 \
    && pip3 install --no-cache-dir --break-system-packages --no-deps rapidocr==3.10.0

# Rust at the version NervROS's rust-toolchain.toml pins. The toolchain is read-only in the image;
# cargo's registry and build output go to a writable CARGO_HOME and CARGO_TARGET_DIR at run time.
ARG RUST_VERSION=1.97.1
ENV RUSTUP_HOME=/opt/rust/rustup PATH=/opt/rust/cargo/bin:${PATH}
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
        | CARGO_HOME=/opt/rust/cargo sh -s -- -y --no-modify-path --profile minimal \
            --default-toolchain "${RUST_VERSION}" -c rustfmt -c clippy \
    && chmod -R a+rX /opt/rust

# Field tools for the robot: a gamepad (joy, teleop_twist_joy), compressed images for the link to
# the laptop (image_transport_plugins), camera calibration, and iperf3 to measure the link.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-joy ros-jazzy-teleop-twist-joy ros-jazzy-image-transport-plugins \
        ros-jazzy-camera-calibration iperf3 \
    && rm -rf /var/lib/apt/lists/*

# The robot's sensor drivers, run on its Orin: realsense2_camera for the D455 on top, and gscam
# with GStreamer's RTP depayloader, H.264 parser and libav decoder for the B2's front and rear
# cameras, which Unitree streams as RTP multicast (gst-launch-1.0 checks a stream by hand).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-realsense2-camera ros-jazzy-gscam \
        gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav \
    && rm -rf /var/lib/apt/lists/*

# RoboSense's lidar driver (rslidar_sdk, BSD-3-Clause) from source at a fixed tag: ROS's package of
# it publishes x, y, z and intensity only, and FAST-LIO needs each point's ring and time (XYZIRT).
ARG RSLIDAR_SDK_REF=v1.5.16
RUN apt-get update && apt-get install -y --no-install-recommends \
        libpcap-dev libyaml-cpp-dev ros-jazzy-rslidar-msg \
    && rm -rf /var/lib/apt/lists/* \
    && git clone --branch "${RSLIDAR_SDK_REF}" --depth 1 --recurse-submodules \
        https://github.com/RoboSense-LiDAR/rslidar_sdk.git /opt/rslidar_ws/src/rslidar_sdk \
    && sed -i 's/^set(POINT_TYPE XYZI)$/set(POINT_TYPE XYZIRT)/' \
        /opt/rslidar_ws/src/rslidar_sdk/CMakeLists.txt \
    && grep -q '^set(POINT_TYPE XYZIRT)$' /opt/rslidar_ws/src/rslidar_sdk/CMakeLists.txt \
    && source /opt/ros/jazzy/setup.bash \
    && cd /opt/rslidar_ws && colcon build --merge-install --parallel-workers 4 \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf /opt/rslidar_ws/build /opt/rslidar_ws/log /opt/rslidar_ws/src/rslidar_sdk/.git

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# The container runs as the host user so that files it writes in the checkout stay the user's: the
# base image's own user `ubuntu` takes the host's IDs.
ARG HOST_UID=1000
ARG HOST_GID=1000
RUN groupmod -o -g "${HOST_GID}" ubuntu \
    && usermod -o -u "${HOST_UID}" -g "${HOST_GID}" ubuntu \
    && mkdir -p /home/ubuntu/.cache/ccache \
    && chown -R ubuntu:ubuntu /home/ubuntu \
    && printf '%s\n' 'source /opt/ros/jazzy/setup.bash' \
        'source /opt/unitree_ws/install/setup.bash' \
        'source /opt/semantic_ws/install/setup.bash' \
        'source /opt/rslidar_ws/install/setup.bash' \
        '[[ -f /sighthound/ros_ws/install/setup.bash ]] && source /sighthound/ros_ws/install/setup.bash' \
        >> /etc/bash.bashrc

USER ubuntu
WORKDIR /sighthound/ros_ws
CMD ["sleep", "infinity"]

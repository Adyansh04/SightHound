# The simulator: Isaac Sim 6.2, whose ROS 2 bridge brings its own Jazzy libraries and Cyclone DDS,
# plus Unitree's messages built for Jazzy, so the simulated B2 speaks the robot's own DDS topics.
# The scene (sim/) is mounted at /sighthound, never copied in. x86_64 with an RTX GPU only.
ARG BASE_IMAGE=nvcr.io/nvidia/isaac-sim:6.2.0.1

# Unitree's ROS 2 messages (BSD-3-Clause), the stack's commit, built in Jazzy's own image: a system
# ROS 2 inside the Isaac image brings a second libpython3.12, which crashes Kit.
FROM ros:jazzy-ros-base AS unitree
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-rosidl-generator-dds-idl \
    && rm -rf /var/lib/apt/lists/*
ARG UNITREE_ROS2_REF=668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
RUN git clone https://github.com/unitreerobotics/unitree_ros2.git /opt/unitree_ros2 \
    && git -C /opt/unitree_ros2 checkout "${UNITREE_ROS2_REF}" \
    && mkdir -p /opt/unitree_ws/src \
    && cp -r /opt/unitree_ros2/cyclonedds_ws/src/unitree/unitree_api \
        /opt/unitree_ros2/cyclonedds_ws/src/unitree/unitree_go /opt/unitree_ws/src/ \
    && source /opt/ros/jazzy/setup.bash \
    && cd /opt/unitree_ws && colcon build --merge-install --parallel-workers 4

FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
USER root
ENV LANG=C.UTF-8

COPY --from=unitree /opt/unitree_ws/install /opt/unitree_ws/install
# ROS_DISTRO stays unset: Isaac's python.sh then puts its bundled Jazzy libraries on the path.
# The base image sets neither path; python.sh and the GPU runtime append theirs.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    PYTHONPATH=/opt/unitree_ws/install/lib/python3.12/site-packages \
    LD_LIBRARY_PATH=/opt/unitree_ws/install/lib

# ONNX Runtime (CPU) in Isaac's own Python: the simulated sport mode runs its walking policy in the
# physics step. Without its dependencies: pip's protobuf would shadow Kit's, and Kit has numpy.
ARG ONNXRUNTIME_VERSION=1.32.0
RUN /isaac-sim/python.sh -m pip install --no-cache-dir --no-deps "onnxruntime==${ONNXRUNTIME_VERSION}"

# The container runs as the host user (compose `user:`), so files it writes in the checkout stay
# the user's: the directories Kit writes are created open to any user.
ENV HOME=/home/sim
RUN mkdir -p /isaac-sim/kit/cache /isaac-sim/kit/logs /isaac-sim/kit/data /home/sim /var/cache/hub \
    && chmod 1777 /isaac-sim/kit/cache /isaac-sim/kit/logs /isaac-sim/kit/data /home/sim /var/cache/hub \
    && chmod 755 /isaac-sim

WORKDIR /sighthound
ENTRYPOINT []
CMD ["sleep", "infinity"]
# The base image's check reads the log of Kit's own app, which this simulator never writes.
HEALTHCHECK NONE

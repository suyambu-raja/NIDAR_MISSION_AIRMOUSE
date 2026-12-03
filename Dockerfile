# =============================================================================
# NIDAR AirMouse — Multi-Stage Dockerfile (Raspberry Pi 5 8GB ARM64 & Simulation)
# =============================================================================
# Target: Raspberry Pi 5 (8GB, ARM64) running Ubuntu 22.04 + ROS 2 Humble
#         (also builds cleanly on x86_64 development hosts for SIMULATION mode).
#
# Jetson/CUDA/TensorRT/PyTorch/OAK-D packages are EXCLUDED from the production
# Raspberry Pi 5 image by default (set INSTALL_NVIDIA_EXTRAS=true only on GPU dev).
# =============================================================================

# ---- Stage 1: Base Runtime (ARM64 / amd64 ROS 2 Humble) ----
FROM ros:humble-ros-base-jammy AS base

ARG INSTALL_NVIDIA_EXTRAS=false
ENV DEBIAN_FRONTEND=noninteractive
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV ROS_DOMAIN_ID=0

# --------------------------------------------------------------------------
# System dependencies: ROS 2 Humble + MAVROS + Nav2 + SLAM + I2C/RPi5 tools
# --------------------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-mavros \
    ros-humble-mavros-extras \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-rosbridge-suite \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-compressed-image-transport \
    ros-humble-vision-msgs \
    ros-humble-diagnostic-msgs \
    ros-humble-rosidl-default-generators \
    ros-humble-rosidl-default-runtime \
    python3-pip \
    python3-opencv \
    python3-psutil \
    python3-smbus \
    i2c-tools \
    wget \
    usbutils \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

# GeographicLib datasets required by MAVROS even in GPS-denied mode
RUN wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh \
    && bash install_geographiclib_datasets.sh \
    && rm install_geographiclib_datasets.sh

# --------------------------------------------------------------------------
# Python dependencies: Raspberry Pi 5 ARM64 production requirements
# --------------------------------------------------------------------------
COPY src/backend/requirements.txt /tmp/backend-requirements.txt
COPY src/backend/requirements-nvidia.txt /tmp/backend-requirements-nvidia.txt
COPY NIDAR-AIR-Mouse-GCS/requirements.txt /tmp/gcs-requirements.txt

RUN pip3 install --no-cache-dir -r /tmp/backend-requirements.txt \
    && pip3 install --no-cache-dir -r /tmp/gcs-requirements.txt \
    && if [ "$INSTALL_NVIDIA_EXTRAS" = "true" ]; then \
         pip3 install --no-cache-dir -r /tmp/backend-requirements-nvidia.txt; \
       fi

WORKDIR /workspace

# ---- Stage 2: Development ----
FROM base AS dev

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-humble-rqt \
    ros-humble-rqt-graph \
    ros-humble-rqt-topic \
    htop \
    nano \
    && rm -rf /var/lib/apt/lists/*

COPY docker-entrypoint.sh /docker-entrypoint.sh
RUN chmod +x /docker-entrypoint.sh

ENTRYPOINT ["/docker-entrypoint.sh"]
CMD ["bash"]

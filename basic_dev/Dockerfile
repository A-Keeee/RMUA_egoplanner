FROM osrf/ros:noetic-desktop-full-focal

# ==========================================
# 1. 基础环境与源配置 (极少变动)
# 功能：替换国内镜像源并配置 ROS 源
# ==========================================
RUN apt-key adv --keyserver keyserver.ubuntu.com --recv-keys F42ED6FBAB17C654 && \
    sed -i 's/archive.ubuntu.com/mirrors.ustc.edu.cn/g' /etc/apt/sources.list && \
    sed -i 's/security.ubuntu.com/mirrors.ustc.edu.cn/g' /etc/apt/sources.list && \
    sh -c '. /etc/lsb-release && echo "deb http://mirrors.ustc.edu.cn/ros/ubuntu/ `lsb_release -cs` main" > /etc/apt/sources.list.d/ros-latest.list'

USER root

# ==========================================
# 2. 重量级系统依赖和 CUDA 安装 (耗时长，极少变动)
# 功能：安装 CUDA 12.2 以及必要的网络和编译工具
# 注意：将其提前可以有效利用 Docker 缓存，避免每次重复下载
# ==========================================
RUN apt update && apt install -y wget gnupg2 ca-certificates software-properties-common && \
    wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i cuda-keyring_1.1-1_all.deb && \
    sed -i 's/developer.download.nvidia.com/developer.download.nvidia.cn/g' /etc/apt/sources.list.d/*cuda*.list && \
    apt update && \
    apt install -y cuda-toolkit-12-2 && \
    rm -f cuda-keyring_1.1-1_all.deb && \
    rm -rf /var/lib/apt/lists/*

# ==========================================
# 3. ROS 和第三方 C++ 依赖安装 (耗时长，极少变动)
# 功能：安装各种建图、视觉、优化等相关的 ROS 包及库
# ==========================================
RUN apt update && apt install -y \
  wget tar git cmake build-essential \
  gfortran \
  cpufrequtils \
  libopenblas-dev liblapack-dev \
  coinor-libipopt-dev \
  python3-catkin-tools \
  ros-noetic-geographic-msgs \
  ros-noetic-tf2-sensor-msgs ros-noetic-tf2-geometry-msgs \
  ros-noetic-image-transport ros-noetic-cv-bridge \
  ros-noetic-pcl-ros ros-noetic-pcl-conversions \
  libopencv-dev ros-noetic-libg2o libsuitesparse-dev net-tools libeigen3-dev libgoogle-glog-dev libarmadillo-dev

# ==========================================
# 4. 配置辅助工具及编译第三方 SDK (耗时长，极少变动)
# ==========================================
# EGO-Planner can benefit from keeping the CPU governor at max frequency.
RUN printf '%s\n' \
  '#!/bin/bash' \
  'set -e' \
  'if ! command -v cpufreq-set >/dev/null 2>&1; then' \
  '  echo "cpufreq-set not found. Install cpufrequtils first." >&2' \
  '  exit 1' \
  'fi' \
  'if cpufreq-set -g performance; then' \
  '  echo "CPU governor set to performance."' \
  'else' \
  '  echo "Could not set CPU governor. Run the container with --privileged, or run sudo cpufreq-set -g performance on the host." >&2' \
  '  exit 0' \
  'fi' \
  > /usr/local/bin/set-cpu-performance && \
  chmod +x /usr/local/bin/set-cpu-performance

# 编译 Livox-SDK
RUN cd /opt && \
    git clone https://gh-proxy.com/https://github.com/Livox-SDK/Livox-SDK.git && \
    cd Livox-SDK && \
    mkdir -p build && cd build && \
    cmake .. && \
    make -j$(nproc) && \
    make install

# ==========================================
# 5. 环境变量声明
# ==========================================
ENV ROS_DISTRO=noetic
ENV PATH="/usr/local/cuda-12.2/bin:${PATH}"
ENV LD_LIBRARY_PATH="/usr/local/cuda-12.2/lib64"
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display

WORKDIR /basic_dev

# ==========================================
# 6. 本地源代码与脚本导入 (频繁变动，必须置于此处)
# 功能：导入项目源码。由于被移到了所有基础环境安装的后方，
# 只有当源码发生改变时，Docker 才只会重新执行第 6 步和第 7 步。
# 前方的 CUDA 和 apt-get 安装都会直接复用 Cache (秒级完成)。
# ==========================================
ADD src /basic_dev/src/
ADD setup.bash /
COPY build_basic_dev_dev.sh /basic_dev/build_basic_dev_dev.sh
COPY waypoint.txt /basic_dev/waypoint.txt

RUN chmod +x /setup.bash

# ==========================================
# 7. 编译工作空间及配置启动项 (依赖源码)
# 功能：基于新拷入的 src 执行 catkin_make/build
# ==========================================
RUN /bin/bash -lc "source /opt/ros/noetic/setup.bash && ./build_basic_dev_dev.sh"

COPY entrypoint.sh /basic_dev/entrypoint.sh
RUN chmod +x /basic_dev/entrypoint.sh

ENTRYPOINT ["/basic_dev/entrypoint.sh"]
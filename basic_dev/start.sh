#!/bin/bash

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

mkdir -p "$SCRIPT_DIR/build" "$SCRIPT_DIR/devel"

if [ -z "$DISPLAY" ]; then
  echo "DISPLAY is empty. Please run this from a desktop session with X11."
  exit 1
fi

echo "Granting local Docker X11 access..."
xhost +local:docker >/dev/null 2>&1 || true

# 1. 检查是否存在同名容器，如果存在则先停止它
if [ "$(docker ps -aq -f name=basic_dev_dev_gui)" ]; then
    echo "Stopping and removing existing container..."
    docker rm -f basic_dev_dev_gui
fi

set_container_cpu_performance() {
  echo "Installing cpufrequtils and setting CPU governor inside Docker..."
  docker exec basic_dev_dev_gui bash -lc '
    set -e
    export DEBIAN_FRONTEND=noninteractive
    if ! command -v cpufreq-set >/dev/null 2>&1; then
      apt update
      apt install -y cpufrequtils
    fi
    cpufreq-set -g performance
    echo "CPU governor set to performance inside Docker."
  '
}

# 启动后台容器（不再在子终端里 stop/rm）
docker run -d --privileged --net host --gpus all --ipc=host \
  --name basic_dev_dev_gui \
  --entrypoint /bin/bash \
  -e DISPLAY="$DISPLAY" \
  -e QT_X11_NO_MITSHM=1 \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$SCRIPT_DIR/src:/basic_dev/src" \
  -v "$SCRIPT_DIR/build:/basic_dev/build" \
  -v "$SCRIPT_DIR/devel:/basic_dev/devel" \
  -v "$SCRIPT_DIR/build_basic_dev_dev.sh:/basic_dev/build_basic_dev_dev.sh" \
  -v "$SCRIPT_DIR/entrypoint.sh:/basic_dev/entrypoint.sh" \
  -v "$SCRIPT_DIR/note/score_pictures:/basic_dev/score_pictures" \
  -v "$SCRIPT_DIR/src/image_solver/model:/basic_dev/model" \
  -v "$SCRIPT_DIR/waypoint.txt:/basic_dev/waypoint.txt" \
  -w /basic_dev \
  basic_dev \
  -c 'source /opt/ros/noetic/setup.bash && tail -f /dev/null'

set_container_cpu_performance

echo "Checking CUDA/GPU visibility inside Docker..."
docker exec basic_dev_dev_gui bash -lc '
    set -e
    nvidia-smi >/dev/null
    nvcc --version >/dev/null
    source /opt/ros/noetic/setup.bash
    if [ -f /basic_dev/devel/setup.bash ]; then
      source /basic_dev/devel/setup.bash
    fi
    if ! rospack find local_sensing_node >/dev/null 2>&1; then
      echo "Warning: local_sensing_node is not found in the current workspace." >&2
      echo "Run /basic_dev/build_basic_dev_dev.sh or build local_sensing_node before using CUDA depth sensing." >&2
    elif [ ! -x /basic_dev/devel/lib/local_sensing_node/pcl_render_node ]; then
      echo "Warning: local_sensing_node exists but pcl_render_node is not built." >&2
      echo "Run: catkin_make -DCATKIN_WHITELIST_PACKAGES=local_sensing_node -DCMAKE_BUILD_TYPE=Release" >&2
    else
      echo "CUDA is visible and local_sensing_node/pcl_render_node is built."
    fi
'

gnome-terminal -- bash -c '
    docker exec -it basic_dev_dev_gui bash -c "
        set -e
        source /opt/ros/noetic/setup.bash
        source /basic_dev/devel/setup.bash
        echo \"Waiting for AirSim IMU topic before enabling simulated time...\"
        until rostopic echo -n 1 /airsim_node/drone_1/imu/imu >/dev/null 2>&1; do
          sleep 0.2
        done
        rosparam set /use_sim_time true
        echo \"AirSim IMU is available. Starting pwm_se3_controller with IMU-driven /clock.\"
        roslaunch pointcloud2_to_livox pointcloud2_to_livox.launch
    ";
	docker stop basic_dev_dev_gui
	docker rm -f basic_dev_dev_gui
	echo "关闭容器成功";
    exec bash
' &
PID1=$!


# gnome-terminal -- bash -c '
#     docker exec -it basic_dev_dev_gui bash -c "
#         source /opt/ros/noetic/setup.bash
#         source /basic_dev/devel/setup.bash
#         roslaunch point_lio mapping_avia.launch
#     ";
# 	docker stop basic_dev_dev_gui
# 	docker rm -f basic_dev_dev_gui
# 	echo "关闭容器成功";
#     exec bash
# ' &
# PID2=$!

gnome-terminal -- bash -c '
    docker exec -it basic_dev_dev_gui bash -c "
        set -e
        source /opt/ros/noetic/setup.bash
        source /basic_dev/devel/setup.bash
        echo \"Waiting for AirSim IMU topic before enabling simulated time...\"
        until rostopic echo -n 1 /airsim_node/drone_1/imu/imu >/dev/null 2>&1; do
          sleep 0.2
        done
        rosparam set /use_sim_time true
        echo \"AirSim IMU is available. Starting pwm_se3_controller with IMU-driven /clock.\"
        rosrun pwm_se3_controller pwm_se3_controller
    ";
	docker stop basic_dev_dev_gui
	docker rm -f basic_dev_dev_gui
	echo "关闭容器成功";
    exec bash
' &
PID5=$!

# gnome-terminal -- bash -c '
#     docker exec -it basic_dev_dev_gui bash -c "
#         source /opt/ros/noetic/setup.bash
#         source /basic_dev/devel/setup.bash
#         rosrun basic_dev odom_capture_t.py
#     ";
# 	docker stop basic_dev_dev_gui
# 	docker rm -f basic_dev_dev_gui
# 	echo "关闭容器成功";
#     exec bash
# ' &
# PID3=$!

# gnome-terminal -- bash -c '
#     docker exec -it basic_dev_dev_gui bash -c "
#         source /opt/ros/noetic/setup.bash
#         source /basic_dev/devel/setup.bash
#         rosrun controller_test keyboard_teleop.py
#     ";
# 	docker stop basic_dev_dev_gui
# 	docker rm -f basic_dev_dev_gui
# 	echo "关闭容器成功";
#     exec bash
# ' &
# PID5=$!

# gnome-terminal -- bash -c '
#     docker exec -it basic_dev_dev_gui bash -c "
#         source /opt/ros/noetic/setup.bash
#         source /basic_dev/devel/setup.bash
#         rosrun pwm_pid_controller pwm_pid_controller
#     ";
# 	docker stop basic_dev_dev_gui
# 	docker rm -f basic_dev_dev_gui
# 	echo "关闭容器成功";
#     exec bash
# ' &
# PID5=$!

gnome-terminal -- bash -c '
    docker exec -it basic_dev_dev_gui bash -c "
        set -e
        source /opt/ros/noetic/setup.bash
        source /basic_dev/devel/setup.bash
        if [ ! -s /basic_dev/waypoint.txt ]; then
          echo \"Missing or empty waypoint file: /basic_dev/waypoint.txt\" >&2
          exit 1
        fi
        echo \"Waiting for AirSim IMU topic before enabling simulated time...\"
        until rostopic echo -n 1 /airsim_node/drone_1/imu/imu >/dev/null 2>&1; do
          sleep 0.2
        done
        rosparam set /use_sim_time true
        echo \"AirSim IMU is available. Starting imu_gps_fusion with IMU-driven /clock.\"
        roslaunch imu_gps_fusion imu_gps_fusion.launch enable_sim_time:=true
    ";
	docker stop basic_dev_dev_gui
	docker rm -f basic_dev_dev_gui
	echo "关闭容器成功";
    exec bash
' &
PID6=$!

gnome-terminal -- bash -c '
    docker exec -it basic_dev_dev_gui bash -c "
        set -e
        source /opt/ros/noetic/setup.bash
        source /basic_dev/devel/setup.bash
        if [ ! -s /basic_dev/waypoint.txt ]; then
          echo \"Missing or empty waypoint file: /basic_dev/waypoint.txt\" >&2
          exit 1
        fi
        echo \"Waiting for AirSim IMU topic before enabling simulated time...\"
        until rostopic echo -n 1 /airsim_node/drone_1/imu/imu >/dev/null 2>&1; do
          sleep 0.2
        done
        rosparam set /use_sim_time true
        echo \"AirSim IMU is available. Starting qianli_v2_planner with IMU-driven /clock.\"
        roslaunch ego_planner qianli_v2_planner.launch use_depth_input:=false
    ";
	docker stop basic_dev_dev_gui
	docker rm -f basic_dev_dev_gui
	echo "关闭容器成功";
    exec bash
' &
PID3=$!

# gnome-terminal -- bash -c '
#     docker exec -it basic_dev_dev_gui bash -c "
#         source /opt/ros/noetic/setup.bash
#         source /basic_dev/devel/setup.bash
#         rosrun image_solver image_solver
#     ";
# 	docker stop basic_dev_dev_gui
# 	docker rm -f basic_dev_dev_gui
# 	echo "关闭容器成功";
#     exec bash
# ' &
# PID5=$!

# gnome-terminal -- bash -c '
#     docker exec -it basic_dev_dev_gui bash -c "
#         set -e
#         source /opt/ros/noetic/setup.bash
#         source /basic_dev/devel/setup.bash

#         if [ ! -s /basic_dev/waypoint.txt ]; then
#           echo \"Missing or empty waypoint file: /basic_dev/waypoint.txt\" >&2
#           exit 1
#         fi

#         echo \"Waiting for AirSim IMU topic before enabling simulated time...\"
#         until rostopic echo -n 1 /airsim_node/drone_1/imu/imu >/dev/null 2>&1; do
#           sleep 0.2
#         done

#         rosparam set /use_sim_time true
#         echo \"AirSim IMU is available. Starting nodes with IMU-driven /clock.\"
#         roslaunch imu_gps_fusion drone_fly.launch start_qianli:=true enable_sim_time:=true
#     ";
# 	docker stop basic_dev_dev_gui
# 	docker rm -f basic_dev_dev_gui
# 	echo "关闭容器成功";
#     exec bash
# ' &
# PID5=$!

# 这里的 exec bash 是为了让终端在命令执行完后保持打开状态，你可以根据需要调整
# 如果你也希望主终端可以进入容器交互，就执行这句：
# docker exec -it basic_dev_dev_gui bash

#!/bin/bash
set -e

source /opt/ros/noetic/setup.bash
source /basic_dev/devel/setup.bash

if [ ! -s /basic_dev/waypoint.txt ]; then
  echo "Missing or empty waypoint file: /basic_dev/waypoint.txt" >&2
  exit 1
fi

echo "Waiting for AirSim IMU topic before enabling simulated time..."
until rostopic echo -n 1 /airsim_node/drone_1/imu/imu >/dev/null 2>&1; do
  sleep 0.2
done

rosparam set /use_sim_time true
echo "AirSim IMU is available. Starting nodes with IMU-driven /clock."

roslaunch imu_gps_fusion drone_fly.launch start_qianli:=true enable_sim_time:=true &
base_pid=$!

cleanup() {
  kill "$base_pid" 2>/dev/null || true
  wait "$base_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

wait -n "$base_pid"

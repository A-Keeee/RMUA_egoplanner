#!/bin/bash

echo "Starting build process for basic_dev ROS workspace..."

echo "Starting build process for basic_dev ROS workspace..."

source /opt/ros/noetic/setup.bash

build_package() {
  local package_name="$1"
  shift

  catkin_make -DCATKIN_WHITELIST_PACKAGES="${package_name}" "$@"
  source ./devel/setup.bash
}

build_package "livox_ros_driver" -j2
build_package "pointcloud2_to_livox" -j2
build_package "pose_utils" -j2
build_package "quadrotor_msgs" -j2
build_package "local_sensing_node" -DCMAKE_BUILD_TYPE=Release -j2
build_package "airsim_ros" -j2
build_package "point_lio" -j2
build_package "pwm_se3_controller" -j2
build_package "plan_env" -j2
build_package "path_searching" -j2
build_package "traj_utils" -j2
build_package "traj_opt" -j2
build_package "ego_planner" -j2
build_package "imu_gps_fusion" -j2

#catkin_make -DCATKIN_WHITELIST_PACKAGES="pwm_se3_controller"

echo "Build complete"

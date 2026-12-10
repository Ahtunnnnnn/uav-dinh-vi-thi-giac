#!/usr/bin/env bash
set -e
bundle="$HOME/uav_kiem_chung/Bo_sua_range_khong_GPS"
python3 "$bundle/kiem_tra_range_khong_gps.py" --truoc-khoi-dong
source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"
cd "$HOME/PX4-Autopilot"
source Tools/simulation/gazebo-classic/setup_gazebo.bash "$PWD" "$PWD/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$PWD:$PWD/Tools/simulation/gazebo-classic/sitl_gazebo-classic:${ROS_PACKAGE_PATH:-}"
export GAZEBO_MODEL_PATH="$HOME/uav_kiem_chung/khong_gps_tu_khoi_dong/models:${GAZEBO_MODEL_PATH:-}"
exec roslaunch "$bundle/mo_phong_khong_gps_range.launch" vehicle:=iris_opt_flow z:=1.0 "sdf:=$HOME/uav_kiem_chung/khong_gps_tu_khoi_dong/iris_opt_flow_no_gps.sdf"

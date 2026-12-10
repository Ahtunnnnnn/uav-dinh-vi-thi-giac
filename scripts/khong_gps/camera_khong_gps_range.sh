#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
exec python3 "$HOME/uav_kiem_chung/camera_velocity_check_sync.py" _send_to_px4:=true /mavros/px4flow/ground_distance:=/mavros/distance_sensor/lidar_down

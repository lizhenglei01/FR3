#!/usr/bin/env bash
# Source this file before using the piano_motion ROS nodes.

source /opt/ros/noetic/setup.bash
source /home/robotpc/wy/robot_arms/flexiv_ros_ws/devel/setup.bash
# --extend is required: without it, this workspace drops the Flexiv workspace
# from CMAKE_PREFIX_PATH and roslaunch cannot find the hardware node.
source /home/robotpc/lsw/flexiv_arm/ros_ws/devel/setup.bash --extend

export ROS_PACKAGE_PATH="/home/robotpc/lsw/flexiv_arm/ros_ws/src:/home/robotpc/wy/robot_arms/flexiv_ros_ws/src:/opt/ros/noetic/share"

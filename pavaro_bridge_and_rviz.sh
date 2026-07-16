#!/bin/bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/whitelist.xml
export ROS_HOME=~/.ros
mkdir -p $ROS_HOME
if [ -d .ros ]; then cp -r /workspace/.ros/* $ROS_HOME/ 2>/dev/null; fi
source /workspace/debug_tool_new/setup.bash
env > /workspace/tmp/a.env
ros2 run pavaro-ros2-bridge pavaro_bridge > /dev/null 2>&1 &

rviz2 -d /workspace/config.rviz
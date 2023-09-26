#!/bin/bash

source /deepway/intergration/install/setup.bash

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/log_sim_config.rviz &

ros2 launch debug_tool_package debug_tool.launch.xml publish_clock:=false publish_obj_marker:=true 

pkill -f rviz2
pkill -f planning_debug
pkill -f control_debug

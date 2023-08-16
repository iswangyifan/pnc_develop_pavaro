#!/bin/bash

source /deepway/intergration/install/setup.bash

control_mode="control_mode:=k" # p(perfect_control), k(kinematics_control) or t(torque_control)

if [[ $# -gt 0 ]] 
 then
 if [[ $1 == "-p" ]]
  then
       control_mode="control_mode:=p"
 fi
fi

use_sim_time="use_sim_time:=true" # true or false

publish_em_obs="publish_em_obs:=false" # true or false

if [[ $# -gt 0 ]] 
 then
 if [[ $1 == "-ppnc" ]]
  then
       publish_em_obs="publish_em_obs:=true"
 fi
fi

ros2 bag record -a -o /deepway/asw/swcs/algorithm/pnc/bag/`date +"%Y%m%d-%H-%M-%S"` &

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

sleep 1

ros2 launch dynamic_model_simulator dynamic_model_simulator.launch.xml $control_mode $use_sim_time &

ros2 launch perception_simulator perception_simulator.launch.xml $use_sim_time $publish_em_obs &

ros2 launch emlanes_simulator emlanes_simulator.launch.xml $use_sim_time &

if [[ $# -gt 0 ]] 
 then
 if [[ $1 == "-p" ]]
  then
       ros2 launch planning planning.launch.xml $use_sim_time &
 elif [[ $1 == "-c" ]]
  then
       ros2 launch control control.launch.xml $use_sim_time &
 elif [[ $1 == "-pnc" ]]
  then
       ros2 launch planning planning.launch.xml $use_sim_time &
       ros2 launch control control.launch.xml $use_sim_time &
 elif [[ $1 == "-ppnc" ]]
  then
       ros2 launch planning planning.launch.xml $use_sim_time &
       ros2 launch control control.launch.xml $use_sim_time &
       ros2 launch prediction prediction.launch.xml $use_sim_time &
 fi
fi

ros2 launch debug_tool debug_tool.launch.xml

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
pkill -f emlanes_simulat
pkill -f planning
pkill -f planning_debug
pkill -f control_debug
pkill -f control_node
pkill -f prediction
pkill -f rosbag

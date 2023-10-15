#!/bin/bash

is_trailer="is_trailer:=false"

control_mode="control_mode:=k" # p(perfect_control), k(kinematics_control) or t(torque_control)

if [[ $# -gt 0 ]] 
 then
	if [[ $1 == "-p" ]]
		then
			control_mode="control_mode:=p"
	fi
fi

use_sim_time="use_sim_time:=true" # true or false

publish_clock="publish_clock:=true" # true or false

publish_em_obs="publish_em_obs:=false" # true or false

if [[ $# -gt 0 ]] 
 then
	if [[ $1 == "-ppnc" ]]
		then
			publish_em_obs="publish_em_obs:=true"
	elif [[ $1 == "-pre" ]]
		then
			publish_em_obs="publish_em_obs:=true"
	fi
fi

# local source and setup

source /deepway/integration/install/setup.bash

source_cmd="source /deepway/integration/install/setup.bash;"

ros2 bag record -a -x /clock -o /deepway/asw/swcs/algorithm/pnc/bag/`date +"%Y%m%d-%H-%M-%S"` &

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

sleep 1

ros2 launch dynamic_model_simulator_package dynamic_model_simulator.launch.xml $control_mode $use_sim_time $is_trailer&

ros2 launch perception_simulator_package perception_simulator.launch.xml $use_sim_time $publish_em_obs &

# ros2 launch emlanes_simulator_package emlanes_simulator.launch.xml $use_sim_time &

if [[ $# -gt 0 ]]                 
	then
	if [[ $1 == "-p" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml $use_sim_time" &
	elif [[ $1 == "-c" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml $use_sim_time" &
	elif [[ $1 == "-pnc" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml $use_sim_time" &
			terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml $use_sim_time" &
	elif [[ $1 == "-ppnc" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml $use_sim_time" &
			terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml $use_sim_time" &
			terminator --new-tab -x bash -c "$source_cmd ros2 launch prediction_package prediction.launch.xml $use_sim_time" &
	elif [[ $1 == "-pre" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch prediction_package prediction.launch.xml $use_sim_time" &
	fi
fi

ros2 launch debug_tool_package debug_tool.launch.xml $control_mode $publish_clock &

# product source and setup
# source_product_cmd="source /deepway/integration_product/install/setup.bash;"
# terminator --new-tab -x bash -c "$source_product_cmd ros2 launch em_executor_pkg em_lane.launch.xml $use_sim_time"
source /deepway/integration_product/install/setup.bash
ros2 launch em_executor_pkg em_lane.launch.xml $use_sim_time

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
pkill -f emlanes_simulat
pkill -f planning
pkill -f planning_debug
pkill -f control_debug
pkill -f control_node
pkill -f prediction
pkill -f rosbag2_reco

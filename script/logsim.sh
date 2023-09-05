#!/bin/bash

source /deepway/intergration/install/setup.bash

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

prediction_remap="/perception/em/obstacles:=/origin/perception/em/obstacles
                  /prediction/viz/object:=/prediction/viz/object"

planning_remap="/pnc/planning:=/origin/pnc/planning
                /pnc/debug_marker:=/origin/pnc/debug_marker"

control_remap="/pnc/control:=/origin/pnc/control
               control/predicted_trajectory_topic:=origin/control/predicted_trajectory_topic"

debug_tool_remap="/debug_tool/viz/ego_model:=/origin/debug_tool/viz/ego_model 
                  /debug_tool/planning_overlay:=/origin/debug_tool/planning_overlay
                  /debug_tool/chassis_overlay:=/origin/debug_tool/chassis_overlay"
                  
remap="/test_topic:=/origin/test_topic"
        
bag_dir=""

play_speed=1.0

while [ $# -gt 0 ]; do
        case $1 in
                --bag)
                        bag_dir=$2
                        echo "bag dir is ${2}"
                        shift 2;
                        ;;
                -b)
                        bag_dir=$2
                        echo "bag dir is ${2}"
                        shift 2;
                        ;;
                -pre)
                        ros2 launch prediction_package prediction.launch.xml use_sim_time:=true &
                        remap="$remap $prediction_remap"
                        shift 1;
                        ;;
                -p)
                        ros2 launch planning_package planning.launch.xml use_sim_time:=true &
                        ros2 launch debug_tool_package debug_tool.launch.xml control_mode:=p publish_clock:=false &
                        remap="$remap $planning_remap $debug_tool_remap"
                        shift 1;
                        ;;
                -c)
                        ros2 launch control_package control.launch.xml use_sim_time:=true &
                        ros2 launch debug_tool_package debug_tool.launch.xml control_mode:=k publish_clock:=false &
                        remap="$remap $control_remap $debug_tool_remap"
                        shift 1;
                        ;;
                -pnc)
                        ros2 launch planning_package planning.launch.xml use_sim_time:=true &
                        ros2 launch control_package control.launch.xml use_sim_time:=true &
                        ros2 launch debug_tool_package debug_tool.launch.xml control_mode:=k publish_clock:=false &
                        remap="$remap $planning_remap $control_remap $debug_tool_remap"
                        shift 1;
                        ;;
                -ppnc)
                        ros2 launch planning_package planning.launch.xml use_sim_time:=true &
                        ros2 launch control_package control.launch.xml use_sim_time:=true &
                        ros2 launch prediction_package prediction.launch.xml use_sim_time:=true &
                        ros2 launch debug_tool_package debug_tool.launch.xml control_mode:=k publish_clock:=false &
                        remap="$remap $planning_remap $control_remap $prediction_remap $debug_tool_remap"
                        shift 1;
                        ;;        
                -r)
                        play_speed=$2
                        echo "play speed is ${2}"
                        shift 2;
                        ;;
                -rate)
                        play_speed=$2
                        echo "play speed is ${2}"
                        shift 2;
                        ;;
                # )
        esac
done

bag_topics=""
while read line
do      
        if [[ ${line:0:5} == "name:" ]]
        then
                if [[ ${line:0:12} != "name: /clock" ]]
                then
                        bag_topics="$bag_topics ${line#*:}"
                fi
        fi
done < $bag_dir/metadata.yaml

ros2 bag play $bag_dir --topic $bag_topics --clock --remap $remap -r $play_speed

pkill -f rviz2
pkill -f planning_debug
pkill -f control_debug
pkill -f planning
pkill -f control
pkill -f prediction
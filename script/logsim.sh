#!/bin/bash
export DEEPWAY_LOG_SERVERITY=DEBUG

rm -rf /deepway/core/*
rm -rf /deepway/log/*

core_dir=/deepway/core
[ ! -d ${core_dir} ] && mkdir -p ${core_dir}
ulimit -c unlimited
sudo sysctl -w kernel.core_pattern=${core_dir}/core.%e.%p
echo "If coredump happens, core file will writing to \
			"${core_dir}", file name start with 'core.'"

source /deepway/integration/install_x86/setup.bash

source_cmd="source /deepway/integration/install_x86/setup.bash;"

# ros2 bag record -a -x /clock -o /deepway/asw/swcs/algorithm/pnc/bag/`date +"%Y%m%d-%H-%M-%S"` &

prediction_remap="/perception/em/prediction:=/origin/perception/em/prediction"
pred_lead_veh_remap="/perception/em/predictionleadervehicle:=/origin/perception/em/predictionleadervehicle"

planning_remap="/pnc/planning:=/origin/pnc/planning
                /pnc/debug_marker:=/origin/pnc/debug_marker_drop
                /pnc/ref_lines:=/origin/pnc/ref_lines"

control_remap="/pnc/control:=/origin/pnc/control
               /pnc/control/predicted_trajectory_topic:=/origin/pnc/control/predicted_trajectory_topic
               /pnc/control_debug:=/origin/pnc/control_debug"

debug_tool_remap="/debug_tool/viz/ego_model:=/origin/debug_tool/viz/ego_model
                  /debug_tool/viz/em_lanes:=/origin/debug_tool/viz/em_lanes
                  /debug_tool/viz/vld:=/origin/debug_tool/viz/vld
                  /debug_tool/chassis_overlay:=/origin/debug_tool/chassis_overlay
                  /debug_tool/planning_overlay:=/origin/debug_tool/planning_overlay
                  /debug_tool/control_overlay:=/origin/debug_tool/control_overlay
                  /debug_tool/perception/viz/object:=/origin/debug_tool/perception/viz/object
                  /debug_tool/prediction/viz/traj:=/origin/debug_tool/prediction/viz/traj
                  /debug_tool/viz/planning_debug:=/origin/debug_tool/viz/planning_debug
                  /debug_tool/viz/routing:=/origin/debug_tool/viz/routing"
                 
remap=$debug_tool_remap
        
bag_dir=""

start_offset=0.00001

loop=""

control_mode="control_mode:=r"

prediction_cmd=false
control_cmd=false
planning_cmd=false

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
      prediction_cmd=true
      remap="$remap $prediction_remap $pred_lead_veh_remap"
      shift 1;
      ;;
    -p)
      planning_cmd=true
      remap="$remap $planning_remap"
      shift 1;
      ;;
    -c)
      control_cmd=true
      remap="$remap $control_remap"
      shift 1;
      ;;
    -pnc)
      planning_cmd=true
      control_cmd=true
      remap="$remap $planning_remap $control_remap"
      shift 1;
      ;;
    -ppnc)
      prediction_cmd=true
      planning_cmd=true
      control_cmd=true
      remap="$remap $planning_remap $control_remap $prediction_remap $pred_lead_veh_remap"
      shift 1;
      ;;        
    -r)
      play_speed=$2
      echo "play speed is ${2}"
      shift 2;
      ;;
    --rate)
      play_speed=$2
      echo "play speed is ${2}"
      shift 2;
      ;;
    -s)
      start_offset=$2
      echo "play start_offset is ${2}"
      shift 2;
    ;;
    --start_offset)
      start_offset=$2
      echo "play start_offset is ${2}"
      shift 2;
    ;;
    -l)
      echo "play bag in loop"
      loop="-l"
      shift 1;
    ;;
    *)
      echo "unknown option: $1"
      exit
      ;;
  esac
done

if [[ $bag_dir == "" ]]
  then
    echo "bag_dir null !"
    exit 
fi

if [ ! -d $bag_dir ]
  then
    echo "$bag_dir no such directory !"
    exit 
fi

bag_topics=""
while read line
do      
  if [[ ${line:0:5} == "name:" ]]
    then
      if [[ ${line:0:12} != "name: /clock" && ${line:0:29} != "name: /data_interface/sensor/" ]]
        then
          bag_topics="$bag_topics ${line#*:}"
      fi
  fi
done < $bag_dir/metadata.yaml

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

if [ $prediction_cmd == true ]
  then
    pred_traj_marker=false
    terminator --new-tab -x bash -c "$source_cmd ros2 launch em_executor_pkg em_executor.launch.xml use_sim_time:=true" &
    # terminator --new-tab -x bash -c "$source_cmd ros2 launch em_executor_pkg em_executor.launch.xml use_sim_time:=true" &
    # ros2 launch prediction_package prediction.launch.xml use_sim_time:=true &
fi

if [ $control_cmd == true ]
  then
    control_mode="control_mode:=p"
    terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml use_sim_time:=true" &
    echo "control!"
fi

if [ $planning_cmd == true ]
  then
    control_mode="control_mode:=p"
    terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml use_sim_time:=true" &
fi

ros2 launch debug_tool_package debug_tool.launch.xml $control_mode publish_clock:=false use_sim_time:=true&

ros2 bag play $bag_dir --topic $bag_topics --clock --remap $remap -r $play_speed --start-offset $start_offset $loop

pkill -f rviz2
pkill -f planning_debug
pkill -f control_debug
pkill -f planning
pkill -f control
pkill -f prediction

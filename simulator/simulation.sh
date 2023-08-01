source ../../../install/setup.bash

if [[ $# -gt 0 ]] 
then
 if [[ $1 == "-p" ]]
 then
        sim_mode="sim_mode:=p"
 else
        sim_mode="sim_mode:=pnc"
 fi
fi

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

ros2 launch dynamic_model_simulator dynamic_model_simulator.launch.py $sim_mode &

ros2 launch perception_simulator perception_simulator.launch.py &

ros2 launch hdmap_server_simulator hdmap_server_simulator.launch.py &

if [[ $# -gt 0 ]] 
 then
 if [[ $1 == "-p" ]]
  then
       ros2 launch planning planning.launch.py &
 elif [[ $1 == "-c" ]]
  then
       ros2 launch control control.launch.py &
 elif [[ $1 == "-pnc" ]]
  then
       ros2 launch planning planning.launch.py &
       ros2 launch control control.launch.py &
 fi
fi

sleep 1

ros2 param set /hdmap_server_simulator use_sim_time true &
ros2 param set /perception_simulator use_sim_time true &
ros2 param set /dynamic_model_simulator use_sim_time true &
ros2 param set /planning use_sim_time true &

ros2 launch debug_tool debug_tool.launch.py

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
pkill -f hdmap
pkill -f planning
pkill -f planning_debug
pkill -f control_debug
pkill -f control

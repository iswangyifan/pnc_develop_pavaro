source ../../../install/setup.bash

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

sleep 1

ros2 launch dynamic_model_simulator dynamic_model_simulator.launch.py &

ros2 launch perception_simulator perception_simulator.launch.py 
#&

#ros2 launch debug_tool debug_tool.launch.py

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
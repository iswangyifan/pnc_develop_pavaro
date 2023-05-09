source ../../../install/setup.bash

ros2 launch dynamic_model_simulator dynamic_model_simulator.launch.py &

ros2 launch perception_simulator perception_simulator.launch.py &

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz 

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
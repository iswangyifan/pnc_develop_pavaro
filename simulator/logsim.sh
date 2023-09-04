#!/bin/bash

source /deepway/intergration/install/setup.bash

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

sleep 1

topics="/localization/output

        /map/routing

        /perception/em/prediction
        /perception/em/obstacles
        /perception/em/trailer_angle
        /perception/em/lanes    

        /data_interface/chassis/wheel_speed 
        /data_interface/chassis/vehicle_speed
        /data_interface/chassis/throttle
        /data_interface/chassis/steer
        /data_interface/chassis/gear
        /data_interface/chassis/brake
        /data_interface/chassis/vehicle_body

        /dynamic_model/planning_overlay
        /dynamic_model/chassis_overlay 
        /dynamic_model/viz/ego_model
        
        /tf
        /tf_static
        /perception_node/viz/object
        /rviz_deepway_panel/viz/destination
        /hdmap/viz/hdmap_marker
        /pnc/destination
        /prediction/viz/object"

ros2 bag play *** --topics $topics --clock  
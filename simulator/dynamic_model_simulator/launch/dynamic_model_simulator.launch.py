import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

import sys

sim_mode = ""
sim_mode_arg = ""
try:
 sim_mode_arg = sys.argv[4]
except Exception as e:
  print("Input Error",e)
if sim_mode_arg=="sim_mode:=p":
  sim_mode="p"
else:
  sim_mode="pc"

def generate_launch_description():
  config = os.path.join(
    get_package_share_directory("dynamic_model_simulator"),
    "configs",
    "simulator",
    "simulator.yaml"
  )
  
  return LaunchDescription([
    Node(
      package='dynamic_model_simulator',
      executable='dynamic_model_simulator_node',
      parameters=[{config},{'sim_mode':sim_mode}]
    )
  ])
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
  config = os.path.join(
    get_package_share_directory("hdmap_server_simulator"),
    "configs",
    "simulator",
    "simulator.yaml"
  )
  
  return LaunchDescription([
    Node(
      package='hdmap_server_simulator',
      executable='hdmap_server_simulator_node',
      parameters=[config]
    )
  ])
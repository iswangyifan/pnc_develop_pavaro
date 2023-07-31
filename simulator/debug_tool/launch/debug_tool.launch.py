import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
  config = os.path.join(
    get_package_share_directory("debug_tool"),
    "configs",
    "simulator",
    "simulator.yaml"
  )

  return LaunchDescription([
    Node(
      package='debug_tool',
      executable='planning_debug_tool_node',
      parameters=[config]
    ),
    Node(
      package='debug_tool',
      executable='control_debug_tool_node',
      parameters=[config]
    )
  ])
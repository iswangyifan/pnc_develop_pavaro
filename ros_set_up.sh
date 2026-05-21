export ROS_HOME=~/.ros

mkdir -p $ROS_HOME

if [ -d .ros ]; then cp -r /workspace/.ros/* $ROS_HOME/ 2>/dev/null; fi

source /workspace/debug_tool_new/setup.bash
#!/bin/bash

export DEEPWAY_LOG_SERVERITY=DEBUG

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
pkill -f emlanes_simulat
pkill -f em_lane_node
pkill -f planning
pkill -f planning_debug
pkill -f control_debug
pkill -f control_node
pkill -f prediction
pkill -f rosbag2_reco
pkill -f routing
rm -rf /deepway/core/*
rm -rf /deepway/log/*

core_dir=/deepway/core
[ ! -d ${core_dir} ] && mkdir -p ${core_dir}
ulimit -c unlimited
sudo sysctl -w kernel.core_pattern=${core_dir}/core.%e.%p
echo "If coredump happens, core file will writing to \
			"${core_dir}", file name start with 'core.'"

is_trailer="is_trailer:=false"

control_mode="control_mode:=p" # p(perfect_control), k(kinematics_control) or t(torque_control)

if [[ $# -gt 0 ]] 
 then
	if [[ $1 == "-p" ]]
		then
			control_mode="control_mode:=p"
	fi
fi

use_sim_time="use_sim_time:=true" # true or false

publish_clock="publish_clock:=true" # true or false

publish_pred_traj="publish_pred_traj:=true"

platoon_mode="platoon_mode:=false"
lead_vehicle_cruise_speed="lead_vehicle_cruise_speed:=8.0"

use_map_engine="true"

map_name="map"  #"map_wuhan"

if [ $use_map_engine == "false" ];then
  default_loc="x:=79.8727 y:=-34.3851 heading:=-1.5852659"
else
# default_loc="x:=523899.2959292396 y:=4303104.423089111 heading:=-0.934914"
# default_loc="x:=524011.82155045331455767 y:=4302676.5500524677336216 heading:=-0.194098066" # 外环起点
#default_loc="x:=471470.5525 y:=4399963.1239 heading:=3.081047"  # 编队考试通州，长直道
#default_loc="x:=471144.4852 y:=4398421.5593 heading:=0.0360236"  # 编队考试通州，弯道
# default_loc="x:=471374.858 y:=4399615.788 heading:=3.20"  # 编队考试通州, 智能路直路起点
default_loc="x:=471448.31 y:=4398714.67 heading:=3.20"  # 编队考试通州, 智能路直路中间 
# default_loc="x:=471468.4220 y:=4398422.9253 heading:=3.20"  # 编队考试通州, 智能路接近终点


# 加偏
# 合肥
# default_loc="x:=519341.8198 y:=3505946.2137 heading:=0.017" # 合肥演示路线 西门演示起点
# default_loc="x:=519570.99 y:=3507003.46 heading:=-2.20" # 合肥演示路线 西北角西向东
# default_loc="x:=520556.95 y:=3506477.53 heading:=-1.99" # 合肥演示路线 东北角西向东
# default_loc="x:=520790.07 y:=3505947.33 heading:=-3.14" # 合肥演示路线 东侧北向南
# default_loc="x:=520743.66 y:=3504820.99 heading:=1.57" # 合肥演示路线 南侧东向西
# default_loc="x:=519913.084 y:=3504822.71 heading:=1.57" # 合肥演示路线 南侧东向西
# default_loc="x:=519509.07 y:=3504897.73 heading:=0.16" # 合肥演示路线 s西南角南向北
# default_loc="x:=519357.846 y:=3505780.580 heading:=0.17" # 合肥演示路线 西侧南向北
# default_loc="x:=519409.446 y:=3505497.035 heading:=0.16" # 合肥演示路线 西侧 靠边停车点
# 高速
# default_loc="x:=553699.384 y:=4329953.076 heading:=1.217859" # 高速演示路线
# default_loc="x:=547545.552 y:=4331320.890 heading:=0.82" # 高速演示路线  四车道
# default_loc="x:=551690.92460213 y:=4330331.68044003751128912 heading:=-1.5837387411273545" # 高速演示路线,返程
# default_loc="x:=553369.049 y:=4323931.133 heading:=1.3654988" # 塘沽1
# default_loc="x:=550695.343 y:=4324543.792 heading:=1.177" # 塘沽2
# default_loc="x:=540823.755 y:=4328014.251 heading:=1.392" # 塘沽3 2变4路段
# default_loc="x:=481813.639 y:=4381500.798 heading:=-2.34022" # 廊坊

# 未加偏
# default_loc="x:=518820.209 y:=3506160.983 heading:=0.017" # 合肥演示路线 西门 演示起点
# default_loc="x:=519205.985 y:=3507109.252 heading:=-2.14" # 合肥演示路线 西北角西向东
# default_loc="x:=519957.413 y:=3506730.978 heading:=-1.99" # 合肥演示路线 东北角西向东
# default_loc="x:=520271.798 y:=3505563.726 heading:=-3.14" # 合肥演示路线 东侧北向南
# default_loc="x:=520073.30 y:=3505038.22 heading:=1.57" # 合肥演示路线 南侧东向西
# default_loc="x:=519809.107 y:=3505037.998 heading:=1.57" # 合肥演示路线 南侧东向西
# default_loc="x:=518967.055 y:=3505250.814 heading:=0.16" # 合肥演示路线 西南角南向北
# default_loc="x:=518873.08 y:=3505776.91 heading:=0.179" # 合肥演示路线 西侧南向北
# default_loc="x:=518834.58 y:=3506004.89 heading:=0.17" # 合肥演示路线 西门路口
# default_loc="x:=568966.168 y:=4320368.359 heading:=0.22" # 保税区演示路线起点
# default_loc="x:=568636.253 y:=4321790.612 heading:=0.23" # 保税区演示路线路口右转
# default_loc="x:=568714.4082 y:=4323731.8813 heading:=1.143721" # 9号路起点
# default_loc="x:=565440.55 y:=4325192.22 heading:=1.149352" # 9号路 应急车道起点
# default_loc="x:=564089.43 y:=4325757.85 heading:=-1.99" # 9号路 出匝道
# default_loc="x:=567664.835 y:=4324171.539 heading:=-1.992" # 9号路 西向东最后一段
# default_loc="x:=570304.27 y:=4318074.08 heading:=-3.08" # European Road 
# default_loc="x:=570809.87 y:=4316219.25 heading:=-2.73" # European Road 应急车道前
# default_loc="x:=570895.29 y:=4314759.42 heading:=-3.34" # European Road 南端右转弯
# default_loc="x:=570023.50 y:=4317435.07 heading:=0.22" # Asia Road
# default_loc="x:=470803.15541 y:=4399269.8108205 heading:=0.0477871141044" # 通州测试场右一车道起点
# default_loc="x:=470799.90 y:=4399264.94 heading:=0.0477871141044" # 通州测试场右二车道起点
#   default_loc="x:=470857.75 y:=4399531.39 heading:=-3.056" # 通州测试场直道起点右一车道
# default_loc="x:=470863.57 y:=4399542.19 heading:=-3.056" # 通州测试场直道起点右三车道
# default_loc="x:=470866.32 y:=4399553.11 heading:=-3.056" # 通州测试场直道起点右四车道
# default_loc="x:=523175.08021148707484826 y:=4303202.90602174960076809 heading:=-2.525107452" # 动态广场起点
# default_loc="x:=523449.40894955198746175 y:=4303710.24387155659496784 heading:=-2.37211189" # 隧道起点
# default_loc="x:=523592.1409770185709931 y:=4303320.42097348812967539 heading:=-0.035866516" # 隧道起点（环岛附近）
# default_loc="x:=224761.0440 y:=3369621.3291  heading:=-1.22738534177"  # 武汉测试场
# default_loc="x:=223899.058 y:=3369191.945 heading:=3.0145850404775"  # 武汉外场
# default_loc="x:=521917.58004594146 y:=4302890.513278802 heading:=0.6322"  # zhongsheng_road_south_right_first_lane
# default_loc="x:=521959.9788526079 y:=4302827.901065848 heading:=0.6960498193834321"  # zhongsheng_road_south_right_second_lane
# default_loc="x:=519740.30785024 y:=4305951.742162 heading:=-2.622218"  # zhongsheng_road_north_right_first_lane
# default_loc="x:=519746.28680591733 y:=4305947.937103186 heading:=-2.583683904175592"  # zhongsheng_road_north_right_seond_lane

fi

if [[ $# -gt 0 ]] 
 then
	if [[ $1 == "-ppnc" ]]
		then
			publish_pred_traj="publish_pred_traj:=false"
	elif [[ $1 == "-pre" ]]
		then
			publish_pred_traj="publish_pred_traj:=false"
	fi
fi

source /deepway/integration/install_x86/setup.bash

source_cmd="source /deepway/integration/install_x86/setup.bash;"

# ros2 bag record -a -x /clock -o /deepway/asw/swcs/algorithm/pnc/bag/`date +"%Y%m%d-%H-%M-%S"` &

rviz2 -d $(ros2 pkg prefix rviz_deepway_panel)/share/rviz_deepway_panel/rviz_config/config.rviz &

sleep 1

ros2 launch dynamic_model_simulator_package dynamic_model_simulator.launch.xml $control_mode $use_sim_time $is_trailer $default_loc map_name:=$map_name &

ros2 launch perception_simulator_package perception_simulator.launch.xml $use_sim_time $publish_pred_traj $platoon_mode $lead_vehicle_cruise_speed $default_loc use_map_engine:=$use_map_engine map_name:=$map_name &

if [[ $# -gt 0 ]]                 
	then
	if [[ $1 == "-p" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml $use_sim_time" &
			# ros2 launch planning_package planning.launch.xml $use_sim_time &
	elif [[ $1 == "-c" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml $use_sim_time" &
			# ros2 launch control_package control.launch.xml $use_sim_time &
	elif [[ $1 == "-pnc" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml $use_sim_time" &
			terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml $use_sim_time" &
			# ros2 launch planning_package planning.launch.xml $use_sim_time &
			# ros2 launch control_package control.launch.xml $use_sim_time &
	elif [[ $1 == "-ppnc" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch planning_package planning.launch.xml $use_sim_time" &
			terminator --new-tab -x bash -c "$source_cmd ros2 launch control_package control.launch.xml $use_sim_time" &
			terminator --new-tab -x bash -c "$source_cmd ros2 launch prediction_package prediction.launch.xml $use_sim_time" &
			# ros2 launch planning_package planning.launch.xml $use_sim_time &
			# ros2 launch control_package control.launch.xml $use_sim_time &
			# ros2 launch prediction_package prediction.launch.xml $use_sim_time &
	elif [[ $1 == "-pre" ]]
		then
			terminator --new-tab -x bash -c "$source_cmd ros2 launch prediction_package prediction.launch.xml $use_sim_time" &
			# ros2 launch prediction_package prediction.launch.xml $use_sim_time &
	fi
fi

ros2 launch debug_tool_package debug_tool.launch.xml $control_mode $publish_clock &

if [ $use_map_engine == "false" ];then
	ros2 launch emlanes_simulator_package emlanes_simulator.launch.xml $use_sim_time 
else
	# source /deepway/integration/install_x86/setup.bash
	ros2 launch em_executor_pkg em_lane_track.launch.xml $use_sim_time
fi

pkill -f dynamic_mode
pkill -f perception_simu
pkill -f rviz2
pkill -f emlanes_simulat
pkill -f em_lane_node
pkill -f planning
pkill -f planning_debug
pkill -f control_debug
pkill -f control_node
pkill -f prediction
pkill -f rosbag2_reco
pkill -f routing

# PNC Project

- `planning`和`control`放在`PNC`项目内，`infra`和`protos`做为公用。
- gflags CMake构建：https://gflags.github.io/gflags/#cmake

## 1. simulation.sh
simulation.sh脚本用来启动PnC仿真。  
该脚本会启动必要的仿真相关节点，包括dynamic_model,emlanes_simulator,perception_simulator  
会启动前端交互界面rviz。  
会自动录bag。  
### 1.1 输入参数说明如下表所示

| 参数|启动项|控制方式|
|:- |:- |:-|
|-p|simulator + planning|完美控制|
|-c|simulator + control|动力学控制|
|-pnc|simulator + control + planning|默认动力学控制|
|-pre|simulator + prediction|默认动力学控制|
|-ppnc|simulator + control + planning + prediction|默认动力学控制|

### 1.2 挂车的使用
脚本中参数is_trailer，决定否使用挂车。  
默认false  
true：使用挂车  
false：不适用挂车
### 1.3 控制模式的修改 
脚本中参数control_mode, 决定使用哪种控制方式。  
默认k  
k: kinematics_control  
p: perfect_control  
t: torque_control  
### 1.4 仿真时间的使用 
脚本中参数use_sim_time，决定是否使用仿真时间  
默认true  
true：使用仿真时间  
false： 不使用仿真时间  

***使用示例***
```bash
bash simulation.sh -pnc
```
## 2. logsim.sh
logsim.sh脚本实现bag数据回放，使用参数如下表

|参数|说明|
|:-|:-|
|--bag|回放bag路径|
|-b|同上|
|-pre|启动prediction|
|-p|启动planning|
|-c|启动control|
|-pnc|启动control + planning|
|-ppnc|启动control + planning + prediction|
|-r|设置回放速率|
|--rate|同上|
|-s|设置播放起点|
|--start_offset|同上|

**注意：**  
*（1）若输入不可识别参数，将直接退出；  
（2）若bag路径不存在，将直接退出,bag路径可以用相对路径，也可以是绝对路径，相对路径为当前启动Terminal路径为基准；  
（3）多个参数之间空格分开，-pre,-p,-c,-pnc,-ppnc参数只选其一，--rate,-r只选其一，--bag,-b只选其一；  
（4）可使用空格键控制仿真暂停/继续，在仿真过程中可使用方向键上/下动态整仿真速率，暂停状态下可使用方向键右逐帧仿真；  
（5）-p,-c,-pnc,-ppnc模式下启动了debug_tool，此时rviz上文字信息，车体模型均由算法实时产生显示，其他情况下，显示数据为bag内容；  
（6）当启动prediction，planning，control，debug_tool相关节点后，节点对应bag中产生的数据在数据回放时将会被重映射，避免与当前算法产生的数据混淆，重映射规则：/topic_name:=/origin/topic_name;*

***使用示例***
```bash
bash logsim.sh -b  ../bag/20230906-10-44-58 -p -s 50 -r 1.5
```

## 3. deploy.sh
deploy.sh脚本用来从调试本拷贝产出到域控，输入参数说明如下表  

| 参数|拷贝项|
|:- |:- |
|-con|pnc_configs_package|
|-c|control_package|
|-p|planning_package|
|-pnc|configs control and planning packages|
|-pre|prediction_package|
|-ppnc|all 4 package|

**注意：**   
*（1）目前仅支持在docker外部使用；     
（2）使用前需要安装如下指令,若已安装，则忽略：    
sudo apt-get install iputils-ping expect sshpass  
(3)需要将脚本拷贝到与integration同级目录运行*    

***使用示例***
```bash
bash deploy.sh -pnc
```

## 4. rviz.sh
实车调试可视化界面。  

***使用示例***
```bash
bash rviz.sh
```
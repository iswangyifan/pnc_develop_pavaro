# Simulation启动脚本说明文档

L4 PnC仿真工具链启动脚本在pnc/script/目录下，支持两种仿真方式，常规仿真与数据回放仿真，启动脚本分别为simulation.sh和logsim.sh

# 1 常规仿真

启动脚本为simulation.sh

启动脚本参数如下表

|  参数  |  含义  |
| --- | --- |
|  \-pre  |  启动prediction + 其他仿真节点  |
|  \-p  |  启动planning  + 其他仿真节点  |
|  \-c  |  启动control  + 其他仿真节点  |
|  \-pnc  |  启动planning control + 其他仿真节点  |
|  \-ppnc  |  启动prediction planning control  + 其他仿真节点  |
|  无参数  |  其他仿真节点  |

注意：

（1）其他仿真节点：录bag节点 rviz2 dynamic\_model perception emlanes debug\_tool

（2）仿真启动时有几个关键的参数，可根据需要自行修改simulation.sh，如下表

|  参数  |  说明  |
| --- | --- |
|  is\_trailer  |  是否使用挂车，默认false  |
|  control\_mode  |  控制方式p,k,t 默认k  |
|  use\_sim\_time  |  是否使用仿真时间，默认true  |
|  publish\_clock  |  是否发送仿真时间clock，默认true  |
|  publish\_em\_obs  |  是否发送供prediction仿真时的障碍物，默认false  |

# 2 数据回放仿真

启动脚本为logsim.sh

启动脚本参数如下表

|  参数  |  含义  |
| --- | --- |
|  \--bag  |  指定数据回放具体的bag路径  |
|  \-b  |  同--bag  |
|  \--rate  |  指定仿真速率  |
|  \-r  |  同--rate  |
|  \-pre  |  启动prediction  |
|  \-p  |  启动planning debug\_tool  |
|  \-c  |  启动control debug\_tool  |
|  \-pnc  |  启动planning  control debug\_tool  |
|  \-ppnc  |  启动prediction planning control debug\_tool  |

注意：

（1）若输入不可识别参数，将直接退出；

（2）若bag路径不存在，将直接退出,bag路径可以用相对路径，也可以是绝对路径，相对路径为当前启动Terminal路径为基准；

（3）多个参数之间空格分开，-pre,-p,-c,-pnc,-ppnc参数只选其一，--rate,-r只选其一，--bag,-b只选其一；

（4）可使用空格键控制仿真暂停/继续，在仿真过程中可使用方向键上/下动态整仿真速率，暂停状态下可使用方向键右逐帧仿真；

（5）-p,-c,-pnc,-ppnc模式下启动了debug\_tool，此时rviz上文字信息，车体模型均由算法实时产生显示，其他情况下，显示数据为bag内容；

（6）当启动prediction，planning，control，debug\_tool相关节点后，节点对应bag中产生的数据在数据回放时将会被重映射，避免与当前算法产生的数据混淆，重映射规则：/topic\_name:=/origin/topic\_name;

示例：

bash logsim.sh -b ../bag/20230906-10-44-58 --rate 0.8 -pnc
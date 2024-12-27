# 01\_Control设计文档--模块整体介绍

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-模块整体介绍**

|  编制：  |  施文征  |  日期：  |   2023-04-27   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  施文征  |   2023-04-27   |  v0.1  |  初版  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

## 1 模块功能描述

车辆控制模块的作用是根据规划生成的轨迹，计算出汽车的加减速指令、档位指令和方向盘信号，控制汽车按照规定的轨迹行驶。控制模块的目标是使用可行的控制输入，最大限度地降低与目标轨迹的偏差、最大限度地提供乘客的舒适度。 

控制模块接受的上游信息有轨迹信息、定位信息和底盘信息等，向下游发送的信息为车辆的控制命令。

## 2 接口说明

 目前整个程序的主函数在control/interface/ros/main.cc 中，该主函数会创建一个ControlNode对象，完成ControlNode的初始化， 并周期性调用ControlNode的Run函数。

ControlNode类接口如下：

```plaintext
bool Init()
```

创建相关的Reader和Writrer，并初始化Control类。

```plaintext
int Run()
```

读取Reader中的数据，调用**Control类**的Proc()函数， 并将最终的控制命令通过Writer发送出去。

## 3 算法设计

核心算法选择“高天花板”技术路线，在此基础上持续迭代优化。关键技术指标驱动的正向设计，保证可量产算法的鲁棒性。通过仿真验证、持续代码集成，数据闭环驱动性能提升。

1、核心算法采用基于MPC的横纵向耦合控制，实现对车辆加减速、档位切换 和方向盘转角的精确控制。

MPC支持MIMO系统，便于构建输入输出之间的相互影响参数；

MPC具有预测能力，方便添加约束；

通过将延迟特性考虑在模型中，MPC能较好处理执行器的延迟。  

2、基于场景的控制策略，将要执行的任务划分为不同的场景，根据不同的场景载入不同的控制算法或控制参数。

针对特定的工况进行控制参数调校，能最大程度发挥控制的性能。

3、前处理和后处理模块

新增前后处理模块，前处理模块主要实现信号的合理性检查、时间戳检查，信号的预处理等；后处理模块完成 estop 命令的处理 和 control\_command header 信息的填充工作。

整个控制流程更清晰、高效。

整个control模块的文件目录如下，2023.5.18 review 涉及的文件已用红色实线框标出。

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/BKM7qeQRGNMWqpj8/img/c19901bb-e00c-4211-bc3c-9c973db3ad89.png)

简单介绍如下：

common: control模块内的共用文件。

control类: 控制模块的入口，TaskFactory、ScenarioManageer等初始化，并周期性调用Proc()执行具体的场景和任务。

interface: control模块与其他模块的接口，负责control模块参数的载入，并进行原始数据的收发。

processors: control模块的前处理和后处理模块。

scenario及其子类： 负责场景的划分和实现，目前仅有LANE\_FOLLOW场景。

ScenarioManager: 作为Scenario场景的执行和处理的入口，是由`Control::VehicleMotionControl(const LocalView& local_view, ControlCommand* cmd)`调用  scenario及其子类，通过定义的场景以及config配置文件具体执行后续的scenario-task流程。

tasks及其子类: 负责具体任务的划分和实现，目前有MPC\_CONTROL 、WheelTorqueOptimizer 、SteerAngleOptimizer 三个任务。
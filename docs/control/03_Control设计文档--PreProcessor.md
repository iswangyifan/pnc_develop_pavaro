# 03\_Control设计文档--PreProcessor

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-PreProcessor设计文档**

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

4 接口补充1

5 问题讨论1

## 1 模块功能描述

Preprocessor类实现control模块的前处理工作。主要实现信号的合理性检查、时间戳检查，信号的预处理等。

## 2 接口说明

 1、初始化函数

`bool Init(const PreProcessorConfig& control_conf， const std::shared_ptr<DependecnyInjector>& injector)` 载入前处理模块的配置参数；

2、Proc函数

`void Proc(LocalView* local_view)` 前处理模块处理函数。

## 3 算法设计

该模块主要的功能为 对接收道的上游信息做进一步判断，并对trajectory信息做进一步处理，如果上游信息不符合预期，则将estop置为真，并附上estop原因。主流程如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6K2g1OXVKcEgwKvk/00c09407b02c478ea5bf1a1e68ab61560706.png)

Trajectory 检查： 

1、检查 trajectory 中 estop 是否置位；

2、检查trajectory 是否为空。

Trajectory 修改： 

如果某些轨迹点的速度和加速度均小于设定的阈值，认为车辆应该处于停止状态，将对应的速度和加速度均置为 0(一般在轨迹的起始点)。

时间戳检查：

检查各个输入数据的 header 时间与系统当前时间的差值是否过大；这部分的逻辑类添加防抖，准备引入X/Y诊断策略，以提升模块整体的鲁棒性。即 检查在最近 Y 个采样周期，如果连续 X 个事件发生，则相关标志位置为 true。

固定窗口 3/5 诊断示例如下：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/b3BMqYeGANpNqwZL/img/61522406-5888-482b-bcd2-51f6b8ac8c73.png)

更新车辆状态：

调用 pnc::TruckStateProvider::Update 更新车辆状态。

判断进入 estop 的条件如下：

|  序号  |  条件  |  原因  |
| --- | --- | --- |
|  1  |  trajectory().estop().is\_estop()  |  规划轨迹为 estop  |
|  2  |  trajectory().trajectory\_point().empty()  |  规划轨迹为空  |
|  3  |  localization\_diff 大于阈值  |  定位信息超时  |
|  4  |  chassis\_diff大于阈值  |  底盘信息超时  |
|  5  |  trajectory\_diff大于阈值  |  轨迹信息超时  |
|  6  |  remain\_time 小于阈值  |  剩余时间小于阈值  |

## 4 接口补充

## 5 问题讨论

1、estop 这部分功能暂时先不打开；
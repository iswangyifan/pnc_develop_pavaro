# 05\_Control设计文档--PostProcessor

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-PostProcessor设计文档**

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

~~postprocessr为control的后处理模块，主要完成横纵向控制信号的后处理工作。包括信号滤波，数值的进一步限制，并把~~~~加速度~~~~和转角信号处理为车辆的接口信号。~~

postpropostprocessr为control的后处理模块，主要完成 estop 命令的处理 和 control\_command header 信息的填充工作。

## 2 接口说明

 1、初始化函数

`bool Init(const PostProcessorConfig& control_conf, const std::shared_ptr<DependencyInjector>& injector)` 载入后处理模块相关的参数

2、proc函数

`bool Proc(ControlCommand* control_command)` 对控制的命令进行后处理

## 3 算法设计

`bool Proc(ControlCommand*control_command);`

主要完成横纵向控制命令的后处理，分为横向控制命令处理 和 纵向控制命令处理。横向控制命令处理把原始的方向盘转角命令 进一步进行滤波处理，速率限制，物理值限制，转换成车辆能接受的控制命令。 纵向控制命令处理把原始的加速度信息进行坡度补偿，GetPathRemain 处理，最终通过 逆纵向车辆动力学得到车辆能接受的扭矩或减速度信号。

由加速度求得轮端扭矩的方式，采用哪一种比较好？ (该部分内容移到其他的 Task 中)

~~1、通过试车试验得到标定表：即不同车速、车重、期望加速度(正向) 对应的轮端扭矩；通过查表得到目标轮端扭矩。~~

~~2、 纵向车辆动力学模型： F = m\*a~~

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/gMp7ldNKZGgMqBQN/img/7e80422e-451f-441c-840f-7322279e1bb5.png)

~~通过纵向动力学模型，求得轮端扭矩。~~

~~存在问题：~~ 

~~1、~~~~车辆的质量估算精度如何？~~

~~2、空气动力学阻力、滚动阻力等能否从整车拿到相关信号？ 通过实车实验精度如何？~~

~~3、如果减速度较小，是通过减小扭矩/制动能量回收实现，还是给制动减速度实现？阈值如何定？~~

estop 命令的处理：

如果 estop 信号在 Preprocessor 中置为 true，则不会执行 control 相关的 Task 而直接执行 `post_processor_.Proc(&control_command)`函数。具体逻辑如下：

1、方向盘、挡位保持之前的命令；

2、刹车根据车速，在车速较高时 给相对较小的 制动减速度，在车速较小时给较大的 制动减速度。

设置控制指令：

1、设置 control 的 header 信息

2、设置轮端扭矩、制动减速度、方向盘转角、档位等命令

3、~~设置轨迹的lidar、camera、radar的时间戳~~

## 4 接口补充

## 5 问题讨论

1、apollo 的前后处理模块在control/submodules/文件夹中。在整个 control 模块中的位置如下图(FLAGS\_use\_control\_submodules 为 true)：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/RM4ylB8EAukjAqV3/d85040cc66054b1d9b2b1e425fd848e40706.png)

PostprocessorSubmodule 只做了 estop 的处理 及简单的 ControlComand 信号填充工作。

PostProcessor 最初的设想是把上游计算得到的 原始加速度和方向盘转角信号 转换 最终的轮端扭矩/减速度、方向盘转角 整个过程都在放该类里实现。 现在看来这样会导致这个类过于庞大，可以把上述的很多步骤移到 task 中实现，**仅在 PostProcessr 中保留estop 的处理 及简单的 ControlComand 信号填充工作。** 但这样 PostProcessor 类可能看起来比较单薄。
# 02\_Control设计文档--Control接口

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-Control设计文档**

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

5 接口讨论1

## 1 模块功能描述

Control类为整个Control模块的接口类， 其内部调用具体的 scenario-task 执行具体的控制任务。

## 2 接口说明

 1、初始化函数

`bool Init(const std::string& proto_config_file_path)` 根据参数文件的路径，载入控制参数

2、Proc 函数

`bool Proc(LocalView& local_view, ControlCommand *cmd)` 根据上游的输入信息，计算得到原始的 control 控制指令。

## 3 算法设计

在 control 类中定义了 PreProcessor PostProcessor TaskFactory 、 ScenarioManager、ControlDiagnosis 对象，以实现整个 control 模块的功能。

init函数初始化调用关系如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6EMZ8KEq1IoZJLlw/0a7963a7bae446bc86f70e10e57b1efc0706.png)

TaskFactory 负责注册所有的 Task 并完成 Task 的初始化；

ScenarioManager 负责载入场景参数，默认场景的构造和初始化。

proc内容函数调用关系如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/6EMZ8KEq1IoZJLlw/26ab15445f5d4ffbb7c74b284bda31330706.png)

ScenarioManager 实现了场景更新，并调用具体场景下的所有 task。

## 4 接口补充

## 5 接口讨论
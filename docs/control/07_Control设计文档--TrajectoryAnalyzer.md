# 07\_Control设计文档--TrajectoryAnalyzer

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-TrajectoryAnalyzer设计文档**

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

轨迹分析 TrajectoryAnalyzer 类主要实现对 Trajectory 轨迹的更新、坐标系变换 和相关轨迹点的查找算法。

## 2 接口说明

 1、构造函数

```plaintext
  TrajectoryAnalyzer( const planning::ADCTrajectory *planning_published_trajectory)
```

获取需要处理的一系列轨迹点

2、通过时间找最近点

`pnc::TrajectoryPoint QueryNearestPointByAbsoluteTime(const double t) const` 通过绝对时间找最近点

`pnc::TrajectoryPoint QueryNearestPointByRelativeTime(const double t) cons`  通过相对时间找最近点

## 3 算法设计

1、通过绝对时间找最近点

通过 `QueryNearestPointByRelativeTime(t - header_time_)` 将其转化成通过相对时间找最近点。

2、通过相对时间找最近点

每次得到的 trajectory, 含有轨迹的绝对时间和轨迹点相对于轨迹点起点的相对时间，所以我们通过时间戳 来索引轨迹中的参考点。如下图：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/w5VLqXG0M71xnX19/img/a6bf9e3c-9154-41c2-a0b7-da7c343c5e21.png)

最近点取 S1 还是 S2 取决于相关参数配置(FLAGS\_query\_forward\_time\_point\_only 是否为 true) 和 t 离 t1 和 t2 哪个更近一些。

## 4 接口补充

## 4 问题讨论
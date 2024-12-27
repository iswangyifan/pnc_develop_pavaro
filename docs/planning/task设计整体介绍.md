# task设计整体介绍

![架构-第 9 页.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/Kr4mlQJ94x4Nnxow/img/7b4d2772-9591-47e1-82fd-0ba1ba2482df.png)

## 1. LaneDecider

`LaneDecider`位于`stage`层，是换道行为决策，会对参考线的优先级进行排序。在一个`stage`中`LaneDecider`只会运算一次，而`task`可以多次执行。

## 2. LateralShiftDecider

如果当前参考线是本车道，会根据相邻车道的横向位置，决策主车是否在本车道内横向偏移，输入车道线边界向左或者向右偏移以及偏移距离，作为`PathBoundary`计算车道边界的依据。

## 3. PathBoundDecider 

计算当前参考线的车道边界和静态(低速)障碍物形成的障碍物边界。并对距离参考线较远的障碍物打上`ignore`标签。

## 4. PathOptimizer

基于当前参考线以及`PathBoundDecider`计算的边界信息进行路径优化。

## 5. PathDecider

根据规划路径，对障碍物打上`ignore、stop、nudge`标签，在`block`和`path end`(当规划路径小于阈值时)处生成`stop`决策类型的障碍物。

## 6. StGraphDecider

根据规划的路径和障碍物决策类型生成`ST`图。

## 7. SpeedDecider

进行速度决策，获得速度曲线的初解，并根据速度曲线生成障碍物的纵向决策。

## 8. SpeedOptimier

根据`SpeedDecider`和`st_graph`获得速度规划的参考值和约束，使用最优化方法进行速度规划，得到最终解。
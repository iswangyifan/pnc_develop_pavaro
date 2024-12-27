# PathBoundDecider后处理设计文档（更新）

**更新说明**

之前的方案采用质点模型，没有考虑车辆尺寸、姿态、运动学约束。

更新项：

1、为了节省算力，尽可能少的改动之前的算法架构，将参考线（reference\_path）作为粗轨迹。

2、通过参考线上的曲率修正 lane\_bound。

3、通过 obstacle\_bound 修正 lane\_bound。

4、将障碍物边界进行纵向拓展

5、可通行性判断标准

**详细设计**

**曲率修正 lane\_bound**

通过 reference\_path 获取 $s\_i$  处对应的曲率 $k\_i$，转弯半径 $r\_i = 1/k\_i$。

车辆长度 $l\_f + l\_r$（不带挂，后轴中心到车头距离+后轴中心到车尾距离），轴距为 $l\_{base}$ ，宽度$w$，则车道最小宽度要求：

$W\_i = \sqrt{(l\_{base}^2 + (r\_i + w/2)^2)} - r\_i + w / 2 + w\_{margin}$，$w\_{margin}$为安全余量。

当车道宽度$W < W\_i$时，要将 lane\_bound 进行拓宽，宽度为 $W\_i$。

当存在障碍物时，需要更保守的计算方式，通行最小宽度要求为：

$W\_{iobj} = \sqrt{(l\_{f}^2 + (r\_i + w/2)^2)} - r\_i + w / 2 + w\_{margin}$

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/drNv3KLwDCW3VN7D/41e14bc1542c46c8837bdfcfd95d6a510706.png)

   图1 最小道路宽度示意图

**边界分段**

将出现障碍物的路段进行存储，方式如下：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/drNv3KLwDCW3VN7D/3869332e742c4bab997d1e81548cb61c0706.png)

图2 边界示意图

lane\_bound为软边界，是根据自车状态和车道线获得的。obstacle\_bound 为硬边界，是根据道路边界和障碍物边界获得的。

**当车辆不在车道内时，即 lane\_bound 的一侧边界超出车道线边界时，obstacle\_bound 相应一侧的 bound 应与lane\_bound 保持一致。**

用`（start_index, end_index)`表示出现障碍物的路段，`start_index`和`start_index`分别表示该路段的起点和终点对应的 `s`的索引值。且区分左右，即左右出现障碍物的路段分别存储如下：

`std::vector<std::pair<int, int>> left_obstacle_bound_sections;`

`std::vector<std::pair<int, int>> right_obstacle_bound_sections;`

**边界扩展**

**s方向扩展：**

对于软边界，在必要时是可以进行l方向扩展的，但是硬边界是不允许l方向扩展的。

当一侧出现障碍物，为了保证通行宽度，另一侧的软边界可以向车道外侧进行扩展。（也有必要进行纵向的扩展）

扩展之前应预判扩展后是否能满足最小宽度 $W\_{iobj}$限制，如果不满足则不扩展。

为了不影响其他车道的车辆通行，扩展的宽度不应该过大（在同侧硬边界范围内）。

如图1中的 l3 和 r2 段：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/drNv3KLwDCW3VN7D/93de665108fd4c9c81e09df26c1bc1830706.png)

 图3 边界l向扩展示意图

**纵向扩展：**

为了保证边界的稳定，减少不必要的绕行，将障碍物的进行必要的纵向扩展。

由于在进行障碍物抽象时，已经对障碍物进行了膨胀（start\_s-3, end\_s+2, start\_l-0.4, end\_l+0.4），所以对于单边出现障碍物的路段，如 l3 和 r2 可以不进行纵向扩展。

对于两侧都有障碍物的路段，如图中 l2 和 r1，进行如下扩展：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/drNv3KLwDCW3VN7D/4a0a5e62a2f8474fa8c1fb1f1ad126980706.png)

图 4 纵向扩展示意图

**可通行性检查**

分为两方面的检查：

a、左右宽度

即 $s\_i$处对应的左右边界宽度是否大于最小宽度要求  $W\_{iobj}$。与  $W\_{i}$类似，只不过  $W\_{iobj}$更保守。

b、前后长度

即需要连续向不同方向避障时，需要保证相邻两次避障之间存在足够的长度用于调整车辆姿态。如下图 l1 和 r1 两路段之间的距离要满足设定阈值。

该阈值 $ds$与这两路段边界差值 $dl$有关。$ds$的大小是根据 $dl$确定的，关系如下：

$ds = -k \* dl + d, k>0, d>0$。

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/drNv3KLwDCW3VN7D/f4077ad7d02a4731be2d9532b390fb540706.png)

图 5 可通行性判断示意图

**其他修改项**

1、给出标志位，用于区分整条路段是否存在障碍物。

2、单独输出 fallback （不考虑障碍物 ）的bound。
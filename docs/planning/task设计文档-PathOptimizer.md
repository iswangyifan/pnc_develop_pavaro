# task设计文档-PathOptimizer

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**决策规划模块-PathOptimzer设计文档**

|  编制：  |  马朋涛  |  日期：  |   2023-04-14   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  马朋涛  |   2023-04-14   |  v1.0.0  |  初版设计文档  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 算法设计1

3.1 算法理论1

3.1.1 Tractor-Trailer状态空间方程1

3.1.2 Tractor角点建模1

3.1.2.1 右转工况1

3.1.2.2 左转工况1

3.1.3 Trailer角点建模1

3.1.3.1 右转工况1

3.1.3.2 左转工况1

3.1.4 优化问题建模1

3.1.4.1 优化变量1

3.1.4.2 优化目标1

3.1.4.3 约束条件1

3.2 代码实现1

4 接口补充1

5 问题讨论1

## 1 模块功能描述

基于给定的参考线和上游`PathBoundDecider`得到的`<s, l>`的边界，根据`Tractor-Trailer`运动学模型约束，对`Tractor`和`Trailer`外形轮廓进行建模，将路径规划问题整理为`QP`问题进行优化求解。

## 2 接口说明

1.  输入： 
    
    1.  通过`const pnc_map::ReferenceLine& ReferenceLineInfo::reference_line() const;`接口得到路径优化所需的参考线；需要使用参考线上每个点的`x, y, theta, kappa`信息；
        
    2.  通过`const PathBoundary& ReferenceLineInfo::path_boundary()) const;`接口得到路径优化所需要的车道边界和障碍物边界；
        
2.  输出：将结果通过`PathData* ReferenceLineInfo::mutable_path_data() const;`接口进行赋值；
    

## 3 算法设计

### 3.1 算法理论

#### 3.1.1 Tractor-Trailer状态空间方程

$\begin{cases} \dot{s} = \frac{v \cos{e\_{\varphi}}}{1 - e\_{y} \kappa\_{r}}  \\ \dot{e\_{y}} = v \sin{e\_{\varphi}}                           \\ \dot{e\_{\varphi}} = v(\kappa - \frac{\kappa\_{r} \cos{e\_{\varphi}}}{1 - e\_{y} \kappa\_{r}}) \\ \dot{\beta} = v(-\frac{\sin{\beta}}{L\_2} - \frac{d \kappa \cos{\beta}}{L\_2} - \kappa) \end{cases} \tag{1-1}$

其中，$s$是车辆在参考线上的位移，$v$是车辆的纵向速度(沿车辆航向方向)，$\kappa$是后轴中心的行驶轨迹的曲率，$\kappa\_r$是车辆在参考线匹配点处的曲率，$L\_2$是`Trailer`铰接点到后轴的距离，是一个标量，即是一个正值。$d$是`Tractor`后轴中心到铰接点的距离，是一个矢量，即有正负号，当铰接点在后轴中心前方时$d < 0$，当铰接点在后轴中心后方时$d > 0$。$e\_y$是`Tractor`后轴中心与参考线上匹配点的距离，$e\_{\varphi}$是`Tractor`后轴中心与参考线上匹配点的航向角偏差，即$e\_{\varphi} = \varphi\_{tractor} - \varphi\_r$，$\beta$是`Tractor`和`Trailer`的航向角偏差，即$\beta = \varphi\_{tractor} - \varphi\_{trailer}$。

变换到`Ferent`坐标系结果为：

$\begin{cases} {e\_{y}}^{\prime} = (1 - e\_{y} \kappa\_{r})\tan{e\_{\varphi}}                                  \\ {e\_{\varphi}}^{\prime} = \frac{1 - e\_{y} \kappa\_{r}}{\cos{e\_{\varphi}}} \kappa - \kappa\_{r} \\ {\beta}^{\prime} = \frac{1 - e\_{y} \kappa\_{r}}{\cos{e\_{\varphi}}}(-\frac{\sin{\beta}}{L\_2} - \frac{d \kappa \cos{\beta}}{L\_2} - \kappa) \end{cases} \tag{1-2}$

假设线性化的平衡点为$\overline{p} = \[\overline{s}, \overline{e\_{y}}, \overline{e\_{\varphi}}, \overline{\beta}, \overline{\kappa}\]^T$。将`Tractor-Trailer`沿参考线行驶得到的状态作为平衡点。在平衡点线性化为：

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/oMAeqxyJ2WDdO8j9/img/c2952d71-8bf1-4e24-95a9-ef5eeb32f823.png)

其中：

$\begin{cases} \frac{\partial{{e\_{y}}^{\prime}}}{\partial{e\_{y}}}|\_{\overline{p}} = -\kappa\_r \times \tan{\overline{e\_{\varphi}}} \\ \frac{\partial{{e\_{y}}^{\prime}}}{\partial{e\_{\varphi}}}|\_{\overline{p}} = (1 - \overline{e\_y} \kappa\_r)(1 + \tan^2{\overline{e\_{\varphi}}}) \\ \frac{\partial{{e\_{y}}^{\prime}}}{\partial{\beta}}|\_{\overline{p}} = 0 \\ \frac{\partial{{e\_{y}}^{\prime}}}{\partial{\kappa}}|\_{\overline{p}} = 0 \\ \frac{\partial{{e\_{\varphi}}^{\prime}}}{\partial{e\_{y}}}|\_{\overline{p}} = -\frac{\kappa\_r \times \overline{\kappa}}{\cos{\overline{e\_{\varphi}}}} \\ \frac{\partial{{e\_{\varphi}}^{\prime}}}{\partial{e\_{\varphi}}}|\_{\overline{p}} = \frac{(1 - \overline{e\_y} \kappa\_r) \overline{\kappa} \sin{\overline{e\_{\varphi}}}}{\cos^2{\overline{e\_{\varphi}}}} \\ \frac{\partial{{e\_{\varphi}}^{\prime}}}{\partial{\beta}}|\_{\overline{p}} = 0 \\ \frac{\partial{{e\_{\varphi}}^{\prime}}}{\partial{\kappa}}|\_{\overline{p}} = \frac{1 - \overline{e\_y} \kappa\_r}{\cos{\overline{e\_{\varphi}}}} \\ \frac{\partial{{\beta}^{\prime}}}{\partial{e\_{y}}}|\_{\overline{p}} = -\frac{\kappa\_r}{\cos{\overline{e\_{\varphi}}}}(-\frac{\sin{\overline{\beta}}}{L\_2} - \frac{d \overline{\kappa} \cos{\overline{\beta}}}{L\_2} - \overline{\kappa}) \\ \frac{\partial{{\beta}^{\prime}}}{\partial{e\_{\varphi}}}|\_{\overline{p}} = \frac{(1 - \overline{e\_y}\kappa\_r)\sin{\overline{e\_{\varphi}}}}{\cos^2{\overline{e\_{\varphi}}}}(-\frac{\sin{\overline{\beta}}}{L\_2} - \frac{d \overline{\kappa} \cos{\overline{\beta}}}{L\_2} - \overline{\kappa}) \\ \frac{\partial{{\beta}^{\prime}}}{\partial{\beta}}|\_{\overline{p}} = \frac{1 - \overline{e\_y}\kappa\_r}{\cos{\overline{e\_{\varphi}}}}(-\frac{\cos{\overline{\beta}}}{L\_2} + \frac{d \overline{\kappa} \sin{\overline{\beta}}}{L\_2}) \\ \frac{\partial{{\beta}^{\prime}}}{\partial{\kappa}}|\_{\overline{p}} = \frac{1 - \overline{e\_y}\kappa\_r}{\cos{\overline{e\_{\varphi}}}}(-\frac{d \cos{\overline{\beta}}}{L\_2} - 1) \\ {e\_{y}}^{\prime}|\_{\overline{p}} = (1 - \overline{e\_{y}} \kappa\_{r})\tan{\overline{e\_{\varphi}}} \\ {e\_{\varphi}}^{\prime}|\_{\overline{p}} = \frac{1 - \overline{e\_{y}} \kappa\_{r}}{\cos{\overline{e\_{\varphi}}}} \overline{\kappa} - \kappa\_{r} \\ {\beta}^{\prime}|\_{\overline{p}} =  \frac{1 - \overline{e\_{y}} \kappa\_{r}}{\cos{\overline{e\_{\varphi}}}}(-\frac{\sin{\overline{\beta}}}{L\_2} - \frac{d \overline{\kappa} \cos{\overline{\beta}}}{L\_2} - \overline{\kappa}) \\ \end{cases} \tag{1-4}$

#### 3.1.2 Tractor角点建模

基于道路等曲率假设和余弦定理，对`Tractor`轮廓上的点进行建模，主要为左前角点、左前轴轮胎、左后轴轮胎、左后角点、右后角点、右后轴轮胎、右前轴轮胎、右前角点。

##### 3.1.2.1 右转工况

$e\_{y,c\_i} = \gamma^{c\_i} + \lambda^{\varphi, c\_i} e\_{\varphi, base} + \lambda^{y, c\_i} e\_{y, base} \\ \hat{s} = s + L^{e}\_{i} \cos{{e\_{\varphi}}} + W^e\_i \sin{e\_{\varphi}} \\ \begin{cases} \gamma^{c\_i} &= \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}} + \frac{1}{\kappa\_r} \\ \lambda^{\varphi, c\_i} &= -\frac{d\_i \cos{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}}} \\ \lambda^{y, c\_i} &= -\frac{1-\kappa\_r d\_i \sin{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}}} \end{cases} \tag{1-5}$

##### 3.1.2.2 左转工况

$e\_{y,c\_i} = \gamma^{c\_i} + \lambda^{\varphi, c\_i} e\_{\varphi, base} + \lambda^{y, c\_i} e\_{y, base} \\ \hat{s} = s + L^{e}\_{i} \cos{{e\_{\varphi}}} + W^e\_i \sin{e\_{\varphi}} \\ \begin{cases} \gamma^{c\_i} &= -\sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}} + \frac{1}{\kappa\_r} \\ \lambda^{\varphi, c\_i} &= \frac{d\_i \cos{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_i}}} \\ \lambda^{y, c\_i} &= \frac{1-\kappa\_r d\_i \sin{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}}} \end{cases} \tag{1-6}$

#### 3.1.3 Trailer角点建模

##### 3.1.3.1 右转工况

$e\_{y,c\_i} = \gamma^{c\_i} + \lambda^{\varphi, c\_i} e\_{\varphi, base} + \lambda^{y, c\_i} e\_{y, base} + \lambda^{\lambda, c\_i} \lambda\\ \hat{s} = s + L^{e}\_{i} \cos{({e\_{\varphi}} + \beta)} + W^e\_i \sin{(e\_{\varphi} + \beta)}  \\ \begin{cases} \gamma^{c\_i} &= \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}} + \frac{1}{\kappa\_r} \\ \lambda^{\varphi, c\_i} &= -\frac{d\_i \cos{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}}} \\ \lambda^{y, c\_i} &= -\frac{1-\kappa\_r d\_i \sin{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}}} \\ \lambda^{\lambda, c\_i} &= \lambda^{\varphi, c\_i} \\ \end{cases} \tag{1-7}$

##### 3.1.3.2 左转工况

$e\_{y,c\_i} = \gamma^{c\_i} + \lambda^{\varphi, c\_i} e\_{\varphi, base} + \lambda^{y, c\_i} e\_{y, base} + \lambda^{\lambda, c\_i} \lambda \\ \hat{s} = s + L^{e}\_{i} \cos{({e\_{\varphi}} + \beta)} + W^e\_i \sin{(e\_{\varphi} + \beta)}  \\ \begin{cases} \gamma^{c\_i} &= -\sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}} + \frac{1}{\kappa\_r} \\ \lambda^{\varphi, c\_i} &= \frac{d\_i \cos{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_i}}} \\ \lambda^{y, c\_i} &= \frac{1-\kappa\_r d\_i \sin{\theta\_i}}{\kappa\_r \sqrt{d^2\_i+\frac{1}{\kappa^2\_r}-\frac{2 d\_i \sin{\theta\_i}}{\kappa\_r}}} \\ \lambda^{\lambda, c\_i} &= \lambda^{\varphi, c\_i} \end{cases} \tag{1-8}$

#### 3.1.4 优化问题建模

将路径规划问题转化为标准的`QP`问题形式。

##### 3.1.4.1 优化变量

$X = \[e\_{y,0}, e\_{\varphi,0}, \beta\_{0}, e\_{y,1}, e\_{\varphi,1}, \beta\_{1}, \cdots, e\_{y,N-1}, e\_{\varphi,N-1}, \beta\_{N-1},      \kappa\_{0}, \kappa\_{1}, \cdots, \kappa\_{N-2}\]^T\_{4N-1} \tag{1-9}$

在此问题中不考虑松弛因子，将轮胎约束到车道线内，车辆的前悬后悬可以超出车道线，但是不能和障碍物碰撞。

##### 3.1.4.2 优化目标

$\begin{cases} J = J\_e(e^{tractor}\_y, e^{trailer}\_y) + w\_{\kappa}J\_{\kappa} \\ J\_e = \sum^{N-1}\_{i=0} {(k\_i e^{tractor}\_{y,i} + e^{trailer}\_{y,i})^2}  \\ J\_{\kappa} = \sum^{N-3}\_{i = 0} {(\kappa\_{i+1} - \kappa\_i)^2}  \end{cases} \tag{1-10}$

1.  $e^{tractor}\_y = e\_y​$，$​e^{trailer}\_y​$通过公式​$(1-7)(1-8)$计算得到。
    
2.  $e^{tractor}\_{y,i}，e^{trailer}\_{y,i}$​分别是$Tractor​​$和​$Trailer$后轴中心处的横向位置偏差，​$J\_e$表示期望$Tractor$​扫过的面积和​$Trailer$扫过的面积之差最小，即$Tractor-Trailer$​整体沿着车道线中心行驶。$k\_i$​的计算有两种方式，一是通过测试仿真得到一个最佳经验参数，不同的$Tractor-Trailer$​尺寸会得到不同的参数，可以得到一个显而易见的结论，当$Trailer$​的尺寸越大时，$e^{trailer}\_{y,i}$​的值越大，即​$Trailer$扫到的车道内侧的面积越大，为了使其减小，则应该使$e^{tractor}\_{y,i}$​增大，那么应该使​的$k\_i$值减小。论文中给出了两个经验值​$k\_{i}=\frac{1-0.45}{0.45}=1.222$和​$k\_{i}=\frac{1-0.4}{0.4}=1.5$。
    
3.  $J\_{\kappa}​$表示的对规划路径的平顺性期望，不考虑$\sum^{N-2}\_{i = 0} {(\kappa\_i)^2}$优化项，因为此项和​$J\_e$是相互矛盾的，会对参数调整带来困难，同时会使得到的$J$​的最优值偏离实际的最优值。比如在环岛行驶，​$\sum^{N-2}\_{i = 0} {(\kappa\_i)^2}$会使车辆沿直线行驶，会导致在规划路径的末端的曲率逐渐减小至$0$​以满足$J$​最优，然而实际却是沿环岛行驶的曲率才是最优的。但是我们的工况基本是高速，恰恰希望车辆的行驶曲率越小越好，因此会根据测试情况加上此项$cost$。
    

##### 3.1.4.3 约束条件

1.  运动学约束，公式$(1-3)$；
    
2.  规划起点约束；
    
3.  规划终点约束；
    
4.  轮胎在车道线内行驶约束：需要约束的轮胎有$Tractor$​左前、右前、左后、右后轮胎，​$Trailer$左后、右后轮胎。根据公式​$(1-5)-(1-8)$​进行约束。
    
5.  $Tractor-Trailer$无碰撞约束：因为$Tractor-Trailer$的尺寸较大，在一些极端工况下并不能保证$Tractor-Trailer$完全在车道线内行驶，则允许$Tractor-Trailer$轮胎外的部分超出车道线，但是不能和障碍物碰撞。同时应该考虑路肩和底盘的高度。需要约束的$Tractor-Trailer$轮廓上的点可以根据约束的严格程度进行选择，但至少应该包括$Tractor$左前、右前、左后、右后角点，$Trailer$左后、右后角点，根据公式$(1-5)-(1-8)$进行约束。
    
6.  曲率约束，即前轮转角约束；
    
7.  曲率变化率约束，其前轮转角速率约束；
    

### 3.2 代码实现

#### 3.2.1 初始化Init()

由于`Truck`的尺寸是固定的，因此在`task（PathOptimizer）`的`Init()`函数中会计算其几何尺寸相关参数，保存的成员变量`tractor_corner_theta_`和`trailer_corner_theta_`中。

```text/x-c++src
class PathOptimizer : public Decider {
 public:
  PathOptimizer(const pnc::TaskConfig& config, 
                    const std::shared_ptr<PlanningInternal>& internal);
  void Init(const pnc::TaskConfig& config) override;
  void Reset() override;
  bool Process(ReferenceLineInfo* const reference_line_info, Frame* frame) override;
 private:
  // 车辆配置参数
  TruckConfig truck_config_;
  // 路径优化需要的几何参数
  std::vector<double> tractor_corner_theta_;
  std::vector<double> trailer_corner_theta_;
  // osqp热启动需要的参数，上一帧的规划结果
  std::vector<double> osqp_warm_start_x_;
  std::vector<double> osqp_warm_start_y_;
};
```

```text/x-c++src
void Init(const pnc::TaskConfig& config) {
  config_ = config;
  truck_config_ = TruckConfigProvider::GetConfig();
  CalculateTractorCornerTheta();
  CalculateTrailerCornerTheta();
}

void CalculateTractorCornerTheta() {
  // 通过Tractor的几何配置参数来计算，很简单，按照固定顺序放入tractor_corner_theta_
  // 顺序：左前角点是第一个，逆时针
}

void CalculateTrailerCornerTheta() {
  // 通过Trailer的几何配置参数来计算，很简单，按照固定顺序放入trailer_corner_theta_
  // 顺序：左前角点是第一个，逆时针
}
```

#### 3.2.2 计算参考线

1.  找到规划起点在参考线上的匹配点；
    
2.  找到`path_boundary`的`end_s = start_s + delta_s * path_boundary.size()`在参考线上对应的匹配点；
    
3.  将(1)(2)两个点之间的参考线的点作为路径优化使用的**参考线**$\gamma$(包含(1)(2)两个端点)；
    

```text/x-c++src
// 路径规划使用的参考线
std::vector<PathPoint> ref_points_;
start_pt = frame->PlanningStartPoint().PathPoint();
end_s = start_s + delta_s * path_boundary.size();

reference_line = reference_line_info.reference_line();
bool status = reference_line.MatchPoint(start_pt, match_pt_start);
if (!status) return false;
status = reference_line.MatchPoint(end_s, match_pt_end);
if (!status) return false;

ref_points_.push_back(match_pt_start);
for (const auto& pt : reference_line.reference_points()) {
  if (pt.s <= match_pt_start.s) {
    continue;
  }
  if (pt.s >= match_pt_end.s) {
    break;
  }
  ref_points_.push_back(pt);
}
ref_points_.push_back(match_pt_end);
```

#### 3.2.3 计算模型线性化的平衡点

将规划起点处`trailer`姿态作为初始值，沿着参考线$\gamma$计算`Tractor-Trailer`的状态，作为平衡点的值；

```text/x-c++src
struct EquilibriumPoint {
  double l;
  double theta;
  double beta;
  double kappa;
}

std::vector<EquilibriumPoint> equilibrium_points_;
last_trailer_heading = ref_points_.front().theta_sub();
last_s = ref_points_.front().s();
for (const auto& ref_pt : ref_points_) {
  EquilibriumPoint e_pt;
  e_pt.l = 0.0;
  e_pt.theta = ref_pt.theta;
  double delta_s = ref_pt.s() - last_s;
  // 曳物线模型计算(追踪问题)
  double trailer_theta = last_trailer_heading + delta_s * sin(ref_pt.theta() - last_trailer_heading) /
    truck_config_.trailer_config().wheel_base();
  double beta = pnc::NormalizeAngle(trailer_theta - ref_pt.theta());
  
  last_s = ref_pt.s();
  last_trailer_heading = trailer_theta;
  
  equilibrium_points_.push_back(e_pt);
}

```

#### 3.2.4 整理为QP形式

1.  整理成$QP$形式：
    
    1.  计算目标函数$J = \frac{1}{2} X^T H X + X^T G$的`Kernel Matrix H`和 `Offset Matrix G`；
        
    2.  计算不等式约束$lb \leq M x \leq ub$的`Affine Inequality Matrix M`和边界`lb up`;
        
    3.  将其转换为`OSQP`求解器的接口，参考`Apollo`；
        
    4.  计算`OSQP`热启动的值：
        

```text/x-c++src
is_warm_start = false;
if (osqp_warm_start_x_.empty()) {
  is_warm_start = false;
} else {
  is_warm_start = true;
  if (!(osqp_warm_start_x_.size() == ref_points_.size())) {
    osqp_warm_start_x_.resize(ref_points_.size());
    osqp_warm_start_y_.resize(ref_points_.size());
  }
}

// 在路径优化完成后，如果规划成功，则将求解的结果赋值给osqp_warm_start_x_和osqp_warm_start_y_
// 如果规划失败，则清空osqp_warm_start_x_和osqp_warm_start_y_
```

5.  设置`OSQP`的参数；
    
6.  进行`OSQP`求解；
    
7.  将结果赋值给`mutable_path_data`,`Class PathData`将规划结果转化到笛卡尔坐标系；
    
8.  从公式$(1-5)-(1-8)$可以知道，需要估计角点所在的$\hat{s}$,并根据$\hat{s}$查询边界约束，边界约束的查询算法为：
    

```text/x-c++src
std::pair<double, double> CalculateBoundByS(
    const std::vector<std::pair<double, double>>& boundary, const const double s) {
  size_t front_index = max(min(floor((s - start_s_) / delta_s), boundary.size() - 1), 0);
  size_t back_index = min(max(ceil((s - start_s_) / delta_s), 0), boundary.size() - 1);
  
  lower_l = max(boundary.at(front_index).first, boundary.at(back_index).first);
  upper_l = min(boundary.at(front_index).second, boundary.at(back_index).second);
  
  return std::make_pair(lower_l, upper_l);
}
```

## 4 接口补充

1.  增加`QP`求解接口，首先实现`OSQP`，之后实现`hpipm`
    

## 5 问题讨论

算力可能会是问题，解决方式：

1.  使用`hpipm`提升`OSQP`，`qp`问题求解时间预估减少$\frac{2}{3}$；
    
2.  优化`QP`构造和接口转换的代码；
    
3.  简化模型：`box`模型简化为`杆`模型，约束数目减少一般；剔除相邻处的约束；
    
4.  参考线稀疏采样：减少优化变量。
    
5.  用简化的方法算一个warm start。
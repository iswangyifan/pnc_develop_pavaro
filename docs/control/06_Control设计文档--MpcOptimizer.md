# 06\_Control设计文档--MpcOptimizer

|  项目名称  |  L4-Control  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |   |  文件编号  |   |  版本  |   |
|  发布日期  |   |  文件类型  |   |  页数  |   |

**控制模块-MpcOptimizer设计文档**

|  编制：  |  施文征  |  日期：  |   2023-04-27   |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  施文征  |   2023-04-27   |  v0.1  |  初版  |
|  施文征  |   2024-01-17   |  v0.2  |  将车辆模型更改为 SL 坐标系  |
|   |   |   |   |
|   |   |   |   |
|   |   |   |   |

**目录**

1 模块功能描述1

2 接口说明1

3 理论介绍1

4 算法设计1

5 接口补充1

6 问题讨论1

## 1 模块功能描述

MpcOptimizer  为 control 模块的 Task 类型，该类继承自 Task 类。 主要实现基于MPC的横纵向耦合控制，接收上游模块的规划信息和自车的定位信息，输出对车辆的横纵向控制信息。

## 2 接口说明

1、初始化函数

`bool  Init(const pnc::TaskConfig& config)`

主要完成车辆参数的载入，mpc控制参数的载入，和车辆模型矩阵的初始化工作。

2、求解函数

`bool execute(const LocalView& local_view, ControlCommand* cmd)`

主要完成状态变量更新、模型矩阵更新、优化目标增益更新、MPC问题约束赋值及求解工作。

## 3 算法设计

MPC的核心算法在函数`bool ComputeControlCommand(const LocalView& local_view, ControlCommand* cmd )` 中，算法主流程如下图：

![image](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/a/Rj4QYzXN3cAoeGrK/bedde461702a493c9e8fc8b5acabd3350706.png)

**3.1  车辆运动学模型：**

目前用车辆运动学模型进行控制算法的开发，建模过程如下：

车辆模型，如下图：

$\dot{x} = vcos(\phi)$

$\dot{y} = vsin(\phi)$

$\dot{v} = a$

$\dot{\phi} = \frac{vtan(\delta)}{L}$

其中，状态变量为 $z = \[x, y, v, \phi\]$; x 为纵向位置，y 为横向位置，v 为车速，$\phi$为航向角。

控制变量为 $u = \[a, \delta\]$; a 为加速度，$\delta$ 为车轮转角。

在参考点通过一阶泰勒展开并忽略高阶项， 写成微分方程的形式，即线性化的无人驾驶车辆模型：

$\dot{z} = f(z, u) = f(z\_{ref},u\_{ref})+\frac{f'(z\_{ref},u\_{ref})}{\partial   z}(z-z\_{ref})+\frac{f'(z\_{ref},u\_{ref})}{\partial   u}(u-u\_{ref})$

令$A'=\frac{f'(z\_{ref},u\_{ref})}{\partial   z}，B'=\frac{f'(z\_{ref},u\_{ref})}{\partial   u}$,

则：$f(z, u) =A'z+B'u+f(z\_{ref},u\_{ref})-A'z\_{ref}-B'u\_{ref}$

$C'=f(z\_{ref},u\_{ref})-A'z\_{ref}-B'u\_{ref}$

则：$\dot{z} =\frac{\partial }{\partial t} z = f(z, u) = A'z+B'u+C'$

其中，$\begin{equation\*} A' = \begin{bmatrix} \frac{\partial }{\partial x}vcos(\phi) & \frac{\partial }{\partial y}vcos(\phi) & \frac{\partial }{\partial v}vcos(\phi) & \frac{\partial }{\partial \phi}vcos(\phi)\\ \frac{\partial }{\partial x}vsin(\phi) & \frac{\partial }{\partial y}vsin(\phi) & \frac{\partial }{\partial v}vsin(\phi) & \frac{\partial }{\partial \phi}vsin(\phi)\\ \frac{\partial }{\partial x}a& \frac{\partial }{\partial y}a& \frac{\partial }{\partial v}a& \frac{\partial }{\partial \phi}a\\ \frac{\partial }{\partial x}\frac{vtan(\delta)}{L}& \frac{\partial }{\partial y}\frac{vtan(\delta)}{L}& \frac{\partial }{\partial v}\frac{vtan(\delta)}{L}& \frac{\partial }{\partial \phi}\frac{vtan(\delta)}{L}\\ \end{bmatrix} \\ 　= \begin{bmatrix} 0 & 0 & cos(\bar{\phi}) & -\bar{v}sin(\bar{\phi})\\ 0 & 0 & sin(\bar{\phi}) & \bar{v}cos(\bar{\phi}) \\ 0 & 0 & 0 & 0 \\ 0 & 0 &\frac{tan(\bar{\delta})}{L} & 0 \\ \end{bmatrix} \end{equation\*}$

$\begin{equation\*} B' = \begin{bmatrix} \frac{\partial }{\partial a}vcos(\phi) & \frac{\partial }{\partial \delta}vcos(\phi)\\ \frac{\partial }{\partial a}vsin(\phi) & \frac{\partial }{\partial \delta}vsin(\phi)\\ \frac{\partial }{\partial a}a & \frac{\partial }{\partial \delta}a\\ \frac{\partial }{\partial a}\frac{vtan(\delta)}{L} & \frac{\partial }{\partial \delta}\frac{vtan(\delta)}{L}\\ \end{bmatrix} \\ 　= \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ 1 & 0 \\ 0 & \frac{\bar{v}}{Lcos^2(\bar{\delta})} \\ \end{bmatrix} \end{equation\*}$

对线性化之后的矩阵离散化，

$\dot z = \frac{z\_{k+1}-z\_k}{dt}=A'z\_k+B'u\_k+C'$

$z\_{k+1}=(I+dtA')z\_k+dtB'u\_k+C'dt$

得到：

$z\_{k+1}=Az\_k+Bu\_k +C$

其中，

$\begin{equation\*} A = (I + dtA')\\ = \begin{bmatrix} 1 & 0 & cos(\bar{\phi})dt & -\bar{v}sin(\bar{\phi})dt\\ 0 & 1 & sin(\bar{\phi})dt & \bar{v}cos(\bar{\phi})dt \\ 0 & 0 & 1 & 0 \\ 0 & 0 &\frac{tan(\bar{\delta})}{L}dt & 1 \\ \end{bmatrix} \end{equation\*}$

$\begin{equation\*} B = dtB'\\ = \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ dt & 0 \\ 0 & \frac{\bar{v}}{Lcos^2(\bar{\delta})}dt \\ \end{bmatrix} \end{equation\*}$

$\begin{equation\*} C = (f(\bar{z},\bar{u})-A'\bar{z}-B'\bar{u})dt\\ = dt( \begin{bmatrix} \bar{v}cos(\bar{\phi})\\ \bar{v}sin(\bar{\phi}) \\ \bar{a}\\ \frac{\bar{v}tan(\bar{\delta})}{L}\\ \end{bmatrix} - \begin{bmatrix} \bar{v}cos(\bar{\phi})-\bar{v}sin(\bar{\phi})\bar{\phi}\\ \bar{v}sin(\bar{\phi})+\bar{v}cos(\bar{\phi})\bar{\phi}\\ 0\\ \frac{\bar{v}tan(\bar{\delta})}{L}\\ \end{bmatrix} - \begin{bmatrix} 0\\ 0 \\ \bar{a}\\ \frac{\bar{v}\bar{\delta}}{Lcos^2(\bar{\delta})}\\ \end{bmatrix} )\\ = \begin{bmatrix} \bar{v}sin(\bar{\phi})\bar{\phi}dt\\ -\bar{v}cos(\bar{\phi})\bar{\phi}dt\\ 0\\ -\frac{\bar{v}\bar{\delta}}{Lcos^2(\bar{\delta})}dt\\ \end{bmatrix} \end{equation\*}$

**3.2  优化目标：**

目标函数设计综合考虑轨迹跟踪的快速性及平稳性。

$J = min\ Q\_f(z\_{N\_p,ref}-z\_{N\_p})^2+Q\sum\_{t = 0}^{N\_p -1}({z\_{t,ref}-z\_{t}})^2+R\sum\_{t = 0}^{N\_c -1}{u\_t}^2 + R\_d\sum\_{t = 0}^{N\_c -2}({u\_{t+1} - u\_t})^2$

其中，$z\_{ref}$为参考点的状态；$Q\_f$为 终点状态向量权重矩阵， 4\*4 的对角阵；Q 为 状态向量权重矩阵， 4\*4 的对角阵； R 为控制向量权重矩阵， 2\*2 的对角阵。 Rd 为控制向量的速率权重矩阵， 2\*2 的对角阵。

其数据由配置数据读进来。根据车速和权重矩阵更新表(由配置参数获得)，更新 Q R 矩阵。

整个计算的流程如下：

(1) 根据距离最近查找当前点的匹配点，接下来基于匹配点做轨迹重采样。

`const auto matched_point = trajectory_analyzer_.QueryMatchedTrajectoryPoint(pnc::TruckStateProvider::tractor_x(),`

`pnc::TruckStateProvider::tractor_y())`

(2) 更新状态变量（初始值）： 根据车辆建模时选择的状态变量， 进行状态变量的更新。

当前的车辆状态$\[x, y, v, \phi\]$直接可由 TruckStateProvider 得到。

(2) 对轨迹进行重采样

`trajectory_analyzer_.ResampleTrajectory(mpc_time, mpc_resample_trajectory)`

基于重采样的轨迹 对模型矩阵进行更新，计算状态变量的参考值 和 状态变量的上下限约束。

状态变量参考值为：`std::vector<Eigen::MatrixXd> reference(prediction_horizon_, reference_state)`

根据重采样的参考点 和 更新后的模型矩阵得到。

状态变量的上下限约束为：

`std::vector<Eigen::MatrixXd> lower_state_bound_vec(prediction_horizon_, lower_state_bound)`

`std::vector<Eigen::MatrixXd> upper_state_bound_vec(prediction_horizon_, upper_state_bound)`

其中, 

`lower_state_bound << reference_state(0,0) - constraint_delta_x,  reference_state(1,0) -constraint_delta_y,`

`std::max(v - constraint_delta_speed, min_speed), std::max( phi - constraint_delta_phi, -M_PI);`

 `lower_state_bound << reference_state(0,0) + constraint_delta_x,  reference_state(1,0) + constraint_delta_y,`

`std::min(v + constraint_delta_speed, max_speed), std::min( phi + constraint_delta_phi, M_PI);`

(3)更新优化目标函数矩阵

根据表定表对 Q R 矩阵进行更新

(4) 计算系统的约束

系统约束主要包括车辆执行机构约束、控制量平滑约束，以及车辆稳定性约束等。

4.1  初始点的约束： $z\_0 = z\_{0,ob}$

4.2  状态方程的约束：$z\_{t+1}=Az\_t+Bu+C$

4.3  控制变量的上下限约束： `lower_control_bound,  upper_control_bound`: 车轮转角约束和加速度约束 

```plaintext
  lower_control_bound << max_deceleration_, -wheel_single_direction_max_degree_;
  upper_control_bound << max_acceleration_, wheel_single_direction_max_degree_;
```

4.4  方向盘转向速率 和 Jerk 约束：$|u\_{t+1}-u\_{t}|<du\_{max}$

(5) MpcSolver优化求解，参考MpcSolver类。

构造 mpc\_osqp 对象：

```plaintext
MpcSolver mpc_osqp(
      matrix_a_vec_, matrix_b_vec_, matrix_c_vec_, matrix_q_updated_, matrix_q_final_point_, matrix_r_updated_,
      matrix_rd_, matrix_state_, lower_control_bound, upper_control_bound, lower_state_bound_vec,
      upper_state_bound_vec, reference, mpc_solver_data_);
```

求解 mpc\_osqp 对象：

`mpc_osqp.Solve(&control_cmd)`

(6) 计算方向盘和加速度控制量

将 MPC 求得的第一个控制量取出。

横向控制：场景管理器 调用 SteerAngleOptimizer 得到最终的方向盘转角控制命令。

纵向控制：场景管理器 调用WheelTorqueOptimizer 得到最终的轮端扭矩和刹车命令。

**3.3  基于 SL 坐标系的车辆运动学模型：**

3.1 的 车辆运动学模型如下：

$\dot{x} = vcos(\phi)$

$\dot{y} = vsin(\phi)$

$\dot{v} = a$

$\dot{\phi} = \frac{vtan(\delta)}{L}$

其中，状态变量为 $z = \[x, y, v, \phi\]$; x 为纵向位置，y 为横向位置，v 为车速，$\phi$为航向角。

控制变量为 $u = \[a, \delta\]$; a 为加速度，$\delta$ 为车轮转角。

本节的主要工作 构建车辆运动学模型在 SL 坐标系(Frenet 坐标系)下的方程：

如下图所示，定义沿轨迹的长度为 s，令$\theta\_p(s)$为全局坐标系下$s$点处的切线与 x 轴的夹角；车辆航向角的误差定义为：

$\theta\_e =  \theta - \theta\_p(s)$

轨迹点 s 的曲率可表示为：$k(s) = d\theta\_p/ds$; 即 $\dot{\theta\_p} = k(s) \dot{s}$

定义$e\_{ra}$为车辆后轴中心到参考轨迹的横向误差，因此:

$\dot{s} = v cos(\theta\_e) + \dot{\theta\_p}e\_{ra}$

$\dot{e\_{ra}} = v sin(\theta\_e)$

联立上述公式，得到车辆运动学模型在道路坐标系下的方程为：

$\dot{s} = vcos(\theta\_e)/(1 - e\_{ra}k(s))$

$\dot{e\_{ra}} = v sin(\theta\_e)$

$\dot{v} = a$

$\dot{\theta\_e} = \frac{vtan(\delta)}{L} - \frac{k(s)cos(\theta\_e)v}{(1 - e\_{ra}k(s))}$

![image.png](https://alidocs.oss-cn-zhangjiakou.aliyuncs.com/res/P4maOgwgKjvPOWNX/img/74535aa9-2feb-4e61-8bc6-ce5c8bba2e04.png)

Frenet 坐标系下的车辆运动学模型

**线性化**：

在参考点通过一阶泰勒展开并忽略高阶项， 写成微分方程的形式，即线性化的无人驾驶车辆模型：

$\dot{z} = f(z, u) = f(z\_{ref},u\_{ref})+\frac{f'(z\_{ref},u\_{ref})}{\partial   z}(z-z\_{ref})+\frac{f'(z\_{ref},u\_{ref})}{\partial   u}(u-u\_{ref})$

令$A'=\frac{f'(z\_{ref},u\_{ref})}{\partial   z}，B'=\frac{f'(z\_{ref},u\_{ref})}{\partial   u}$,

则：$f(z, u) =A'z+B'u+f(z\_{ref},u\_{ref})-A'z\_{ref}-B'u\_{ref}$

$C'=f(z\_{ref},u\_{ref})-A'z\_{ref}-B'u\_{ref}$

则：$\dot{z} =\frac{\partial }{\partial t} z = f(z, u) = A'z+B'u+C'$

其中，$\begin{equation\*} A' = \begin{bmatrix} \frac{\partial }{\partial x}vcos(\phi) & \frac{\partial }{\partial y}vcos(\phi) & \frac{\partial }{\partial v}vcos(\phi) & \frac{\partial }{\partial \phi}vcos(\phi)\\ \frac{\partial }{\partial x}vsin(\phi) & \frac{\partial }{\partial y}vsin(\phi) & \frac{\partial }{\partial v}vsin(\phi) & \frac{\partial }{\partial \phi}vsin(\phi)\\ \frac{\partial }{\partial x}a& \frac{\partial }{\partial y}a& \frac{\partial }{\partial v}a& \frac{\partial }{\partial \phi}a\\ \frac{\partial }{\partial x}\frac{vtan(\delta)}{L}& \frac{\partial }{\partial y}\frac{vtan(\delta)}{L}& \frac{\partial }{\partial v}\frac{vtan(\delta)}{L}& \frac{\partial }{\partial \phi}\frac{vtan(\delta)}{L}\\ \end{bmatrix} \\ 　= \begin{bmatrix} 0 & 0 & cos(\bar{\phi}) & -\bar{v}sin(\bar{\phi})\\ 0 & 0 & sin(\bar{\phi}) & \bar{v}cos(\bar{\phi}) \\ 0 & 0 & 0 & 0 \\ 0 & 0 &\frac{tan(\bar{\delta})}{L} & 0 \\ \end{bmatrix} \end{equation\*}$

$\begin{equation\*} B' = \begin{bmatrix} \frac{\partial }{\partial a}vcos(\phi) & \frac{\partial }{\partial \delta}vcos(\phi)\\ \frac{\partial }{\partial a}vsin(\phi) & \frac{\partial }{\partial \delta}vsin(\phi)\\ \frac{\partial }{\partial a}a & \frac{\partial }{\partial \delta}a\\ \frac{\partial }{\partial a}\frac{vtan(\delta)}{L} & \frac{\partial }{\partial \delta}\frac{vtan(\delta)}{L}\\ \end{bmatrix} \\ 　= \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ 1 & 0 \\ 0 & \frac{\bar{v}}{Lcos^2(\bar{\delta})} \\ \end{bmatrix} \end{equation\*}$

**离散化：**

对线性化之后的矩阵离散化，

$\dot z = \frac{z\_{k+1}-z\_k}{dt}=A'z\_k+B'u\_k+C'$、

$z\_{k+1}=(I+dtA')z\_k+dtB'u\_k+C'dt$

得到：

$z\_{k+1}=Az\_k+Bu\_k +C$

其中，

$\begin{equation\*} A = (I + dtA')\\ = \begin{bmatrix} 1 & 0 & cos(\bar{\phi})dt & -\bar{v}sin(\bar{\phi})dt\\ 0 & 1 & sin(\bar{\phi})dt & \bar{v}cos(\bar{\phi})dt \\ 0 & 0 & 1 & 0 \\ 0 & 0 &\frac{tan(\bar{\delta})}{L}dt & 1 \\ \end{bmatrix} \end{equation\*}$

$\begin{equation\*} B = dtB'\\ = \begin{bmatrix} 0 & 0 \\ 0 & 0 \\ dt & 0 \\ 0 & \frac{\bar{v}}{Lcos^2(\bar{\delta})}dt \\ \end{bmatrix} \end{equation\*}$

$\begin{equation\*} C = (f(\bar{z},\bar{u})-A'\bar{z}-B'\bar{u})dt\\ = dt( \begin{bmatrix} \bar{v}cos(\bar{\phi})\\ \bar{v}sin(\bar{\phi}) \\ \bar{a}\\ \frac{\bar{v}tan(\bar{\delta})}{L}\\ \end{bmatrix} - \begin{bmatrix} \bar{v}cos(\bar{\phi})-\bar{v}sin(\bar{\phi})\bar{\phi}\\ \bar{v}sin(\bar{\phi})+\bar{v}cos(\bar{\phi})\bar{\phi}\\ 0\\ \frac{\bar{v}tan(\bar{\delta})}{L}\\ \end{bmatrix} - \begin{bmatrix} 0\\ 0 \\ \bar{a}\\ \frac{\bar{v}\bar{\delta}}{Lcos^2(\bar{\delta})}\\ \end{bmatrix} )\\ = \begin{bmatrix} \bar{v}sin(\bar{\phi})\bar{\phi}dt\\ -\bar{v}cos(\bar{\phi})\bar{\phi}dt\\ 0\\ -\frac{\bar{v}\bar{\delta}}{Lcos^2(\bar{\delta})}dt\\ \end{bmatrix} \end{equation\*}$

[https://zhuanlan.zhihu.com/p/518388326](https://zhuanlan.zhihu.com/p/518388326)

## 4 接口补充

## 5 问题讨论
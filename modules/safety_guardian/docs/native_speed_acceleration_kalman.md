# Native速率两状态Kalman：计算与可视化方案

本方案已接入障碍物前置处理。输入为每个目标原始对地速度的模长和测量时间，
输出为有符号切向加速度。当前实际速率始终保留native原值，方向和路径形状仍由
历史轨迹提供。旧XY滤波仅提供速度诊断、可选方向以及法向运动估计，不参与新切向加速度估计。

## 1. 为什么修改

原滤波分别对自车系纵横向位置、速度和加速度做估计，位置观测、坐标补偿和
速度观测不一致时，位置更新会影响加速度。原492帧中native速率约0.410秒内
从11.821降至10.628 m/s，差分约−2.914 m/s²，原Kalman `ax` 为+0.323 m/s²。
新模型仅使用原始速率，避免位置偏差改变制动估计。

这里“对地”是运动语义，不是取加速度绝对值：减速必须是负数。
匀速转弯的速率不变，切向加速度应接近零；转弯的法向运动独立处理。

## 2. 计算模型

```text
z = hypot(native_vx, native_vy)
x = [v, a]ᵀ
F = [[1, dt], [0, 1]]
H = [1, 0]
Q = jerk_std² × [[dt³/3, dt²/2], [dt²/2, dt]]
R = measurement_std²

x⁻ = F x
P⁻ = F P Fᵀ + Q
innovation = z − v⁻
S = P⁻vv + R
Kv = P⁻vv / S
Ka = P⁻av / S
v = max(0, v⁻ + Kv × innovation)
a = clamp(a⁻ + Ka × innovation, −accel_limit, +accel_limit)
P = (I−KH) P⁻ (I−KH)ᵀ + K R Kᵀ
```

实现位于 `common/world/native_speed_kalman.cc` 的 `UpdateNativeSpeedKalman`。
`v` 是滤波内部状态，帮助估计加速度；下游当前速度不会替换为这个内部状态。
`Ka` 的单位为1/s，不能与速度增益当成同一种无量纲比例理解。

例如10→9.7→9.4 m/s，每次间隔0.1秒：首次预测仍为10，观测残差为−0.3；
残差通过速度和加速度增益分别更新两个状态。后续持续下降时估计收敛到−3 m/s²，
具体响应取决于噪声参数及初始协方差，不必等待一个固定0.4秒窗口。

使用默认参数，第一次10→9.7的更新中：`P⁻vv = 0.262`、`P⁻av = 1.78`、
`S = 0.352`，因此 `Kv ≈ 0.744`、`Ka ≈ 5.057 1/s`，
新估计 `a = 0 + 5.057 × (−0.3) ≈ −1.517 m/s²`。
它已经越过−1门限，常减速门控仍需累计2个新的合格观测。

以下是实现中的核心更新代码；完整实现还包括输入校验、初始化、重复时间处理、
异常观测门控、Joseph协方差更新和诊断输出：

```cpp
const double speed = std::hypot(vx, vy);  // native观测
const double q = o.jerk_std_mps3 * o.jerk_std_mps3;
const double predicted_speed = state->speed + state->accel * dt;
const double vv = state->p_vv + 2 * dt * state->p_va + dt * dt * state->p_aa +
    q * dt * dt * dt / 3;
const double va = state->p_va + dt * state->p_aa + q * dt * dt / 2;
const double r = o.measurement_std_mps * o.measurement_std_mps;
const double innovation = speed - predicted_speed;
const double kv = vv / (vv + r);
const double ka = va / (vv + r);
state->speed = std::max(0.0, predicted_speed + kv * innovation);
state->accel = std::clamp(state->accel + ka * innovation,
                        -o.accel_limit_mps2, o.accel_limit_mps2);
```

## 3. 更新和有效性

状态按障碍物ID保存于 `ObstacleAccelFilterState::speed_accel`，真实、虚拟目标共用。
时间使用每个目标的 `measurement_timestamp_sec`，不以SG循环周期代替。

| 情况 | 行为 |
|---|---|
| 首个有效观测 | 初始化v为native速率、a为0；加速度无效 |
| 第二个及以后有效观测 | 预测、更新；加速度有效 |
| 时间差小于min_dt | 不更新状态，也不累计常减速确认；内部标记duplicate |
| 时间回退、采样中断、长期未接受观测 | 重建状态，重新等待第二个观测 |
| 非有限速度/时间、无效参数 | 清空状态，加速度无效 |
| 残差超过max(绝对门限, sigma门限×√S) | 拒绝速度观测，加速度暂时无效 |

残差门限用于剔除异常速度跳变，不能设得过小而把真实急刹当异常。
协方差采用Joseph形式保持数值稳定。有效性单独表达，初始化的0不当作已确认的匀速。

## 4. 下游接入

1. 前置处理取得native速度快照，更新历史方向与旧XY诊断。
2. 根据速度选定运动方向，运行新速率滤波。
3. 用新切向加速度替换旧向量的切向部分，保留旧法向部分，形成 `ax/ay`。
   邻道抑制仅删除法向部分，不能把旋转方向的切向减速误删。
4. 软TTC、纵向所需减速度、纵向动作计算使用同一份新切向加速度的方向投影。
   后向相对加速度使用重建后的向量减去自车加速度。
   `SL_s_dot` 明确定义为障碍物沿路径的绝对速度，不减路径点速度。
   分类告警和智能制动共用纵向输入：障碍物速度读 `SL_s_dot`，加速度按障碍物位置路径切线投影，
   自车速度与加速度按自车位置路径切线投影；软TTC采用两车纵向速度差与加速度差。
   内部只增加投影有效性和自车参考切线，调试记录不增加字段。
   前向车辆/VRU在行驶区、领航边界内并有当前横向车身重合时，req达到门限可独立命中，
   不再要求先预测到碰撞或进入2m近距；仍按普通2帧确认后进入动作。
   req分支的领航边界按目标当前近端面s与领航车当前车尾s比较，
   不使用未来碰撞点s，也不因尚未预测到碰撞而失败。
5. 常减速门控使用新加速度，仅新的测量样本累计进入/退出确认。
   初始化、无效观测、异常观测或中断恢复期间取消对旧减速模型的信任。

门控沿用工程参数：前向净间距>0、横向|l|≤4m、正向速度，减速度小于−1 m/s²
连续2个新观测进入；大于−0.5 m/s²等退出条件连续3个新观测退出。
标量模型可估计正加速度，当前预测门控仅启用减速预测。

## 5. 预测轨迹

可靠的Frenet/XY预测几何存在时，先形成按native速率生成的路径，再按新的距离时间关系取点：

```text
v0 = 当前native速率
a = 已确认的切向减速度
t_stop = v0 / (−a)
τ = min(t, t_stop)
D(t) = v0 × τ + 0.5 × a × τ²
v(t) = max(0, v0 + a × t)
p(t) = 沿已有预测路径走过弧长D(t)的位置
```

来源为 `history_frenet_ca` 或 `history_xy_ca`。Frenet车身朝向随路径转动，停车后
位置和朝向保持，不产生倒退。路径几何不完整、截断或起点不匹配时，回退到
原始纵向初速沿当前路径切线的直线常减速模型，来源为 `kinematic_ca_lon`。
未激活门控时保留原有匀速History Fit/运动学选择。

## 6. 参数

统一前缀 `prediction_obstacle_processing.speed_accel.`，加载器检查有限性、正值和时间范围。

| 参数 | 默认值 | 含义 |
|---|---:|---|
| jerk_std_mps3 | 6.0 | 过程噪声；增大通常响应更快、估计更易波动 |
| measurement_std_mps | 0.3 | native速率观测噪声；增大降低对单次观测的信任 |
| initial_accel_std_mps2 | 4.0 | 初始加速度不确定性，影响起步响应 |
| accel_limit_mps2 | 8.0 | 有符号估计限幅 |
| min_dt_sec | 0.001 | 重复/过密采样门限 |
| max_gap_sec | 0.5 | 中断及长期无接受观测的重置时间 |
| innovation_gate_sigma | 6.0 | 残差标准差门限 |
| innovation_gate_mps | 3.0 | 残差门限下限，避免拒绝正常制动 |

参数为初始工程值，需要用急刹响应和匀速噪声回放校准。不要叠加lon_safety的
0.4秒差分、10点平均、3帧估计确认整套滤波，避免重复延迟。

## 7. 日志与可视化

JSONL沿用x86完整debug_frame，切向滤波只记录 `tangential_accel_mps2`，
表示计算出的有符号切向加速度；初始化、重置或观测无效时为 `null`，不会显示成0。
不记录滤波内部速率、采样计数、残差、增益、协方差或状态，也不做差分/短窗回归对照计算。
ARM不新增JSONL；加速度合入已有障碍物日志的 `a_t`，不增加单独日志行。

Visualizer的 **Model** 页只显示“障碍物切向加速度”：

- 选择目标ID，显示当前加速度和一条加速度曲线（m/s²）。
- 当前帧前4秒、后1秒窗口；竖虚线标记当前帧。
- 悬停显示加速度，点击曲线定位帧；无效加速度断开，不补成0。
- 地图障碍物详情显示切向加速度值，取自原始帧。
- 碰撞TTC附近增加“自车所需减速度”，读原始 `req_decel_mps2`，沿用前向风险有效性判断；不等待evidence，无有效正值时显示“-”。

有效性、重复测量判断、滤波内部速度和协方差均保留在算法内部，
用于正确估计加速度及常减速门控，不用于展示或增加调试记录。

## 8. 验证

`native_speed_kalman_unit_test` 覆盖匀速转弯、−3 m/s²制动响应、协方差、重复消息、
时间回退、采样中断、异常速度跳变及位置历史偏差；CA测试覆盖消息确认去重和曲线停车。
前端测试覆盖目标选择、无效数据、帧定位及标量不受显示坐标变换影响。

回放验收应比较：实际制动后首次稳定越过−1门限的时间、匀速假减速、停车抖动，
以及最终车身碰撞TTC、evidence和制动命令。估计改善不代表其他风险确认延迟已被消除。

本次用当前磁盘记录中的296个native速度观测运行实际C++滤波代码。492帧新估计为
−3.112 m/s²，该份记录的原 `ax` 为+2.485 m/s²。开头举例的+0.323来自先前排查帧；
不同回放的原分量估计不同，本次对照使用当前磁盘记录。此处仅重算速率滤波，
没有重算整车碰撞、evidence及控制结果。

本次验证结果：

| 检查 | 结果 |
|---|---|
| 容器内组件、测试和offline replay编译 | 通过 |
| 滤波、常减速、配置与JSONL契约4项针对性测试 | 全部通过 |
| C++全套35项 | 32通过；3项原有失败，无新增失败；帧479/481带领航车的req触发、邻道及领航边界排除复现通过 |
| 前端测试、Vite打包 | 通过 |
| 前端类型检查 | 原有16项错误，无新增 |
| owner boundary、git diff --check | 通过 |

剩余原有失败为 `lateral_escape_module_unit_test`、
`prediction_obstacle_process_task_unit_test` 和 `safety_guardian_unit_test`。
障碍物富化测试已按绝对纵向速度语义修正并通过。
因此不能把当前全套测试描述为全部通过。

本地output的Safety Guardian库已同步，8项滤波参数沿用上次配置；碰撞类evidence普通确认统一为2帧，动作当帧进入ACTIVE；本次旧产物备份于容器
`/tmp/sg_req_lead_previous`。新库由下一次回放进程加载；新增显示需要新版本
产生的JSONL，旧日志没有这些字段。上述滤波重算不能替代完整回放验收。

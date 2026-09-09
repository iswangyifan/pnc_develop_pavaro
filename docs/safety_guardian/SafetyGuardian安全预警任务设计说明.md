# SafetyGuardian 安全预警任务设计说明

> **账本与动作合同**以 [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md) 为准。
> 本文保留 11 路分类预警的 **HMI 几何门槛与连续帧闩锁**。文中「分类预警不写 RiskLedger」已过时：闩锁后会同时写 `CLASSIFIED` 证据。

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 代码范围 | `tasks/risk/collision/` 下的 Prediction、OCC 和 11 个分类预警 Task |
| 执行入口 | `RiskAssessmentTask -> CollisionRiskTask` |
| 配置 | `modules/configs/safety_guardian/safety_guardian.conf` |
| 事实基线 | 以当前分支代码为准，不推测尚未接线的产品行为 |

---

## 1. 结论先行

这批文件实际包含两种不同层级的功能：

| 类别 | Task | 当前输出 | 是否可进入安全动作链路 |
|---|---|---|---|
| 轨迹碰撞风险 | `PredictionObstacleCollisionTask` | `RiskLedger` 中的 `RiskEvidence` 和碰撞调试事件 | 是 |
| OCC 碰撞风险 | `OccCollisionTask` | `RiskLedger` 中的 `RiskEvidence`、OCC 性能调试和碰撞调试事件 | 是 |
| 分类安全预警 | 其余 11 个 `*AlarmTask` | `SafetyCoDriverModel.alarms` 中各通道的 `active` 布尔值 | 否，当前不写 `RiskLedger` 也不改 `GuardianOutput` |

需要特别注意：当前 Prediction 和 OCC 虽然保留了距离、TTC、buffer 和风险分级相关配置，但最终只对“未来轨迹上车身多边形与目标实体重叠”发出 `CRITICAL` 证据。buffer 重叠、近距离和纯 TTC 命中目前都不会从这两个 Task 写入风险账本。

---

## 2. 执行位置与数据流

```mermaid
flowchart LR
  RA[RiskAssessmentTask]
  CR[CollisionRiskTask]
  PC[PredictionObstacleCollisionTask]
  OC[OccCollisionTask]
  CA[ClassifiedRiskTask<br/>11 个分类预警]
  RL[RiskLedger]
  AO[AlarmOutput.active]
  ACT[ResponseActionTask<br/>搜索与执行]
  PUB[GuardianOutput / SafetyOutput]

  RA --> CR
  CR --> PC --> RL
  CR --> OC --> RL
  CR --> CA --> AO
  RL --> ACT --> PUB
  AO -. 当前未接入 .-> PUB
```

`CollisionRiskTask` 内部固定按以下顺序执行：

1. `PredictionObstacleCollisionTask`；
2. `OccCollisionTask`；
3. `ClassifiedRiskTask`。

`ClassifiedRiskTask` 内部再串行执行 11 个分类预警。管线使用短路与逻辑，某个 Task 返回 `false` 时，后续 Task 不再执行。

---

## 3. 共享输入与上游前提

### 3.1 目标数据

所有分类预警都遍历：

```cpp
frame->world_model().QueryProcessedPredictionObstacles()
```

其中直接使用以下派生字段：

- 类型：`VEHICLE`、`PEDESTRIAN`、`BICYCLE`；
- 位置区域：`obstacle.region.*`；
- 轨迹坐标：`SL_s`、`SL_l`；
- 相对运动：`vel_x_rel`、`vel_y_rel`；
- 风险时间：`ttc_sec`、`thw_sec`；
- 目标姿态与运动：`heading`、`vx/vy`、`ax/ay`。

这些字段不是预警 Task 现场重建的，而是由 `PredictionObstacleProcessTask` 内的
`prediction_obstacle_enrichment` 预先计算。进入 processed 之前还会丢掉长宽非法
以及（默认）`fusion_state==2` 仅雷达目标；`is_debug_obstacle==2` 仍会进入 processed。

### 3.2 自车区域标记

`obstacle.region` 由目标轮廓和 `EgoRegionMap` 各多边形的重叠关系生成。区域允许重叠，因此同一目标可以同时激活多个预警原始条件。

| 区域字段 | 主要用途 |
|---|---|
| `front_driving_area` | 前方规划行驶廊道 |
| `front_blind_area` | 车头近距离盲区 |
| `ego_left/right_area` | 左右侧广域观察带 |
| `ego_left/right_high_risk_area` | 贴近车身的侧向高危带 |
| `ego_rear_area` | 自车后方区域 |
| `left/right_crossing_area` | 车头左右横穿区，已在上游叠加横向运动门控 |
| `left/right_front_cut_in_area` | 前方左右切入区，已在上游叠加向本车道收敛和前向运动门控 |

### 3.3 自车未来轨迹与挂车

Prediction 和 OCC 碰撞检查使用 `EgoModel.PredictedTrajectory()`。当底盘报告 `trailer_jointed=true` 且挂车碰撞配置启用时，牵引车和挂车会分别建模、分别查询，最后共同参与候选排序。

---

## 4. `PredictionObstacleCollisionTask`

### 4.1 作用

检查自车未来轨迹车身是否会与可识别的 Prediction 目标实体重叠。静态目标和动态目标使用不同的时空查询方式。

### 4.2 静态目标

1. 将目标中心、长宽和航向构造成方向包围盒；
2. 将自车规划路径转成扫掠查询轨迹；
3. 分别查询牵引车实体、牵引车 buffer，以及可选的挂车实体和挂车 buffer；
4. 只有实体多边形重叠，且碰撞点时间不超过 `future_trajectory_horizon_sec`，才进入风险候选。

无有效路径几何时，代码会计算目标是否在简化直行廊道内，但因无法得到实体几何重叠，当前不会由此产生证据。

### 4.3 动态目标

1. 使用目标的多条 `prediction_trajectories`；
2. 忽略概率低于 `min_future_trajectory_probability` 的轨迹；
3. 如果目标无预测轨迹，按当前 `vx/vy` 构造一条匀速外推轨迹；
4. 在自车时间采样点上插值目标位置，进行同时刻多边形距离查询；
5. 仅未来实体多边形重叠会进入最终证据候选。

### 4.4 候选选择与输出

每帧最多向 `RiskLedger` 写入一条 Prediction 碰撞证据。候选排序依次考虑：

1. 风险等级；
2. 是否实体重叠；
3. 来源优先级，当前静态目标高于动态目标；
4. 碰撞时间更早；
5. 轮廓间隙更小；
6. 轨迹概率更高；
7. 是否主规划跟车目标；
8. 横向距离更小；
9. 目标 ID 更小。

最终证据的当前固定特征是：

- `source = COLLISION`；
- `severity = CRITICAL`；
- 记录目标 ID、接触方向、轮廓距离、碰撞时间、概率和原因；
- 存在有效接触细节时，同时写入 `CollisionEventDebug`。

### 4.5 当前实际生效的核心配置

| 配置 | 当前值 | 实际作用 |
|---|---:|---|
| `collision.max_consider_distance_m` | 80 m | 前向目标粗筛和路径查询范围 |
| `collision.future_trajectory_horizon_sec` | 5 s | 未来碰撞证据时域 |
| `collision.min_future_trajectory_probability` | 0.05 | 动态目标轨迹概率下限 |
| `collision.lateral_buffer_m` | 0.5 m | buffer 几何距离，当前不单独产生证据 |
| `collision.warning_distance_m` | 25 m | 几何查询的 broad phase 扩展 |

`warning/imminent/critical` 距离、TTC、`min_approaching_speed_mps`、`time_step_sec` 和减速度配置仍存在，但当前不会让非实体重叠候选写入 `RiskLedger`。

---

## 5. `OccCollisionTask`

### 5.1 作用与前提

检查自车未来轨迹车身与经过预处理的 OCC 多边形是否重叠。只有在以下条件满足时才执行实际查询：

- `WorldModel.valid=true`；
- 存在自车未来路径点；
- 存在静态或动态 OCC 多边形。

### 5.2 静态 OCC

- 将 OCC 有效点组装为多边形；
- 沿自车轨迹构建连续扫掠车身，不仅检查离散轨迹点；
- 牵引车和已连接挂车分别查询 body 与 buffered body；
- 路径查询上限由 `occ.max_consider_path_s_m` 限制。

### 5.3 动态 OCC

- 需要自车轨迹带时间采样；
- OCC 有有效速度且速度大于代码内固定阈值 `0.2 m/s` 时，按 `vx * t` 和 `vy * t` 平移多边形；
- 在同一时刻分别比较牵引车/挂车实体和 buffer 多边形；
- 同一 OCC 一旦找到实体重叠，即停止继续扫描它的后续时间点。

### 5.4 候选分类与当前输出收口

内部候选会区分：

| `trigger_type` | 内部语义 | 内部等级 |
|---|---|---|
| `BODY_OVERLAP` | 车身实体与 OCC 重叠 | `CRITICAL` |
| `BUFFER_OVERLAP` | 安全 buffer 与 OCC 重叠 | `IMMINENT` |
| `STOP_CORRIDOR_OVERLAP` | 刹停廊道与 OCC 重叠 | `IMMINENT` |
| `NEAR_PATH` | buffer/刹停廊道清距小于配置门限 | `WARNING` |

但在 `Execute` 的最终输出处，只有 `selected_candidate.overlap=true`，即 `BODY_OVERLAP`，才写入 `RiskLedger`。因此当前 OCC 对外的风险证据也只有 `CRITICAL`。

同时，当前查询传入的 `stop_corridor_distance_m` 一直为无穷大，尚未构造实际刹停廊道，所以 `STOP_CORRIDOR_OVERLAP` 在现有实现中不会命中。

### 5.5 候选排序与调试

每帧最多选一个 OCC 候选，排序依次为：

1. 风险等级更高；
2. 实体重叠优先；
3. 接触时间更早；
4. 清距更小；
5. 路径 `s` 更小；
6. OCC 多边形索引更小。

输出证据使用 `source=OCC_COLLISION`，目标 ID 形式为 `occ_polygon:<index>`。`OccCollisionDebug` 另外统计多边形数、轨迹点数、粗筛/精确查询次数和各阶段耗时。

---

## 6. 11 个分类安全预警

### 6.1 共同执行模式

11 个 Task 都遵循同一个模式：

1. 每帧先将对应 `alarm.active` 置为 `false`；
2. 读取 `classified_risk.<name>` 配置；
3. 功能关闭时清零连续命中计数；
4. 遍历当前帧加工后的 Prediction 目标，任意一个目标满足条件即得到本帧 `raw_hit=true`；
5. `raw_hit` 连续达到门限后令 `active=true`，默认都是 3 帧；
6. 第一次达到门限时记录一条 `AINFO`；
7. 任意一帧未命中就立即清零计数，没有单独的解除滞回。

连续命中计数是每个 Task 的一个全局计数器，不按目标 ID 分开维护。因此连续三帧分别由不同目标命中时，也可以达到激活门限。

### 6.2 各预警的当前判据

| Task / 告警通道 | 目标与区域 | 单帧原始命中条件 | 默认参数 |
|---|---|---|---|
| `FrontVehicleCollisionAlarmTask`<br/>`front_veh_collision_warn` | 车辆；前方行驶区或左右横穿区 | 行驶区：`0 < TTC < 3s`，或同向目标纵向加速度 `< -3m/s²` 且 `THW <= 3s` / `0 < SL_s <= 40m` 二者任一；横穿区：仅检查 TTC | 同向航向差 `<=60°`，3 帧；方向灯 `front_warn` |
| `FrontVruCollisionAlarmTask`<br/>`front_vru_collision_warn` | 行人或自行车；前方行驶区或左右横穿区 | 行驶区：`0 < TTC < 4s`，或同向 VRU 纵向加速度 `< -2m/s²` 且 `THW <= 2.5s` / `0 < SL_s <= 25m` 二者任一；横穿区：仅检查 TTC | 同向航向差 `<=90°`，3 帧；方向灯 `front_warn` |
| `FrontBlindZoneAlarmTask`<br/>`front_blind_zone_warn` | 任意类型目标 | `front_blind_area=true` | 3 帧；方向灯 `front_warn` |
| `SideSqueezeAlarmTask`<br/>`side_squeeze_warn` | 车辆；行人/骑行人不计 | 左或右侧贴身高危区命中，或 `LEFT`/`REAR_LEFT`（右同理）车体碰撞 | 3 帧；方向灯 `left_warn` / `right_warn` |
| `SideMergingAlarmTask`<br/>`side_merging_warn` | 左或右侧广域带内的车辆 | 同向且目标速度 `>=1m/s`，相对横向速度朝自车收敛 `>=0.3m/s` | 同向航向差 `<=60°`，3 帧；方向灯 `left_warn` / `right_warn` |
| `SideVruAlarmTask`<br/>`side_vru_warn` | 左或右侧广域带内的行人/自行车 | 类型和侧区同时命中，无额外运动门控 | 3 帧；方向灯 `left_warn` / `right_warn` |
| `RearFastApproachingAlarmTask`<br/>`rear_fast_approach_veh_warn` | 后方区域内的同向车辆 | `vel_x_rel > 0`，且收敛速度 `>=5m/s`；或收敛速度 `>=0.5m/s` 且 `(-SL_s / vel_x_rel) < 3s` | 同向航向差 `<=60°`，3 帧；方向灯 `rear_warn` |
| `MultipleVruAlarmTask`<br/>`multiple_vru_warn` | VRU 邻域内的行人/自行车 | 前方行驶、盲区、侧向、侧向高危、横穿和切入区的 VRU 数量 `>=3` | 3 帧；方向灯按区域三选一 |
| `VruAbnormalBehaviorAlarmTask`<br/>`vru_abnormal_behavior_warn` | VRU 邻域内的行人/自行车 | `abs(vel_y_rel) >= 1.5m/s`；或目标在前方行驶区且与自车航向差 `>=120°` | 3 帧；方向灯按区域三选一 |
| `PotentialCutInAlarmTask`<br/>`potential_cut_in_warn` | 左/右前方切入区内的车辆 | `left_front_cut_in_area` 或 `right_front_cut_in_area` 命中；几何与收敛速度门控已由上游完成 | 3 帧；方向灯只点 `front_warn`，不点左右 |
| `WrongWayVehicleAlarmTask`<br/>`wrong_way_veh_warn` | 前方行驶区内的车辆 | 目标速度 `>=1m/s` 且与自车航向差 `>=150°` | 3 帧；方向灯按区域三选一 |

### 6.3 分类预警的当前输出边界

这 11 个 Task 的 `GuardianOutput* output` 参数都没有被使用，它们也不调用 `RiskLedger::AddEvidence`。当前 `AlarmOutput` 的每个通道只有一个 `active` 字段，目标 ID、TTC、距离和命中原因都没有保存在告警结构中，目标 ID 仅在告警首次激活时打到日志。

当前发布链路是：

```text
RiskLedger -> ResponseActionTask -> GuardianOutput
           -> SafetyOutputConversion -> safety_msgs::SafetyOutput
```

`SafetyOutputConversion` 没有读取 `SafetyCoDriverModel.alarms`，在当前代码中也没有找到独立 `AlarmOutput` 消息的转换和发布接线。因此这 11 路分类预警目前是 `Frame` 内部结果，不会改变 Guardian 状态、制动/转向请求或对外 `SafetyOutput`。

---

## 7. 配置与状态生命周期

### 7.1 配置来源

- C++ 默认值：`common/config/safety_guardian_config.h`；
- 运行配置：`modules/configs/safety_guardian/safety_guardian.conf`；
- 配置解析：`common/config/safety_guardian_config_loader.cc`。

当前 `safety_guardian.conf` 中 11 个分类预警全部为 `enabled=true`，且 `consecutive_frames=3`。

### 7.2 帧内与跨帧状态

- `AlarmOutput.active` 是帧内结果，每帧重置后重新计算；
- `consecutive_hit_frames_` 是 Task 成员，在 Task 实例生命周期内跨帧保留；
- `ClassifiedRiskTask::Reset()` 会通过管线清零所有分类预警计数；
- Prediction 和 OCC Task 本身不保留跨帧碰撞状态，其 `Reset()` 为空。

---

## 8. 当前实现边界与风险点

1. **“预警”不等于 `RiskSeverity::WARNING`**：11 个分类预警只是布尔通道，没有风险等级。
2. **分类预警尚未对外发布**：若产品需要 HMI/告警灯/上层消费，还需要明确消息契约和 Node 转换发布链路。
3. **连续帧计数不按目标维护**：不同目标在相邻帧中交替命中也会累计。
4. **没有解除滞回**：告警激活后一帧不命中即解除，边界附近可能抖动。
5. **多区域重叠会并发多告警**：当前没有分类互斥或告警优先级仲裁。
6. **Prediction/OCC 当前只上报 body overlap**：配置中的多级距离、TTC、buffer 和减速度参数不代表现在会产生对应等级证据。
7. **OCC 刹停廊道尚未实质接入**：相关字段和统计已预留，但当前距离始终为无穷大。
8. **wrong-way 映射仍待产品确认**：配置注释明确写着“车辆异常行为先按逆行实现，映射待确认”。

---

## 9. 文件职责对照

| 文件 | 职责 |
|---|---|
| `prediction_obstacle_collision_task.*` | Prediction 静/动目标的时空多边形碰撞证据 |
| `occ_collision_task.*` | 静/动 OCC 多边形与自车扫掠体的碰撞证据和性能调试 |
| `front_vehicle_collision_alarm_task.*` | 前向车辆 TTC / 急减速预警 |
| `front_vru_collision_alarm_task.*` | 前向 VRU TTC / 急减速预警 |
| `front_blind_zone_alarm_task.*` | 车头盲区目标预警 |
| `side_squeeze_alarm_task.*` | 侧向贴身高危目标预警 |
| `side_merging_alarm_task.*` | 侧向同向车辆收敛并线预警 |
| `side_vru_alarm_task.*` | 侧向行人/自行车预警 |
| `rear_fast_approaching_alarm_task.*` | 后方同向快速接近车辆预警 |
| `multiple_vru_alarm_task.*` | 周边多 VRU 聚集预警 |
| `vru_abnormal_behavior_alarm_task.*` | VRU 横向突进或对向行为预警 |
| `potential_cut_in_alarm_task.*` | 前侧车辆潜在切入预警 |
| `wrong_way_vehicle_alarm_task.*` | 前方车辆逆行预警 |

配套的共用逻辑在 `classified_alarm_utils.h`，管线组装在 `classified_risk_task.*` 和 `collision_risk_task.*` 中。

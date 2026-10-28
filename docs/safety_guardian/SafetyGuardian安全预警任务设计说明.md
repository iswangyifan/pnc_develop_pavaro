# SafetyGuardian 安全预警任务设计说明

> **账本与动作合同**以 [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md) 为准；  
> **开盒 / 搜轨迹**以
> [SearchSpaceTask算法.md](../../modules/safety_guardian/docs/SearchSpaceTask算法.md)、
> [TrajectorySearchTask状态机.md](../../modules/safety_guardian/docs/TrajectorySearchTask状态机.md)、
> [TrajectorySearchTask算法.md](../../modules/safety_guardian/docs/TrajectorySearchTask算法.md) 为准。  
> 本文写 Prediction / OCC 几何，以及 **11 路 HMI 分类** 的判据、顺序与闩锁。

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 代码范围 | `tasks/risk/collision/`（Prediction、OCC、`ClassifiedRiskTask` 及子任务） |
| 执行入口 | `RiskAssessmentTask → CollisionRiskTask` |
| 配置 | `modules/configs/safety_guardian/safety_guardian.conf` |
| 事实基线 | 2026-10-14；细则另见 [ClassifiedRiskTask流水线.md](../../modules/safety_guardian/docs/ClassifiedRiskTask流水线.md)、[分类预警_测试文档.md](./分类预警_测试文档.md) |

---

## 1. 结论先行

这批文件包含两类能力：几何碰撞证据，以及分类告警（HMI + 账本）。

| 类别 | Task | 当前输出 | 能否进入 Action |
|---|---|---|---|
| 轨迹碰撞风险 | `PredictionObstacleCollisionTask` | `collision_info` + 碰撞 debug（仅 WARNING，不写账本） | 否 |
| OCC 碰撞风险 | `OccCollisionTask` | `collision_info` + debug（WARNING）；连续帧后内部账本 `OCC_BODY_COLLISION`（WARNING）+ `front/left/right_warn` | 否（内部类型不作为 SearchSpace primary） |
| 11 路 HMI 分类告警 | 各 `*AlarmTask`（§6） | `alarms.*.active` **且** 闩锁后写 `CLASSIFIED` | 是（经账本；Action **不读** `alarms.active`） |

要点：

- Prediction **只报 body 重叠**。`t ≤ warning_ttc` 写 WARNING debug，不写账本。
- OCC：**只报 body 重叠**。`t ≤ warning_ttc` 写 WARNING debug，并填 `collision_info`。连续帧闩锁后写内部 `OCC_BODY_COLLISION`（WARNING）并点方向灯（前/左前/右前只点 `front_warn`，左/右点侧灯）；不升 IMM/CRIT，不映射对外分类 alarm 通道。
- SearchSpace 开盒看账本（分类预警 / 编队）。预测碰撞不进账本。OCC 内部 `OCC_BODY_COLLISION` 本阶段不作为 SearchSpace primary。  
- HMI 经 `SafetyOutputConversion` 进 `SafetyOutput`（`MONITOR_ONLY` / 未达告警权限时不发）。  
- 帧末 `alarm_hold_`（默认 **1.5 s**）与 Task 内 `consecutive_frames`（默认 **2**）是两层。

---

## 2. 执行位置与数据流

```mermaid
flowchart LR
  RA[RiskAssessmentTask]
  CR[CollisionRiskTask]
  PC[PredictionObstacleCollisionTask]
  OC[OccCollisionTask]
  CA[ClassifiedRiskTask<br/>11 HMI]
  RL[RiskLedger]
  AO[AlarmOutput.active]
  ACT[ResponseActionTask]
  PUB[GuardianOutput / SafetyOutput]

  RA --> CR
  CR --> PC
  CR --> OC
  CR --> CA
  CA --> RL
  CA --> AO
  RL --> ACT --> PUB
  AO --> PUB
```

`CollisionRiskTask` 内部固定顺序：

1. `PredictionObstacleCollisionTask`
2. `OccCollisionTask`
3. `ClassifiedRiskTask`

`ClassifiedRiskTask` 内部顺序（与代码 `AddStep` 一致；任务内抑制依赖先后）：

```text
FrontVehicle → FrontVru → FrontBlind → PotentialCutIn → SideSqueeze → SideMerging
→ SideVru → RearFastApproaching → MultipleVru → VruAbnormal → WrongWay
→ SuppressSameIdClassifiedHmiAlarms（只关灯，不改账本）
```

| 顺序意图 | 说明 |
|---|---|
| FrontBlind 在前碰之后 | 同目标 FCW 可抑制盲区 |
| PotentialCutIn 在 SideSqueeze 之前 | 任务内挤压不再 suppress cut-in；同 ID 灯由后处理压优先级 |
| VruAbnormal 在 FrontVru 之后 | 同 ID 已报前 VRU 则不参与异常行为 |
| PotentialCutIn 在 SideMerging 之后 | 同侧汇入可抑制加塞 |

管线短路：某 Task 返回 `false` 时后续不再执行。  
日志：分类 `LogClassifiedStatus`（仅 active → INFO）；阶段末 `LogRiskAssessmentSummary`。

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
以及（默认）`fusion_state==2`（仅雷达）或 `0`（未置位）且 `is_debug_obstacle!=1` 的目标；主功能目标（`is_debug==1`）即使仅雷达 / 未置位也保留。`is_debug_obstacle==2` 仍会进入 processed（除非被尺寸或仅雷达/未置位门挡掉）。前盲区读 processed 的 `region.front_blind_area`，再按 `is_debug` 分流（`==1` 或 `==2` 三帧；`==1` 消失边沿）。

### 3.2 自车区域标记

`obstacle.region` 由目标轮廓和 `EgoRegionMap` 各多边形的重叠关系生成。区域允许重叠，因此同一目标可以同时激活多个预警原始条件。压到牵引车/挂车时只标 `ego_body_area`，不会再标 `front_blind_area`。

`FrontBlindZoneAlarmTask` 直接读 `obstacle.region.front_blind_area`：`is_debug==1` 或 `==2` 走连续帧闩锁（默认 **2**）；`is_debug==1` 上一帧在盲区、本帧 processed 列表找不到该 id 则边沿报 1 帧（对外由帧末 hold 保持，默认 1.5 s）。

| 区域字段 | 主要用途 |
|---|---|
| `front_driving_area` | 前方规划行驶廊道 |
| `front_blind_area` | 车头近距离盲区（自车宽度 × `min(前 7 m, 领航车尾)`，沿规划姿态弯曲；落在车身上的目标只标 `ego_body`） |
| `ego_left/right_area` | 左右侧广域观察带；**侧向挤压**（软横向 TTC）/ **侧向汇入** ROI；VRU 异常 / 多 VRU 邻域；若干任务用它点左/右灯 |
| `ego_left/right_high_risk_area` | 贴身高危带；**侧向挤压占用净空 / fit_closing** / **侧向 VRU** ROI |
| `ego_rear_area` | 自车后方区域；倒车时置空 |
| `left/right_crossing_area` | 左右横穿扩散区，沿规划路径铺到 `max_s` / 规划刹停（不钳领航车尾），已在上游叠加横向运动门控 |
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
4. 只有实体多边形重叠，且碰撞点时间不超过 `future_trajectory_horizon_sec`，才进入碰撞搜窗；debug 事件上沿是 `warning_ttc_sec`。不写账本。

无有效路径几何时，代码会计算目标是否在简化直行廊道内，但因无法得到实体几何重叠，当前不会由此产生证据。

### 4.3 动态目标

1. 使用目标的多条 `prediction_trajectories`；
2. 忽略概率低于 `min_future_trajectory_probability` 的轨迹；
3. 如果目标无预测轨迹，按当前 `vx/vy` 构造一条匀速外推轨迹；
4. 在自车时间采样点上插值目标位置，进行同时刻多边形距离查询；
5. 仅未来实体多边形重叠会进入 debug 候选；`t > warning_ttc_sec` 的重叠只填 `collision_info`。

### 4.4 候选选择与输出

每个命中障碍物可写一条 `CollisionEventDebug`（`t ≤ warning_ttc_sec`，事件 severity=WARNING），并填 `collision_info`。`CollisionInfo.ttc_sec` 是碰撞 TTC 的唯一来源（初次侵入时刻，由无碰/有碰采样二分）。对 `PredictedTrajectory` 与 `YawRatePredictedTrajectory` 双轨评估后取更早 TTC；`ego_trajectory_source` 标明来源；YawRate 时域为 `collision.yaw_rate_collision_horizon_sec`（conf 默认 **1.3 s**）。不写账本。定级和记账在后面的前车 / 前 VRU 分类预警里完成。

| 条件 | 产出 |
|---|---|
| `t ≤ warning_ttc_sec` | debug 事件（WARNING）+ `collision_info` |
| `warning < t ≤ horizon` | 只填 `collision_info` |

SearchSpace 不读 debug 事件 / `collision_info`，只读账本。分类告警仍可用 `collision_info` 判断拦截；闩锁成功后可能再写一条同 type 证据。

### 4.5 当前实际生效的核心配置

| 配置 | 当前值 | 实际作用 |
|---|---:|---|
| `collision.max_consider_distance_m` | **50 m** | 前向目标粗筛和路径查询范围 |
| `collision.future_trajectory_horizon_sec` | **5.0 s** | Predicted 未来碰撞搜窗 |
| `collision.yaw_rate_collision_horizon_sec` | **2.0 s** | YawRate 搜窗上限；`min` 到 future；`<=0` 禁用 |
| `collision.min_future_trajectory_probability` | 0.05 | 动态目标轨迹概率下限 |
| `collision.lateral_buffer_m` | 0.5 m | buffer 几何距离，**不单独**产生证据 |
| `collision.warning_ttc_sec` | 3.5 s | debug 事件上沿；`t > warning` 不发事件 |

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

每个命中多边形可写一条 `CollisionEventDebug`（`t ≤ warning_ttc_sec`，事件 severity=WARNING），并填 `collision_info`。对 Predicted / YawRate 双轨评估后按更早 TTC 合并；`ego_trajectory_source` 标明来源。

连续 `occ.consecutive_frames`（默认 **2**）且 `v_ego > occ.min_ego_speed_mps`、`ttc < occ.warning_ttc_sec`、接触为前/左/右（含 `FRONT_LEFT`/`FRONT_RIGHT`）时，写内部账本 `RiskType::OCC_BODY_COLLISION`（severity 固定 WARNING），并按接触点点灯：`FRONT`/`FRONT_LEFT`/`FRONT_RIGHT` → 只 `front_warn`；`LEFT`/`RIGHT` → 对应侧灯。该类型不映射对外分类 alarm msg，SearchSpace 本阶段不读。

| `trigger_type` | 内部语义 | 产出 |
|---|---|---|
| `BODY_OVERLAP` | 车身实体与 OCC 重叠 | 见下表 |
| `BUFFER_OVERLAP` | 安全 buffer 与 OCC 重叠 | 不报 |
| `STOP_CORRIDOR_OVERLAP` | 刹停廊道与 OCC 重叠 | 不报 |
| `NEAR_PATH` | 近路径 | 不报 |

| 条件 | 产出 |
|---|---|
| `t ≤ warning_ttc_sec`（默认 3.5 s） | debug 事件（WARNING）+ `collision_info` |
| `warning < t ≤ horizon` | 只填 `collision_info` |

当前查询传入的 `stop_corridor_distance_m` 一直为无穷大，尚未构造实际刹停廊道。SearchSpace 不读 OCC `collision_info`，也不把 `OCC_BODY_COLLISION` 当作 primary。分类告警（前车/VRU 等）不读 OCC `collision_info`。

### 5.5 候选与调试

同索引多候选时按重叠 / 时间择优。`target_id` 形如 `occ_polygon:<index>`。

| 配置 | 当前值 | 实际作用 |
|---|---:|---|
| `occ.future_trajectory_horizon_sec` | **5.0 s** | Predicted 未来碰撞搜窗 |
| `occ.yaw_rate_collision_horizon_sec` | **1.3 s** | YawRate 搜窗上限；`min` 到 future；`<=0` 禁用 |
| `occ.warning_ttc_sec` | 3.5 s | debug 事件上沿 **且** OCC 告警 TTC 门限 |
| `occ.min_ego_speed_mps` | 0.2 | 告警最低车速（须严格大于） |
| `occ.consecutive_frames` | **2** | 告警连续帧 |
| `occ.max_consider_path_s_m` | 50 m | 动态查询路径长度上限 |
| `occ.lateral_buffer_m` | 0.2 m | buffer 几何距离，**不单独**产生证据 |

`OccCollisionDebug` 统计多边形数、轨迹点数、粗筛/精确查询次数和各阶段耗时。

---

## 6. 分类安全预警

### 6.1 共同执行模式（11 路 HMI）

11 个 HMI Task 都遵循：

1. 每帧先将对应 `alarm.active` 置为 `false`；
2. 读取 `classified_risk.<name>`；关闭则清零连续计数；前车 / 前 VRU 另须 `v_ego > min_ego_speed_mps`（默认 0.2），否则同样清零；
3. 遍历 processed 目标得本帧 `raw_hit`；
4. `raw_hit` 连续达门限（默认 **2**）→ `active=true`；未命中立即清零（无解除滞回）；
5. **闩锁成功时**写 `CLASSIFIED` 证据（及方向灯）；前盲区写 `FRONT_BLIND_ZONE`（WARNING）；`is_debug==1` 消失边沿（vanish）不走连续帧；
6. 流水线末 `SuppressSameIdClassifiedHmiAlarms`：同 ID 按后车 > 挤压 > 加塞 > 前车/前 VRU 关分类灯，必要时清 `front_warn`（不改账本）；
7. 日志：`LogClassifiedStatus`（仅 `active` → INFO）。

连续计数按目标确认计数器（见各 Task `ConfirmationCounter`），不是全局单计数。

### 6.2 各预警的当前判据

| Task / 告警通道 | 目标与区域 | 单帧原始命中条件 | 默认参数 / 账本要点 |
|---|---|---|---|
| `FrontVehicleCollisionAlarmTask`<br/>`front_veh_collision_warn` | 车辆；走廊 / 横穿 / 重叠 TTC（排除对向≥150°）/ `gap∈[0,d_s)` / 独立 req（见流水线 T1）；**须 `v_ego > 0.2 m/s`** | 详见 [ClassifiedRiskTask流水线.md](../../modules/safety_guardian/docs/ClassifiedRiskTask流水线.md) T1；IMM/WARN 两表见 [分类预警_测试文档.md](./分类预警_测试文档.md) §1 | 连续 **2** 帧；S-DECEL；`hard_brake=3`，`imminent_ttc=2.5`，`dist=60`；可点 `front_warn` |
| `PlatoonSafetyTask`<br/>同 `front_veh_collision_warn` | **lead topic 前车**；不判 region/OD 类型；`x>0` 且 `|y|≤2.5`（写死）；**须 `v_ego > 0.2 m/s`** | **先同向** `<=60°`，再路径碰撞：`QueryPlanningTrajectory()`× lead 在 `3.5s` 内重叠 **或** bumper `[0,2m)`；定级同前车两表（§1b） | 连续 **2** 帧；S-DECEL；`hard_brake=3`，`imminent_ttc=2.5`，`dist=40` |
| `FrontVruCollisionAlarmTask`<br/>`front_vru_collision_warn` | VRU；入口同 T1 结构；**须 `v_ego > 0.2 m/s`** | 见流水线 T2；IMM/WARN 两表见分类预警 §2 | 连续 **2** 帧；S-DECEL；`hard_brake=3`，`imminent_ttc=2.5`，`dist=25` |
| `FrontBlindZoneAlarmTask`<br/>`front_blind_zone_warn` | processed VRU；`v_ego∈[0,15) km/h` | stay：盲区 debug=1/2 连续帧；vanish：上一帧 debug=1 在盲区、本帧 id 消失。同 id 已有 FRONT_VEHICLE/FRONT_VRU 则抑制 | 连续 **2** 帧（vanish 立即）；写 `FRONT_BLIND_ZONE` WARNING + `front_warn` |
| `SideSqueezeAlarmTask`<br/>`side_squeeze_warn` | 车辆；宽侧带或高危带 | WARNING：软横 TTC≤3 或 gap≤**0.70** 且慢离；IMM：侧碰 TTC &lt;**0.8** 或切片 gap≤**0.50**，或 **fit_closing**（TTC&lt;2 / gap&lt;1.5 / 拟合 `l_dot`≥0.4，连续 2 帧，不看内收角）。任务内不再 suppress cut-in | 普通 **2** 帧（fit 旁路）；左/右灯；同 ID 灯见后处理 |
| `SideMergingAlarmTask`<br/>`side_merging_warn` | 默认 **enabled=false**；开时须 ramp APPROACH/ON | S-COLL；同 id cut-in 可 suppress 账本/灯（任务内） | **2** 帧；左/右灯 |
| `SideVruAlarmTask`<br/>`side_vru_warn` | VRU；高危侧区 | 进高危带即 WARNING；当前 `upgrade_enabled=true`：IMM=侧碰 TTC≤2.0 或间隙≤0.50；越过车头/车尾且纵向张开 &gt;2.0 → 最高 WARNING | **2** 帧；左/右灯；IMM 可进 C8 |
| `RearFastApproachingAlarmTask`<br/>`rear_fast_approach_veh_warn` | 后方同向车；须偏离侧匹配 | 间隙 TTC `<3.0s`；账本当前固定 WARNING（`imminent_ttc_coll=2.0` 保留）；`deviation_source_mask=7` | **2** 帧；后/侧灯；HMI 优先于同 ID 挤压 |
| `MultipleVruAlarmTask`<br/>`multiple_vru_warn` | 默认 **enabled=false** | VRU 数 ≥ min_count；`ClassifiedActionSeverity`（TTC≤1.5→IMM） | **2** 帧 |
| `VruAbnormalBehaviorAlarmTask`<br/>`vru_abnormal_behavior_warn` | 默认 **enabled=false** | 横冲或对向；同 ID 前 VRU 则 skip；分级同多 VRU | **2** 帧 |
| `PotentialCutInAlarmTask`<br/>`potential_cut_in_warn` | 默认 **enabled=false**；仅左右切入区车辆 | S-COLL / occupancy WARNING | **2** 帧；**只点 `front_warn`**（可被后处理清） |
| `WrongWayVehicleAlarmTask`<br/>`wrong_way_veh_warn` | 默认 **enabled=true** | 对向 + 重叠 TTC；S-DECEL（`upgrade_enabled=false` 只 WARNING） | **2** 帧 |

侧向挤压 / 汇入 / 切入分档取最严（代码从上往下先 IMM 再 WARN）。**汇入 / 切入的 IMMINENT 必须碰 TTC 与横向 TTC 同时到档**。**挤压 / 侧向 VRU（升档开时）的 IMM 为侧碰 TTC 与净空取 OR**；挤压另可用 **fit_closing**（历史 Frenet `l_dot`，不看内收角）升 IMM。汇入 WARNING 仍只看横向 TTC；切入 WARNING 还要过到达时刻纵向窗（滤掉远距超车）。横向 TTC = `(gap − 0.1 m) / v_close`（挤压 WARNING 间距路径仍用原始 gap）。`gap = |SL_l| − 自车半宽 − 目标路径法向半宽`（`0.5(|L sin θ|+|W cos θ|)`，θ 相对规划路径）。挤压 / 切入默认 `use_frenet_lat_ttc=true`（v_close=`SL_l_dot`）；关则回退车体 `vel_y_rel`。挤压同向 WARNING 横向 TTC 还要车头+速度朝路径内收 `≥4°`。切入运动学取车头与速度矢量较大者 `≥4°`（`min_inward_heading_deg`，挡住弯道内侧平行车、放过变道航向滞后）。汇入仍用 `vel_y_rel`。

| 档 | 碰撞 TTC（汇入 / 切入） | 横向 TTC（要 `v≥0.3`） | 关系（汇入 / 切入） | 挤压 / 侧 VRU IMM |
|---|---|---|---|---|
| IMMINENT | `≤ 2.0 s` | `≤ 3 s` 门内再升 | **AND** | 挤压：侧碰 &lt;**0.8s** **或** 切片 gap∈[0,**0.50**] **或** fit_closing；侧 VRU：侧碰 ≤**2.0s** **或** gap≤**0.50**（纵向远离可压回 WARN） |
| WARNING | — | `≤ 3 s` | 汇入：仅横向 TTC；切入：横向 TTC **AND** 到达纵窗 | 挤压：横 TTC≤3 **或** gap∈[0,**0.70**] 且慢离；侧 VRU：进高危带 |

| 任务 | 判断区域 | 方位 | 碰撞 TTC 接触 | 尺子 |
|---|---|---|---|---|
| 侧向挤压 | `ego_left/right_area`（soft/coll）∪ 高危带（占用 / fit） | 左带 → `left_warn` + 禁左；右带 → `right_warn` + 禁右 | 左 `L/FL/RL`；右 `R/FR/RR` | 横穿 / 间隙拉开不报；WARNING=横 TTC / 净空；IMM=侧碰 TTC **或** 贴身净空 **或** fit_closing |
| 侧向汇入 | `left/right_front_cut_in_area` ∪ `ego_left/right_area`；须 ramp APPROACH/ON | 同上左/右灯与禁侧；另需同向 `≥1 m/s`、横逼 `≥0.3`、航向差 `≤60°` | 左 `FL/F`；右 `FR/F` | 先横向 TTC ≤ 3 s；其下侧碰 TTC ≤ 2.0 → IMMINENT |
| 潜在切入 | `left/right_front_cut_in_area` | **只点 `front_warn`**；账本仍可禁加塞侧 | 左 `FL/F`；右 `FR/F` | WARNING=横向 TTC ≤ 3 s 且到达纵向窗，或 0.5 m 占位；IMM 在横向 TTC ≤ 3 s 下按侧碰 TTC ≤ 2.0 |

账本约束汇总见 Risk §5.4 / §7。

### 6.3 分类预警的当前输出边界

- Action **只读** `RiskLedger`，不读 `alarms.active`，也不直接改 `GuardianOutput`。  
- HMI：`alarms.*` → `SafetyOutputConversion` → `SafetyOutput`（权限门控；`MONITOR_ONLY` 不发）。  
- `AlarmOutput` 通道本身只有 `active`；目标 ID / 门控细节在日志与账本 `target_id` / `reason`。前盲区写 `FRONT_BLIND_ZONE` WARNING 账本，不当 Search primary。

```text
RiskLedger  → ResponseActionTask → GuardianOutput → SafetyOutput（控制）
alarms.*    → SafetyOutputConversion → SafetyOutput（告警灯）
```

---

## 7. 配置与状态生命周期

### 7.1 配置来源

- C++ 默认值：`common/config/safety_guardian_config.h`；
- 运行配置：`modules/configs/safety_guardian/safety_guardian.conf`；
- 配置解析：`common/config/safety_guardian_config_loader.cc`。

当前 `safety_guardian.conf`：多数分类 `enabled=true`（并线 / 潜在切入 / 多 VRU / VRU 异常默认关），分类 `consecutive_frames=2`；`lon_brake.response_time_sec=0.5`、`decel_gain=1.2`。观察员紧急确认 **开**（`platoon.observer_emergency_confirm_enabled=true`）；侧向 VRU 升档 **开**（`upgrade_enabled=true`）；逆行升档当前关。见 Risk 流水线后处理。

### 7.2 帧内与跨帧状态

- `AlarmOutput.active` 是帧内结果，每帧重置后重新计算；
- `consecutive_hit_frames_` 是 Task 成员，在 Task 实例生命周期内跨帧保留；
- `ClassifiedRiskTask::Reset()` 会通过管线清零所有分类预警计数；
- Prediction 和 OCC Task 本身不保留跨帧碰撞状态，其 `Reset()` 为空。

---

## 8. 当前实现边界与风险点

1. **HMI 通道是布尔**；账本另有 severity / 约束（见 Risk）。  
2. **HMI 已对外发布**（权限门控）；Action 仍不读 `alarms.active`。  
3. **连续帧按目标确认**：`ConfirmationCounter` 按 id 闩锁；不同目标不互相顶替计数。  
4. **无解除滞回**：目标 miss 即清该 id 计数；帧末 hold（1.5 s）可缓解对外观感抖动。  
5. **多区域重叠可并发多告警**；账本全量保留；HMI 同 ID 优先级由 `SuppressSameIdClassifiedHmiAlarms` 仲裁。  
6. **Prediction / OCC 只写 body 重叠**；`t > warning_ttc` 只填 `collision_info`。  
7. **OCC 刹停廊道未实质接入**。  
8. **侧向汇入强依赖 `scene_context.ramp`**，非匝道语境会漏报。  
9. **wrong-way 产品映射仍待确认**（配置注释）。  
10. **后向快速接近**：自车车速须严格大于 0.2 m/s，否则不报；偏离中才评，且目标横向侧必须等于偏离侧（正后方、对侧不报）；仅间隙 TTC；点 `rear_warn` + **目标左右灯**；不禁刹，只禁变道侧。

---

## 9. 文件职责对照

| 文件 | 职责 |
|---|---|
| `prediction_obstacle_collision_task.*` | Prediction 静/动目标的时空多边形碰撞证据 |
| `occ_collision_task.*` | 静/动 OCC 多边形与自车扫掠体的碰撞证据和性能调试 |
| `front_vehicle_collision_alarm_task.*` | 前向车辆 TTC / 急减速预警 |
| `front_vru_collision_alarm_task.*` | 前向 VRU TTC / 急减速预警 |
| `front_blind_zone_alarm_task.*` | 车头盲区 HMI：processed `region.front_blind_area`；`debug==1/2` 连续 2 帧 / `debug==1` 消失边沿；写 `FRONT_BLIND_ZONE` WARNING |
| `side_squeeze_alarm_task.*` | 侧向贴身高危目标预警 |
| `side_merging_alarm_task.*` | 侧向同向车辆收敛并线预警 |
| `side_vru_alarm_task.*` | 侧向行人/自行车预警 |
| `rear_fast_approaching_alarm_task.*` | 后方同向快速接近车辆预警 |
| `multiple_vru_alarm_task.*` | 周边多 VRU 聚集预警 |
| `vru_abnormal_behavior_alarm_task.*` | VRU 横向突进或对向行为预警 |
| `potential_cut_in_alarm_task.*` | 前侧车辆潜在切入预警 |
| `wrong_way_vehicle_alarm_task.*` | 前方车辆逆行预警 |
| `classified_risk_task.*` | 组装 11 路 HMI 顺序 |
| `classified_alarm_utils.h` | 共用门控、severity、写账本、`LogClassifiedStatus` |
| `collision_risk_task.*` | Prediction → OCC → Classified |
| `stage_info_log.h` | Risk / Active 阶段 INFO 摘要 |

配套管线见上表；几何区域见 EgoRegionMap 专文。

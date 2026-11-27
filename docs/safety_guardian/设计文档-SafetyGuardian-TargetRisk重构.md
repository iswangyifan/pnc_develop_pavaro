# 设计文档 · SafetyGuardian 目标类风险识别重构（按判断机制）

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | `ClassifiedRiskTask` 下 7 路分类预警 + `PlatoonSafetyTask` 的编队 lead FCW |
| 代码 | `modules/safety_guardian/tasks/risk/collision/`、`tasks/risk/platoon/` |
| 上游文档 | [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md)、[分类预警_测试文档.md](./分类预警_测试文档.md) |
| 状态 | 重构方案待实施；当前仍是 `ClassifiedRiskTask` + 7 个子任务，本文已同步当前分支行为 |
| 事实基线 | 2026-11-10，`safety_1109_2311` @ `d1029477`；风险门控包含 `e4341b67` 的更新 |
| 配置基线 | `modules/configs/safety_guardian/safety_guardian.conf` |

---

## 0. 阅读指引

| 读者 | 先读 | 再读 |
|---|---|---|
| 评审人 | §1 结论、§3.3 结构图、§4 门目录、§9 不一致清单 | §6 归属、§12 分阶段 |
| 执行重构的模型 / 工程师 | **§14 实施手册** | §3 伪代码、§4 门目录（逐条对照实现） |

文中"现在 / 现行为"一律指上述事实基线的风险识别代码行为；后文 `TargetRiskTask`、四个机制类和 `TargetRiskAssessment` 仍是**拟实施结构**，不是已经落地的类。门目录表格是实现合同，代码必须与表格逐行一致。

### 0.1 本次同步：相对 2026-11-05 旧基线的变化

| 变化 | 当前行为 | 本文落点 |
|---|---|---|
| 领航边界开关 | 前车 / 前 VRU 的碰撞点、TTC 时刻碰撞点、当前近端面门都受 `front_driving_clamp_to_lead` 控制；当前 conf 为 false | §3.5、§4.1 |
| 超过领航边界的 req 升级 | 仅定级时调 `WithPastLeadDecelThreshold`；通道 `past_lead_decel_mps2` 现网 4.0 m/s²，报警入口仍用通道 `hard_brake` | §4.1、§14.3 |
| 挤压占用间隙 | WARNING 可看车身 + 同宽前向延伸区；IMMINENT 只看牵引车 / 挂车真车身轮廓 | §4.2 |
| 挤压 cut-out / 弱内收 | cut-out 的缓冲侧碰和紧占用共用真轮廓 0.30 m 确认；已过车头但车身航向内收弱时收紧基础侧碰 TTC | §4.2 |
| 挤压内收门 / dwell | 近占用可豁免航向门；远处区分同向 / 对向的车身与速度航向。当前 conf 打开 presence / intent，同 ID dwell 确认后只脉冲一次 | §4.2、§9 |
| 侧 VRU 几何 | 保留专用 `VruSideGapM`（原始 width/2），不与挤压的投影半宽或轮廓净空合并 | §3.1、§4.2 |

本次同步只针对上述风险识别行为，更新四种机制的门目录、状态归属、迁移步骤和等价性验证要求。已经发生的判据变更作为新基线保留，不重新列为 TargetRisk 的待实现功能。

两件事不要混：

- **组织要改。** 7 个子任务收成一个 `TargetRiskTask` 加 4 个机制类。报警类型不再各写一套判断。
- **公共数据不新造。** 帧用 `Frame`，目标用 `WorldModelObstacle`，参数用现有 AlarmConfig 和 `TtcAndDecelProximityParams`，确认用 `TargetRiskConfirmation`，结果用改造后的 `FrontVehicleRiskAssessment`。不建与它们并列的上下文、度量、档位、状态结构。

---

## 1. 结论先行

- **内部按判断机制组织，对外接口不变。** 8 路报警（7 路分类 + 编队 lead）背后只有 4 种判断机制：纵向碰撞、横向贴近、变道间隙、视野存在。HMI 位、`RiskType`、配置 key、测试文档章节都不变。
- **7 个子任务不再保留。** `ClassifiedRiskTask` 换成 `TargetRiskTask`。前车、前 VRU、逆行、挤压、侧 VRU、后向、盲区的判断分别收进 4 个机制类。`PlatoonSafetyTask` 仍留在流水线原位，只负责选 lead、建代理，判断改调纵向机制。
- **报警类型从分岔点变成标签。** 每个目标按"它是谁"路由到某机制下的一个档位，判断完再贴上 `RiskType`。档位不是新结构，就是现有的那份 AlarmConfig。
- **每个档位统一四层**：适用 → 报警门 → 升级门（只在报警门通过后求值）→ 降级，之后再做连续帧确认。升级门沿用已经验证过的 `GradeTtcAndDecelProximity`、`GradeSideSqueeze`、`GradeSideVru`，条件一句不改。报警门必须比升级门松：升级门为真时，至少有一个报警门为真。任一报警门通过后，整组升级门都要算，不能按同名门嵌套。详见 §3.5。
- **只改结构，不改当前行为。** 现在只为制动存在的入口（前向 `inside_ds` / `required_decel`、挤压的侧碰 / `fit_closing`）登记为报警门。领航边界开关、req 的入口 / 升级双门槛、cut-out 真轮廓确认和 dwell 一次性状态都原样保留。HMI 与账本逐帧不变，以同一代码 / 配置基线的回放 diff 验收。

---

## 2. 为什么按机制，而不是留着 7 个子任务

### 2.1 8 路报警 = 4 种机制 × 目标类别 × 特例

| 机制 | 风险怎么产生 | 现在对应的报警 | 判断收进 |
|---|---|---|---|
| **纵向碰撞** | 沿行驶方向撞上：碰撞 TTC、bumper gap、`d_s`、所需减速度 | 前车、前 VRU、逆行、编队 lead | `LongitudinalCollision` |
| **横向贴近** | 被挤、被蹭：SideGap、overlap、横向 TTC、侧碰 TTC | 侧向挤压、侧向 VRU | `LateralProximity` |
| **变道间隙** | 自车要偏离时后方来车：后方 gap、`vel_x_rel`、gap TTC | 后方快速来车 | `LaneChangeGap` |
| **视野存在** | 车头盲区里有人，或上帧在、本帧消失 | 前方盲区 | `BlindZonePresence` |

### 2.2 子任务之间的交接，收成路由和归属

方向是目标相对自车随时间变化的状态，不是目标属性。这些交接如果继续留在 7 个子任务里，就是任务之间的隐式约定：

| 交接 | 现在写在哪 | 重构后 |
|---|---|---|
| 对向车不报前车，交给逆行 | 前车循环 `IsOncomingVehicle` 后 `continue`，`AssessFrontVehicleRisk` 里又判一次 | 路由一次。逆行档关闭时也不回落到前车档 |
| 后起源 / 侧起源不报前车 | `rear_origin` / `side_origin` | 留在纵向机制的适用层 |
| 侧向 VRU 越过车头、往外走时压回 WARNING | `SideVruAlarmTask::Execute` 的 `lon_departing` 分支 | 留在横向机制的降级层 |
| 盲区遇同 ID 前碰证据则不出 | `HasFrontCollisionForTarget` | 归属，写出前查账本 |
| 同 ID 报警灯：后向 > 挤压 > 前车 / 前 VRU | `SuppressSameIdClassifiedHmiAlarms` | 账本写完后调这同一个函数 |

### 2.3 前 VRU 现在就是一份拷贝

前车、前 VRU、逆行、编队 lead 的判断结构一致，差别是门限和开关（§4.1）。前 VRU 仍把 `AssessFrontVehicleRisk` 的适用与报警门逻辑内联在 `front_vru_collision_alarm_task.cc` 的 `Execute` 里，定级前也单独调用 `WithPastLeadDecelThreshold`。按子任务各写一份，这份拷贝还会再出现。

---

## 3. 整体架构

### 3.1 公共数据：用现成的，只改结果单

| 需要的东西 | 用现有的 | 不新造 |
|---|---|---|
| 一帧的自车、障碍物、区域图、规划、领航、时间戳、报警、账本 | `Frame` | 不包一层上下文。车头车尾、偏离侧、意图侧各机制用现有函数自己算，口径本来就不同，不算进 `Frame` |
| 一个目标 | `WorldModelObstacle`（已有 `region`、`collision_info`、`sl_coordinate`、`front_gap`、`frenet_fit`、`is_platoon_lead`） | 不做度量缓存。gap、`d_s`、req、SideGap、横向 TTC 继续调 `classified_alarm_utils.h` 里的函数，在 `Evaluate` 里现算 |
| 目标是车还是 VRU、是不是对向 | `IsVehicle` / `IsVru` / `IsOncomingVehicle` | 不定义类别枚举 |
| 横向度量 | 挤压继续用 `SideGapM`、body / corridor 两次 `CurrentOverlapGap`；侧 VRU 保留其 cc 内的 `VruSideGapM` | 不为统一机制强行合并间隙口径，也不新增公共 Metrics 类型 |
| 档位参数 | 现有 AlarmConfig + `TtcAndDecelProximityParams`。编队沿用 `LeadRiskConfig`，前 VRU 同样拷进一份 `FrontVehicleCollisionAlarmConfig` 局部变量；前向升级前再调现有 `WithPastLeadDecelThreshold` 得到局部 `severity_grade` | 不定义 Profile 结构体；不修改共享 / 原始 `grade` |
| 跨帧确认、停留、滞回 | 机制类的成员，类型仍是 `TargetRiskConfirmation`、`unordered_set`、`unordered_map`，从现在的任务成员搬过去 | 不包一层状态结构 |
| 单目标结果 | **改造** `FrontVehicleRiskAssessment`，见 §3.2。这是唯一的结构改动 | 不另做一张结果单 |
| 写账本、同 ID 去重 | `AppendClassifiedEvidenceWithSeverity`、`SuppressSameIdClassifiedHmiAlarms`、`HasFrontCollisionForTarget` | 不建写出器类、归属类 |

机制类是判断代码的归处，不是新的公共数据。确实要新的公共结构时，先在 MR 里说明现有的为什么不够。

### 3.2 结果单：`FrontVehicleRiskAssessment` 改为 `TargetRiskAssessment`

`front_vehicle_risk.h` 里对外真正用到的是 `hit`、`gate`、`severity`。`hit` 改名为 `warning`。四个机制都写这张结果单，文件改名为 `target_risk_assessment.h`。

```cpp
struct TargetRiskAssessment {
  // ---- 四层结果，各机制通用。下面 4 个布尔和 3 个原因是新增 ----
  bool applicable = false;
  bool warning = false;                     // 至少一条报警门成立。尚未确认；severity 仍可能是 IMMINENT
  const char* gate = "fail_gates";          // 原字段：命中的报警门；未命中时为诊断值
  bool upgrade = false;                     // 报警门未过时恒为 false
  const char* upgrade_gate = "-";
  const char* downgrade_reason = "-";       // upgrade_disabled / imminent_pending / lon_depart / ...
  bool left = false;
  bool right = false;
  bool confirm_bypass = false;              // 挤压 fit_closing：普通确认失败也仍输出
  RiskSeverity severity = RiskSeverity::NONE;  // 只能由 FinalizeSeverity 写

  // 写出账本用。前向 req 仍可在写出时用 OptionalRequiredEgoDecel 再算一遍
  double gap_m = 0.0;
  double ttc_lat = 0.0;
  double v_close = 0.0;
};

inline void FinalizeSeverity(TargetRiskAssessment* a) {
  if (!a->warning) {
    a->upgrade = false;
    a->severity = RiskSeverity::NONE;
    return;
  }
  const bool downgraded = std::strcmp(a->downgrade_reason, "-") != 0;
  a->severity = (a->upgrade && !downgraded) ? RiskSeverity::IMMINENT
                                            : RiskSeverity::WARNING;
}
```

`gate` 和 `severity` 不改名，`reason` 里拼的仍是 `gate`。原来的 `hit` 改成 `warning`：至少一条报警门成立。它不是 `RiskSeverity::WARNING`。`warning` 为真时，`severity` 可以是 `WARNING`，也可以是 `IMMINENT`。

旧结构上其余 14 个布尔量不进入这张结果单。其中 5 个就是 §4.1 的报警门，已经由 `warning` 和 `gate` 表达，不再单独留名：

| 旧字段 | 就是报警门 |
|---|---|
| `driving_hit` | `corridor_coll_ttc` |
| `crossing_hit` | `crossing_coll_ttc` |
| `overlap_hit` | `overlap_coll_ttc` |
| `decel_hit` | `required_decel`。这和升级门里的 `decel_hit` 不是同一个条件 |
| `inside_ds` | `inside_ds` |

剩下的 `in_corridor`、`in_crossing`、`front_contact`、`collision_ttc_ok`、`rear_origin`、`side_origin`、两个 `lead_ok`、`crossing_heading_ok` 是算这些门时的局部量，只留在 `EvaluateForward` 里面，供现有调试日志使用。帧汇总里的 `region`、`skip_rear`、`skip_side` 也在那里计数。

`GradeTtcAndDecelProximity` 增加一个 `TargetRiskAssessment*` 出参的重载，把内部已有的 `gap_hit` / `decel_hit` / `ttc_hit` 写进 `upgrade` / `upgrade_gate`。原签名保留并转调，现有单测不改。

### 3.3 结构图

> Cursor / 钉钉预览多为 Mermaid 8.8.x。不要用 `subgraph ID["中文"]`、子图内 `direction`、节点内换行标签、边标签里的特殊符号。

**图 1：7 个子任务收成 4 个机制**

```mermaid
flowchart TB
  subgraph OLD
    O1[FrontVehicle Task] --> OH[SuppressSameId]
    O2[FrontVru Task] --> OH
    O3[FrontBlindZone Task] --> OH
    O4[SideSqueeze Task] --> OH
    O5[SideVru Task] --> OH
    O6[RearFast Task] --> OH
    O7[WrongWay Task] --> OH
    O8[PlatoonSafety Task]
  end
  subgraph NEW
    F[Frame] --> T[TargetRiskTask]
    T --> R[route by IsVehicle IsVru IsOncoming]
    R --> M1[LongitudinalCollision]
    R --> M2[LateralProximity]
    R --> M3[LaneChangeGap]
    R --> M4[BlindZonePresence]
    M1 --> A[TargetRiskAssessment]
    M2 --> A
    M3 --> A
    M4 --> A
    A --> W[AppendEvidence then SuppressSameId]
    P[PlatoonSafetyTask] --> M1
  end
```

左边每个子任务自己循环、自己判断。右边 `TargetRiskTask` 读 `Frame`，按目标身份路由，四个机制写同一张结果单，再调现有的写账本和去重函数。编队任务还在原位，只把判断交给纵向机制。

**图 2：流水线位置**

```mermaid
flowchart TD
  RA[RiskAssessmentTask] --> PR[PlanningRiskTask]
  PR --> DM[DynamicsMonitorTask]
  DM --> CR[CollisionRiskTask]
  CR --> PC[PredictionObstacleCollisionTask]
  PC --> OC[OccCollisionTask]
  OC --> TS[TargetRiskTask]
  TS --> PS[PlatoonSafetyTask]
  PS --> OE[Observer and alarm hold]
  OE --> RS[ResponseActionTask]
  style TS fill:#ffe9b3
  style PS fill:#ffe9b3
```

`TargetRiskTask` 取代 `ClassifiedRiskTask`，仍在 `CollisionRiskTask` 里面、`PlatoonSafetyTask` 之前。

**图 3：一个目标在一个机制里**

```mermaid
flowchart TD
  A[obstacle and existing config] --> B{applicable}
  B -->|no| X1[skip]
  B -->|yes| C{warning gates OR}
  C -->|no| X2[miss]
  C -->|yes| D{upgrade gates OR}
  D -->|no| W[WARNING]
  D -->|yes| E{downgrade}
  E -->|yes| W
  E -->|no| I[IMMINENT]
  W --> F{confirmation}
  I --> F
  F -->|hold| X3[no emit]
  F -->|ok| G[candidate then HMI and ledger]
```

**图 4：类关系（公共类型都是现成的）**

```mermaid
classDiagram
  class TargetRiskTask {
    +Execute(Frame*) bool
  }
  class LongitudinalCollision {
    -vehicle_confirmation_ TargetRiskConfirmation
    -vehicle_imminent_ TargetRiskConfirmation
    -vru_confirmation_ TargetRiskConfirmation
    -opening_exempt_ids_
  }
  class LateralProximity {
    -squeeze_confirmation_ TargetRiskConfirmation
    -fit_closing_confirmation_ TargetRiskConfirmation
    -high_risk_dwell_first_sec_
    -vru_confirmation_ TargetRiskConfirmation
  }
  class LaneChangeGap {
    -confirmation_ TargetRiskConfirmation
  }
  class BlindZonePresence {
    -prev_debug1_ids_
    -stay_counter_
  }
  class Frame
  class WorldModelObstacle
  class TargetRiskAssessment
  class TargetRiskConfirmation
  TargetRiskTask --> LongitudinalCollision
  TargetRiskTask --> LateralProximity
  TargetRiskTask --> LaneChangeGap
  TargetRiskTask --> BlindZonePresence
  TargetRiskTask --> Frame
  Frame --> WorldModelObstacle
  LongitudinalCollision --> TargetRiskConfirmation
  LateralProximity --> TargetRiskConfirmation
  LongitudinalCollision ..> TargetRiskAssessment
  LateralProximity ..> TargetRiskAssessment
```

`TargetRiskAssessment` 是改过字段的 `FrontVehicleRiskAssessment`。`TargetRiskConfirmation` 是现有类。图里的 `unordered_set` / `unordered_map` 成员就是现在任务里的那些，换了宿主。

**图 5：一帧时序**

```mermaid
sequenceDiagram
  participant CR as CollisionRiskTask
  participant TS as TargetRiskTask
  participant LG as LedgerAlarms
  participant PS as PlatoonSafetyTask
  CR->>TS: Execute(frame)
  loop each obstacle in Frame
    TS->>TS: route then Evaluate
    TS->>TS: Confirm on mechanism members
  end
  TS->>LG: AppendEvidence in section 6 order
  TS->>LG: blind zone then SuppressSameId
  CR->>PS: Execute(frame)
  PS->>PS: build lead proxy
  PS->>TS: LongitudinalCollision lead config
  PS->>LG: PLATOON_LEAD_FCW or front lamp
```

### 3.4 `TargetRiskTask::Execute`

判断顺序和短路必须与这段一致。名字可以改，类型不要改成新结构。

```cpp
bool TargetRiskTask::Execute(Frame* frame, GuardianOutput*) {
  auto* alarms = &frame->mutable_safety_codriver_model()->alarms;
  auto* ledger = &frame->mutable_safety_codriver_model()->risk_ledger;
  ClearOwnAlarms(alarms);   // 只清 7 个分类功能位，方位灯不清

  const auto& root = Config();
  const EgoState& ego = frame->ego_model().State();
  const double speed = frame->ego_model().SpeedMpsOr(0.0);
  const double now = frame->timestamp_sec();
  const auto ego_path = frame->ego_model().HasPathGeometry()
      ? frame->ego_model().PredictedTrajectory().PathPointsAsTrajectory()
      : std::vector<WorldModelTrajectoryPoint>{};

  // 帧级启用门：只决定本帧是否检查这一类预警，不表示某个目标已经有风险。
  // 通过后仍须逐目标判断适用条件、报警门、升级 / 降级门和连续帧确认。
  // Enabled / RearEnabled / BlindSpeedOk 是本文的伪代码辅助函数，非现有接口。
  // Enabled 表示 config.enabled && 车速有效 && speed > config.min_ego_speed_mps；
  // speed 单位为 m/s，门限相等时不启用，沿用各旧任务的提前返回条件。
  // 只用局部布尔表达启用状态，不为这些开关新增 ActiveProfiles 结构体。

  // 前车碰撞预警：功能开启且自车速度满足前车配置。
  const bool vehicle_on = Enabled(root.classified_risk.front_vehicle_collision, speed);
  // 前方 VRU 碰撞预警：与侧向 VRU 分开启用、分开维护确认状态。
  const bool vru_on = Enabled(root.classified_risk.front_vru_collision, speed);
  // 逆行车辆预警；关闭时，对向车也不回落到前车预警通道。
  const bool oncoming_on = Enabled(root.classified_risk.wrong_way_vehicle, speed);
  // 侧向挤压预警：功能开启且自车速度满足挤压配置。
  const bool squeeze_on = Enabled(root.classified_risk.side_squeeze, speed);
  // 侧向 VRU 预警：功能开启且自车速度满足侧向 VRU 配置。
  const bool side_vru_on = Enabled(root.classified_risk.side_vru, speed);
  // 后方快速来车预警：除启用 / 车速门外，还须有 ResolveDeviationSide 偏离侧。
  // 无偏离侧时重置该路确认状态；不能把后方来车一概当成需要报警。
  const bool rear_on = RearEnabled(root, *frame);
  // 前方盲区预警：检查功能开关与配置速度上限；当前配置对应 [0, 15) km/h。
  // BlindSpeedOk 内把 m/s 换算为 km/h，沿用旧任务的有效性与严格上限判断。
  const auto& blind_config = root.classified_risk.front_blind_zone;
  const bool blind_on = blind_config.enabled &&
                        BlindSpeedOk(speed, blind_config.max_ego_speed_kph);

  // 以下机制级 BeginFrame 负责逐路分派：on=true 才调用该路确认器的 BeginFrame；
  // on=false 则 Reset 该路状态，本帧不对该路执行 BeginFrame / Observe / EndFrame。
  // Reset 防止功能关闭或车速不满足后，恢复时继续累计中断前的命中次数。
  // 例如：命中 1 帧 → 车速不满足 → 恢复后再命中，应从 1 重新确认。
  // 只重置对应预警，不重置整个机制，避免清掉同机制内其他仍启用预警的状态。
  lon_.BeginFrame(now, root.risk.confirmation_max_gap_sec, vehicle_on, vru_on, oncoming_on);
  lat_.BeginFrame(now, root.risk.confirmation_max_gap_sec, squeeze_on, side_vru_on);
  rear_.BeginFrame(now, root.risk.confirmation_max_gap_sec, rear_on);
  // 盲区不使用 TargetRiskConfirmation；关闭或速度不满足时清连续计数和上帧 ID。
  if (!blind_on) blind_.Reset();

  // 局部 vector，元素是 障碍物指针 + TargetRiskAssessment。不定义 CandidateSet
  std::vector<Hit> lon_vehicle, lon_vru, lon_oncoming, lat_squeeze, lat_vru, rear_hits;

  for (const auto& obstacle : frame->world_model().QueryProcessedPredictionObstacles()) {
    if (obstacle.is_platoon_lead) continue;                 // lead 只由 PlatoonSafetyTask 送入
    // 路由只看是谁，不看风险大小。一个目标可以同时进多个机制
    if (classified_alarm::IsVehicle(obstacle)) {
      const bool oncoming = classified_alarm::IsOncomingVehicle(
          obstacle, ego, root.classified_risk.wrong_way_vehicle);
      if (oncoming) {
        if (oncoming_on) Collect(&lon_oncoming, &obstacle, lon_.EvaluateOncoming(obstacle, *frame));
      } else if (vehicle_on) {
        Collect(&lon_vehicle, &obstacle,
                lon_.EvaluateForward(obstacle, *frame, ego_path,
                                     root.classified_risk.front_vehicle_collision, grade_vehicle));
      }
      if (squeeze_on) Collect(&lat_squeeze, &obstacle, lat_.EvaluateSqueeze(obstacle, *frame));
      if (rear_on) Collect(&rear_hits, &obstacle, rear_.Evaluate(obstacle, *frame));
    } else if (classified_alarm::IsVru(obstacle)) {
      if (vru_on) Collect(&lon_vru, &obstacle, lon_.EvaluateVru(obstacle, *frame, ego_path));
      if (side_vru_on) Collect(&lat_vru, &obstacle, lat_.EvaluateVru(obstacle, *frame));
    }
  }
  lon_.EndFrame();
  lat_.EndFrame();
  rear_.EndFrame();

  WriteLongitudinal(lon_vehicle, lon_vru, lon_oncoming, frame);   // 前车：全部已确认目标入账
  WriteLateral(lat_squeeze, lat_vru, frame);                      // 每档一个代表
  WriteRear(rear_hits, frame);
  if (blind_on) blind_.EvaluateAndMaybeWrite(*frame, ledger, alarms);  // 读刚写完的纵向证据
  classified_alarm::SuppressSameIdClassifiedHmiAlarms(alarms, *ledger);
  return true;
}
```

`Collect` 只收下 `warning == true` 且确认通过的结果。确认调用在机制类里，用它自己的 `TargetRiskConfirmation`：

```cpp
// 报警门没过的目标不 Observe。fit_closing 旁路时，普通计数仍然累加
bool LongitudinalCollision::AcceptVehicle(uint32_t id, TargetRiskAssessment* a) {
  if (!a->warning) return false;
  const bool observed = vehicle_confirmation_.Observe(id, vehicle_frames_);
  if (a->severity == RiskSeverity::IMMINENT &&
      !vehicle_imminent_.Observe(id, vehicle_frames_)) {
    a->downgrade_reason = "imminent_pending";
    FinalizeSeverity(a);                       // 压回 WARNING，报警保留
  }
  return observed;
}
```

逆行档被关掉时，对向车不进入前车档。现在前车无论逆行开没开都跳过对向车，这个行为保持。

### 3.5 报警门必须盖住升级门

升级门已经验证过，重构只改它的调用位置，不改它的条件。报警门是它的外壳，只能更松，不能把它挡住。

必须写成这样：

```cpp
if (任一报警门) {                 // 松
  if (任一升级门) IMMINENT;       // 整组都算，用现有 Grade 函数
  else WARNING;
}
```

不能写成同名嵌套。下面这样会把已经会升级的组合挡在升级门外面：

```cpp
if (side_coll 报警) { if (imminent_coll) IMMINENT; }   // 挡掉 dwell 报警 + 侧碰升级
if (warning_gap 报警) { if (imminent_gap) IMMINENT; }  // 挡掉 ttc_lat 报警 + 占用升级
if (required_decel 报警) { if (decel_hit) IMMINENT; }  // 挡掉 inside_ds 报警 + decel 升级
```

同名的报警门往往比升级门更严，它只是外壳上的一个入口，不是升级门的前提。对应关系如下。升级门多出来的限制保持在升级门里，不要抄进报警门。

| 升级门（条件保持现实现） | 报警门比它松在哪 | 不能加到报警门上的限制 |
|---|---|---|
| 纵向 `gap_hit` | 与 `inside_ds` 用同一次 `BumperGapInsideSafetyDist`（`gap < d_s`）。`gap_hit` 另外要求 `side_ttc_ok`，且不是 opening exempt | 不要把 `side_ttc_ok` 写进 `inside_ds`。现在「车头碰、无横向重叠、升级 TTC > 2.5 s」只报警、不升级 |
| 纵向 `decel_hit` | 不要求走廊，也不要求当前近端面 `lead_ok`。`required_decel` 报警门要求区域资格，且仅在开启领航截断时检查当前近端边界。超过领航边界的升级可用更高 req 门槛 | 升级门在任一报警门通过后求值。`inside_ds` 或碰撞 TTC 报警时，`decel_hit` 仍要算；不得把 `severity_grade` 的 4.0 门槛回灌到报警入口 |
| 纵向 `ttc_hit` | 报警碰撞门用报警 TTC（3.5 / 3.0），升级用更短的升级 TTC。`soft_near` 不要求 `lead_ok` | opening exempt 只去掉 `gap_hit` 和 `decel_hit`，不能放到报警门上，否则 `ttc_hit` 一起被挡 |
| 挤压 `imminent_coll` / `intruding_coll` | 不看 `allow_motion`，侧别是宽侧带或高危带；仍保留 cut-out 真轮廓确认。`side_coll` 报警门要求 `allow_motion`，写出侧别还要求宽侧带 | `allow_motion` 只留在运动类报警门。dwell / signal 报警时，升级门照算（§9 第 1 条）；不要漏搬共享的 cut-out 确认 |
| 挤压 `imminent_gap` | 只看 body-only 轮廓净空在 [0, 0.50]，cut-out 收紧为 [0, 0.30]。`warning_gap` 还要 `allow_motion`、远离速度、`on_side`，并用可前伸的 corridor 净空 | 不要挂在 `warning_gap` 下面。`ttc_lat` 报警、远离速度 > 1.0 时，真车身占用仍可升级；只有前伸区贴近不能凭占用升级 |
| 挤压 `fit_closing` | 与 `fit_closing` 报警门同条件。这是边界，报警门不能再加条件 | 漏掉这个报警门，这条升级就没有入口 |
| 侧 VRU `imminent_coll` / `imminent_gap` | 报警门是高危带。没进高危带现在就 `continue`，升级不会单独输出 | 不要把报警门收成「侧碰或 gap ≤ 0.50」，否则高危带里只该 WARNING 的目标会被漏掉 |

适用层在报警门之前，加严同样会挡住升级门。适用条件保持现有的提前 return，不新增。降级在升级门之后，只把 IMMINENT 压回 WARNING，不取消报警。

前 VRU 与前车共用 `EvaluateForward` 的报警门，差别只有三处，都用现有参数表达：

| 差别 | 前车 | 前 VRU 现在 | 合并后 |
|---|---|---|---|
| 类别 | 函数入口 `IsVehicle` | 任务入口 `IsVru` | 路由负责。函数里不再查 `IsVehicle`。编队调用前自己查，见 §7 |
| 横穿航向门 | (15°, 165°) | 无 | 前 VRU 把航向区间设成 `min >= max`，现有写法会把它当成关闭 |
| opening exempt | 无 | 报警门命中后才求值，并写入下一帧集合 | 只在 `EvaluateVru` 里、升级门之前做 |

其余已核对过是同一口径：走廊 / 横穿的接触区、`collision_ttc_ok` 与 `PassesCollisionTtc`（在 `ttc < config.ttc_sec` 下）、`lead_ok`。`IsOncomingVehicle` 对非车辆恒为 false，留在函数里对 VRU 无影响。

---

## 4. 四种机制

档位一列写的是现有配置，不是新类型。

### 4.1 纵向碰撞 `LongitudinalCollision`

| 参数 | 前车 `front_vehicle_collision` | 前 VRU `front_vru_collision` | 逆行 `wrong_way_vehicle` | 编队 `platoon`，经 `LeadRiskConfig` |
|---|---|---|---|---|
| 报警 TTC | 3.5 | 3.5 | 3.0 | 3.0 |
| 升级 TTC | 2.0 | 2.0 | 2.5（对向目标改用 `risk.oncoming_imminent_ttc_sec`，当前也是 2.5） | 2.0 |
| `hard_brake_decel` | 报警入口 3.0；升级通常 3.0，满足 past-lead 条件时 4.0 | 报警入口 3.0；升级通常 3.0，满足 past-lead 条件时 4.0 | 3.0 | 3.0，领航自身豁免 past-lead 调整 |
| 软近窗 | 60 | 25 | 无（告警已要求 body-overlap，不走 soft_near） | 40 |
| IMM 前方区 | — | — | **须** `front_driving_area`（仅 FRONT/FL/FR 最高 WARN） | — |
| IMM 覆盖度 | — | — | 当前碰撞覆盖度：自车预测轨迹@ttc × 目标当前框 的横向重叠 / 自车宽 ≥ 0.20 | — |
| `side_upgrade_max_ttc` | 2.5 | 2.5 | 关 | 关 |
| 横穿航向门 | (15°, 165°) | 无 | — | 继承前车，产品不测 |
| `required_decel` 横向重叠 | conf，当前姿态 | conf，当前姿态 | 默认 | 固定当前姿态 |
| `lead_ok` | 仅 `front_driving_clamp_to_lead=true` 时检查；当前 conf 为 false，旁路 | 同前车 | 不使用 | 恒真，看 `obstacle.is_platoon_lead` |
| opening exempt | 否 | 进 4.0 / 出 3.0 m/s | 否 | 否 |
| `d_s` | 表 | 表 | 表 | 表 − 0.5 m，`LonBrakeSafetyDistM` 现有逻辑 |
| 升级开关 | 恒开 | 恒开 | 仅 `upgrade_enabled`（无目标车速上沿） | 恒开 |
| 融合帽 / Cap | **已删除**；Grade 直入账；后碰/远后距仅 Observer 升急否决 | 同左 | 同左 | 领航仍按现有路径豁免短跟踪等 |
| 升级独立确认 | 是 | 否 | 否 | 否 |
| 入账 | 全部已确认 | 代表 | 代表 | proxy |

**领航边界：先分入口门控，再分升级参数**

`enforce_lead_bound = root.ego_region_map.front_driving_clamp_to_lead`，当前 conf 为 **false**（结构体默认值仍为 true）。前车 / 前 VRU 三处门控必须一起搬：

| 门 | clamp=true，且不是领航自身 | clamp=false |
|---|---|---|
| `corridor_lead_ok`（走廊与非走廊 / 非横穿重叠入口） | `CrossingCollisionWithinLeadRear`：碰撞点与当前 lead 后界比较 | 直接 true |
| `crossing_lead_ok` | `CrossingCollisionWithinLeadRearAtTtc`：碰撞 TTC 时刻的 lead 后界 | 直接 true |
| `required_decel` 的近端面门 | `CurrentForwardTargetWithinLeadRear`：当前目标近端面与 lead 后界比较 | 不因超过 lead 而否决 |

`inside_ds` **原本就不受上述三道领航边界门限制**；关闭 clamp 也不等于无条件报警，仍须满足各入口自己的风险条件。`front_blind_area` 的独立领航截断不受该开关影响。编队代理不遮挡自身。

报警门使用原始 `grade`；只有命中报警门后，前车 / 前 VRU 的定级才调 `WithPastLeadDecelThreshold` 得到局部 `severity_grade`：

- 仅 clamp=false、非领航自身，且有效 `FrontObstacleNearSM` > 有效 `LeadRearPathS + 1e-6` 时才调整；边界包含 `front_driving_lead_bound_margin_m`。比较沿路径的 s，**不是**车体系 x 或世界系 x。
- 升级 req 门槛取不低于原门槛的通道 `past_lead_decel_mps2`（`classified_risk.front_vehicle_collision` / `front_vru_collision`），当前 conf 各为 **4.0 m/s²**；无有效边界、边界内 / 恰好边界、开启 clamp、领航自身都沿用原门槛。
- 报警入口仍用 **3.0 m/s²**。req 落在 [3.0, 4.0) 的目标仍会报警、累加确认；若 TTC / 安全距离另一路命中，仍可独立升级。不要把这个调整实现成最终 severity 的统一封顶或新增降级原因。
- `GradeTtcAndDecelProximity` 内的 `independent_decel` 资格也使用传入的 `severity_grade`，但不改变 TTC、`inside_ds`、opening exempt、融合帽、连续帧确认或下游制动退出规则。逆行档当前不调用此参数调整，不因共用 `GradeForward` 而顺带加上。

**适用**

| 条件 | 谁 |
|---|---|
| 非走廊非横穿，且后起源或侧起源 → 跳过 | 前车、前 VRU、编队 |
| 非走廊非横穿，且既无"车头碰且 TTC 达标"也无 `inside_ds` → 跳过 | 前车、前 VRU、编队 |
| 走廊，或 FRONT / FL / FR 碰撞 | 逆行 |
| 同向 ≤ 60°、lead topic 新鲜、间隙能解析 | 编队，仍在 `PlatoonSafetyTask` |

**报警门**。`gate` 优先级沿用现在：`inside_ds` > `required_decel` > 走廊 > 横穿 > 重叠。编队单测在 `reason` 里查 `inside_ds`。

| gate | 条件 | 前车 | 前 VRU | 逆行 | 编队 |
|---|---|---|---|---|---|
| `corridor_coll_ttc` | 走廊 ∧ 碰撞 TTC < 报警 TTC ∧ `corridor_lead_ok` | ✓ | ✓ | | ✓ |
| `crossing_coll_ttc` | 横穿 ∧ TTC 达标 ∧ 航向门 ∧ `crossing_lead_ok` | ✓ | ✓（无航向门） | | ✓ |
| `overlap_coll_ttc` | 非走廊非横穿 ∧ TTC 达标 ∧ `corridor_lead_ok` | ✓ | ✓ | | ✓ |
| `inside_ds` | 与 `gap_hit` 同一次 `BumperGapInsideSafetyDist`（`gap < d_s`）。不要求 `side_ttc_ok` | ✓ | ✓ | | ✓ |
| `required_decel` | （走廊，或横穿且 TTC 达标）∧ req 横向重叠 ∧ req ≥ **原始** `hard_brake` ∧（clamp 关闭，或领航自身，或当前近端面 `lead_ok`） | ✓ | ✓ | | ✓ |
| `wrong_way_coll` | 目标速度 ≥ 1.0 ∧ 对向 ∧ 碰撞 TTC < 3.0 | | | ✓ | |

`inside_ds` 和 `required_decel` 原来是制动入口。登记成报警门后，亮灯行为不变。`required_decel` 比 `decel_hit` 严，不能当成 `decel_hit` 的外壳，见 §3.5。

**升级门**（四档都走 `GradeTtcAndDecelProximity`）

先过资格，不过就停在 WARNING：`inside_ds`，或车头碰且 TTC < 报警 TTC，或 `soft_near`，或 `independent_decel`。

| upgrade_gate | 条件 |
|---|---|
| `ttc_hit` | （车头碰或 `soft_near`）∧ 升级 TTC ≤ 升级门限。对向用 `oncoming_imminent_ttc`。逆行：**不走** `soft_near`；IMM 另须 `front_driving_area` + 当前碰撞覆盖度 ≥20% |
| `gap_hit` | 非 opening exempt ∧ `side_ttc_ok` ∧ gap < `d_s` |
| `decel_hit` | 非 opening exempt ∧（`side_ttc_ok` 或 req 横向重叠）∧ req ≥ 本次定级参数的 `hard_brake`（前车 / 前 VRU 满足 past-lead 时用调整后门槛） |

`side_ttc_ok` = 当前横向重叠，或 `side_upgrade_max_ttc < 0`，或升级 TTC 落在 `[0, side_upgrade_max_ttc]`。升级 TTC 用 `CollisionUpgradeTtcSec`：有 `ego_lane_centerline` / `lead_history` 时 yaw-rate 命中不截断；二者皆无（裸恒 ω）时只在 `yaw_rate_no_kappa_upgrade_horizon_sec` 内可信。

只有车头碰、没有当前横向重叠、且升级 TTC > 2.5 s 时，`inside_ds` 亮灯但不升级。

**降级**

| downgrade_reason | 条件 | 谁 |
|---|---|---|
| `upgrade_disabled` | `AllowsWrongWayUpgrade` 为假 | 逆行 |
| `fusion_cap` | **已删除**（原 `CapObstacleEvidenceSeverity`）；勿再写 | — |
| `imminent_pending` | 升级连续不足，确认阶段写 | 前车 |

`tracking_times` 仍由 `RiskAssessmentTask` 做，不在这里。

**图 6**

```mermaid
flowchart TD
  S[obstacle] --> P{oncoming config}
  P -->|yes| OW{corridor or front contact}
  OW -->|no| SK[skip]
  OW -->|yes| WW{speed and coll TTC ok}
  WW -->|no| SK
  WW -->|yes| UG
  P -->|no| OR{corridor or crossing}
  OR -->|no| RO{rear or side origin}
  RO -->|yes| SK
  RO -->|no| NC{front contact TTC or inside_ds}
  NC -->|no| SK
  NC -->|yes| WG
  OR -->|yes| WG{warning gates OR}
  WG -->|no| SK
  WG -->|yes| UG{upgrade eligible}
  UG -->|no| WR[WARNING]
  UG -->|yes| UH{ttc or gap or decel hit}
  UH -->|no| WR
  UH -->|yes| CP{downgrade}
  CP -->|yes| WR
  CP -->|no| IM[IMMINENT]
```

**伪代码**。报警门搬自当前 `AssessFrontVehicleRisk`（入口过滤之后至 `result.hit` / `gate`）；定级块是 `if (result.hit)` 内的参数调整 + `GradeTtcAndDecelProximity`（**无融合帽/Cap**）。不要再按旧版本的 52–139 / 140–145 行边界机械剪切。定级单独一步，因为前 VRU 要在两步之间求 opening exempt。

```cpp
TargetRiskAssessment LongitudinalCollision::EvaluateForward(
    const WorldModelObstacle& obstacle, const Frame& frame,
    const std::vector<WorldModelTrajectoryPoint>& ego_path,
    const FrontVehicleCollisionAlarmConfig& config,
    const classified_alarm::TtcAndDecelProximityParams& grade) {
  TargetRiskAssessment a;
  const EgoState& ego = frame.ego_model().State();
  if (classified_alarm::IsOncomingVehicle(
          obstacle, ego, Config().classified_risk.wrong_way_vehicle)) {
    return a;                                            // 对 VRU 恒为 false
  }
  // 当前 AssessFrontVehicleRisk 的适用与五个报警门原样搬入。
  // lead_ok 受 clamp 开关控制，入口始终使用原始 grade。
  if (!a.warning) return a;
  const auto severity_grade = classified_alarm::WithPastLeadDecelThreshold(
      grade, obstacle, ego, frame.input_snapshot(), ego_path,
      Config().ego_region_map,
      Config().classified_risk.front_vehicle_collision.past_lead_decel_mps2);
  GradeForward(obstacle, ego, frame, severity_grade, /*opening_exempt=*/false, &a);
  return a;
}

TargetRiskAssessment LongitudinalCollision::EvaluateVru(...) {
  // 任务里把 FrontVruCollisionAlarmConfig 同名字段拷进 FrontVehicleCollisionAlarmConfig
  // 航向门设成无效区间。与 LeadRiskConfig 同一做法
  TargetRiskAssessment a = WarningGates(...);            // 与 EvaluateForward 同一段，不含定级
  if (!a.warning) return a;
  const bool exempt = EvaluateOpeningExempt(obstacle);   // 沿用原函数，写 next 集合
  const auto severity_grade = classified_alarm::WithPastLeadDecelThreshold(
      grade, obstacle, ego, frame.input_snapshot(), ego_path,
      Config().ego_region_map,
      Config().classified_risk.front_vru_collision.past_lead_decel_mps2);
  GradeForward(obstacle, ego, frame, severity_grade, exempt, &a);
  return a;
}

void LongitudinalCollision::GradeForward(..., bool opening_exempt, TargetRiskAssessment* a) {
  classified_alarm::GradeTtcAndDecelProximity(..., opening_exempt, a);  // 填 upgrade / upgrade_gate
  // CapObstacle / fusion_cap 已删除；Grade 结果直写。
  FinalizeSeverity(a);
}

TargetRiskAssessment LongitudinalCollision::EvaluateOncoming(...) {
  TargetRiskAssessment a;
  // 现 WrongWayVehicleAlarmTask::EvaluateWrongWay + gate 段。走廊口径只看 front_driving_area
  // 与前车的 in_corridor 不同，不要并进 WarningGates
  if (!a.warning) return a;
  if (!classified_alarm::AllowsWrongWayUpgrade(&obstacle, config)) {
    a.downgrade_reason = "upgrade_disabled";
    FinalizeSeverity(&a);                                // WARNING，不再跑升级门
    return a;
  }
  GradeForward(..., /*opening_exempt=*/false, &a);
  return a;
}
```

opening exempt 的两个集合留在 `LongitudinalCollision` 上。只对报警门命中的目标求值，`EndFrame` 里交换，和现在 `opening_exempt_ids_.swap(next_opening_exempt_ids_)` 一样。报警门没过的目标不进下一帧集合。

### 4.2 横向贴近 `LateralProximity`

侧挤压达到 IMMINENT 且横向搜索无可行解时，先保留独立的前向制动需求。前向需求为零时，用候选 fallback 减速度和制动响应时延预测自车运动。检查未来 3 s（受障碍物预测时域上限约束）。若预测到动态目标与自车尾部接触，则取消该帧的 fallback 制动和制动释放保持，并在日志中记录目标和 TTC。

两档共用机制类和现有过滤 / 封顶函数，但**不共用一套间隙公式**。报警门各写一套。合成一个函数会堆满 `if (is_vru)`。

停留计时、已报告 ID 集合和 fit 确认都是这个类的成员，类型与现在 `SideSqueezeAlarmTask` 的成员相同；不新增跨机制状态结构。当前 cc 内已有的局部 Metrics / Pick / SideHit 可以随实现搬迁，不扩展成公共协议。

| 参数 | 挤压 `side_squeeze` | 侧 VRU `side_vru` |
|---|---|---|
| 区域 | 宽侧带并上 2 m 高危带 | 2 m 高危带 |
| 横向接近速度 | 当前 conf 用 Frenet `SL_l_dot`，静止目标置 0；fit 路用有效 `FRENET` 历史拟合 `l_dot` | `vel_y_rel` |
| 间隙 | `SideGapM` + body / corridor 两次轮廓净空，见下表 | `VruSideGapM`：`abs(SL_l) − ego_half_width − max(0, width/2)`；`ego_body_area` 内置 0 |
| 纵向远离 | **适用否决**，只关运动类报警门，门限 0.5 m/s | **降级**，门限 **2.0 m/s**（conf） |
| presence / intent | conf **true**；结构体默认 false | 不适用 |
| 升级开关 | 恒开 | `upgrade_enabled`（true） |

纵向远离一个是否决、一个是降级。本次保持，以后再考虑统一。侧 VRU 的 `VruSideGapM` 不投影目标朝向，也不调用 `CurrentOverlapGap`；这是保留现行为，不是待补的几何优化。

**挤压的三种 gap 与 cut-out**

| 局部量 | 定义 / 用途 |
|---|---|
| `metrics.gap_m` | `SideGapM`：横向中心距离减自车半宽和目标朝向投影半宽；用于 soft TTC 与 `GradeSideSqueeze` 的近侧碰 |
| `body_gap_m` | `CurrentOverlapGap(..., high_risk_front_extend_m=0)`：按自车系 x 切片比较目标与牵引车 / 挂车真轮廓，无纵向重叠时为 inf；用于紧占用升级和 cut-out 确认 |
| `corridor_gap_m` | 同函数另算一次，增加车头到 `front + high_risk_front_extend_m` 的同宽区域（当前 conf 8 m）；用于 WARNING 占用，不可代替 body-only 升级依据 |

`OccupancyGapEligible(gap, limit)` 要求 finite 且 **0 ≤ gap ≤ limit**；负净空不走占用支路。cut-out 的侧碰确认 `ActualContourCollisionRisk` 则只要求 finite 且 **body_gap ≤ 0.30**，**允许负值**。不要把两者合成同一个布尔条件。

`IsCutoutScenario` 同时要求：

1. 有目标纵向范围，且 `ego_front > obstacle_rear + 1e-3`、`obstacle_front > ego_front`（目标跨过自车前杠，不是泛指所有并排目标）。
2. `ego_speed − ObstacleAbsSpeedMps >= 2.0 m/s`。目标静止时速度取 0，否则优先有效 `history_speed_mps`，再用 `hypot(vx, vy)`；不是直接比较 `vel_x_rel`。
3. `ObstacleLatSpeedAbsMps <= 0.4 m/s`，优先有效的 `EffectiveVelYRel`，否则回退 `vy`。

cut-out 时，缓冲侧碰必须额外通过 `body_gap_m ≤ cutout_side_coll_confirm_gap_m`（当前 **0.30 m**）；紧占用升级也从 [0, 0.50] 收紧到 [0, 0.30]。只前伸区贴近、body 无重叠时，不能凭占用升级。**不改全局 collision buffer；不把这个确认加到 soft / fit / dwell / signal 全部入口上。**

**适用**

| 条件 | 谁 |
|---|---|
| 任一侧在宽侧带或高危带 | 挤压 |
| `allow_motion = ¬(横穿航向 (45°,135°) ∨ 纵向远离 > 0.5)`。不允许运动，且没有未消费的 dwell，且意图侧为空 → 跳过。这个提前过滤中的意图侧不看左右 | 挤压 |
| 任一侧在高危带 | 侧 VRU |

**报警门**（按侧，下表以左为例）

| gate | 条件 | 挤压 | 侧 VRU |
|---|---|---|---|
| `ttc_lat` | allow_motion ∧ 宽侧带 ∧ 高危带 ∧ soft_ttc（逼近 ≥ 0.35 且 ttc_lat ≤ 3.0）∧ 左向逼近 ≥ 0.35 ∧ `PassesSideInwardHeading` | ✓ | |
| `side_coll` | allow_motion ∧ 宽侧带 ∧ 过车尾 ∧ 已定级局部 `gap_m < 0.7` ∧ 左侧碰 ∧ 碰撞 TTC < 限值 ∧ cut-out 侧碰确认（非 cut-out 恒真） | ✓ | |
| `warning_gap` | allow_motion ∧ `GradeSideSqueeze` 不是 NONE ∧ **corridor_gap** 在 [0, 0.7] ∧ 高危带 ∧ on_left ∧ 左向远离 ≤ 1.0 | ✓ | |
| `fit_closing` | 已确认 ∧ 该侧 fit 原始命中：allow_motion、fit 开启、过车尾、局部 gap < 1.5、宽侧或高危带、同侧碰撞 TTC < 2.0、有效非静态 `FRENET` 拟合向内速度 ≥ 0.7，专用连续 3 帧。`confirm_bypass = true` | ✓ | |
| `hr_dwell` | 左高危 ∧ 纵向并排（后杠 < 前杠）∧ 走廊 ContourGap ∈ [0, **`presence_max_gap_m`=1.5**] ∧ 同 ID wall-time **> 10 s** ∧ 该 ID 尚未消费 dwell；仍须普通确认或 fit 旁路 | ✓ | |
| `signal_hr` | 左高危 ∧ 纵向并排 ∧ 走廊 ContourGap ∈ [0, **`presence_max_gap_m`=1.5**] ∧ `ResolveSignalOrLeadSide` 意图侧是左 | ✓ | |
| `high_risk` | 左高危带 | | ✓ |

`warning_gap` 对 `GradeSideSqueeze != NONE` 的依赖必须保留：Grade 的 WARNING 占用用 corridor 净空且要求活跃侧最大的 `v_depart ≤ 1.0`；soft TTC 或其他升级命中也可使 Grade 非 NONE。之后该侧仍独立检查远离速度，不能把两层合并成一次侧别判断。`GradeSideSqueeze` 留作内部函数。

`EvalSideHit` 的 coll / fit 输入 `gap_m` 是 **Grade 已写过的局部 gap**，未必一直等于 `metrics.gap_m`；不要在搬迁时一律替换成 SideGapM。`SideFired` 对 soft / coll 另要求宽侧带，fit 则允许高危带。

**内收航向与侧碰 TTC**

- `PassesSideInwardHeading`：corridor 净空落在 warning 占用带时直接通过；否则同向要求车身与速度方向都满足 `PassesInwardHeadingBoth`（当前 4°），对向改走 `PassesOncomingHeadingBoth`。当前左侧对向区间按 184°～225°、右侧按 45°～176°口径判断，不是统一的「内收 ≥ 4°」。
- 基础 TTC：目标前端未越过自车前杠时 `min(0.6, 0.8)`；已越过时通常 0.8。已越过且按**车身航向**计算的内收速度 `hypot(vx,vy) × sin(PathRelativeHeading)` 在碰撞侧 ≤ **0.15 m/s** 时，收紧为 `min(0.5, 0.8)`。这个弱内收判断不是历史拟合 `l_dot`。
- 已侵入 `front_driving_area` 且配置有效时，再 `max(基础限值, 2.0)`；放宽优先级保留。碰撞 TTC 都是严格 `<`，侧 VRU 的 `≤` 不跟着改。

**升级门**。条件保持当前 `GradeSideSqueeze` / `GradeSideVru` 原文。任一报警门通过后整组求值，不按同名报警门嵌套（§3.5）。挤压升级不看 `allow_motion`（§9 第 1 条）。

| upgrade_gate | 条件 | 挤压 | 侧 VRU |
|---|---|---|---|
| `imminent_coll` 或 `intruding_coll` | 宽侧带或高危带对应侧碰 ∧ 过车尾 ∧ **metrics SideGapM < 0.7** ∧ TTC < 本次限值 ∧ cut-out 真轮廓确认 | ✓ | |
| `imminent_gap` | **body_gap_m** 在 [0, 0.50]；cut-out 时改为 [0, 0.30] | ✓ | |
| `fit_closing` | fit 已确认，不附加 cut-out 确认 | ✓ | |
| `coll` | 侧碰接触区 L/R/FL/FR ∧ TTC ≤ 1.0（不含 RL/RR；不要求碰撞侧与高危带侧相同） | | ✓ |
| `imminent_gap` | **VruSideGapM ≤ 0.50**（不是投影 SideGapM；这里不加非负下界）且高危侧横向远离 ≤ 0.5 m/s | | ✓ |

**降级**

| downgrade_reason | 谁 |
|---|---|
| `upgrade_disabled` | 侧 VRU，`upgrade_enabled=false` |
| `lon_depart`：越过车头或落后车尾，且纵向间隙张开 > 2.0 m/s | 侧 VRU |
| `behind_imm_rear`：目标前端未过 IMM 后杠（默认牵引车后杠；路径横移时扩到含挂全长；与挤压同口径） | 侧 VRU（与挤压 D-IMM / Path E 同口径） |
| `lateral_cap` | **已删除**（原 `CapLateralObstacleEvidenceSeverity`）；侧碰接触仅 L/R/FL/FR；后碰/远后距改由 Observer 升急否决 |

**账本 gap 与代表目标**

挤压的局部 `gap_m` 顺序必须保持：先 `metrics.gap_m`；Grade 近侧碰返回 SideGapM，紧占用返回 body gap，WARNING 占用返回 corridor gap，只有 soft 时返回 SideGapM；随后若任一侧 `left.gap / right.gap` 命中，body gap 满足本次紧占用带则再改为 body gap，否则改为 corridor gap。最终写 `a.gap_m`，不能统一改成最小 gap。

挤压代表目标按 severity → 更小 `ttc_lat` → 更小最终 `gap_m`；侧 VRU 按 severity → 更小 `ttc_coll` → 更小 `ttc_lat` → 更小 gap。两档的方位灯与禁轴取全部已确认目标的侧别 OR，不只取代表目标侧。

现有挤压 `ResolveGate` 把升级与报警门串成一条诊断链，只打日志，不进账本。拆开之后 `gate` 只记报警门，优先级为 `side_coll` > `fit_closing` > `ttc_lat` > `warning_gap` > `hr_dwell` > `signal_hr`；升级门名进 `upgrade_gate`。保留账本 `reason="side_squeeze"` / `"side_vru"`，不要把新诊断串写入 reason。

**dwell 一次性状态与更新时机**

- `high_risk_dwell_first_sec_` 按 `(id << 1) | side` 计时，在横穿 / 纵向远离与区域提前过滤之前更新；帧末只清除本帧没看到的计时 key。
- `high_risk_dwell_reported_ids_` 按 **ID** 而非按侧记录已消费。普通确认通过或 fit 旁路接受该目标后，只要当帧 `left_dwell || right_dwell` 为真就插入，**在代表目标择优前**消费；不是只有最终 best 或只有纯 dwell 输出才消费。
- 消费后，同 ID 即使离开再回高危带，也不重新报 dwell；不影响 gap / soft / coll / fit / signal。单纯消失不清 reported IDs。`Reset`（含 disabled / 低速重置）或关闭 presence / intent 才同时清该集合和计时表。
- HMI 最小保持仍在外层；这里说的「一次脉冲」是分类任务原始报警，不保证最终发布灯只亮一帧。

**图 7：挤压**

```mermaid
flowchart TD
  S[vehicle target] --> DW[update high-risk dwell first]
  DW --> AR{any side area or high-risk}
  AR -->|no| SK[skip]
  AR -->|yes| AM[compute allow_motion]
  AM --> VE{allow_motion or dwell or intent}
  VE -->|no| SK
  VE -->|yes| MT[GradeSideSqueeze]
  MT --> FC[fit_closing Observe if raw hit]
  FC --> WG{per-side warning gates OR}
  WG -->|none| SK
  WG -->|yes| UG{upgrade gates no side split}
  UG -->|no| WR[WARNING]
  UG -->|yes| IM[IMMINENT]
  WR --> CF{confirm or fit bypass}
  IM --> CF
  CF -->|no| SK
  CF -->|yes| OUT[candidate]
```

图中的 Grade 保留三种 gap、cut-out 和弱内收逻辑；`confirm or fit bypass` 通过后先消费 dwell，再进入 candidate 择优。下面是求值与接受的逻辑拆分示意；落地时可在机制内部同一逐目标处理函数中完成两步（或用局部 lambda），保留 `left_dwell / right_dwell` 局部量，不能在确认之后重新计算 dwell 或靠新公共结果结构传递状态。

```cpp
TargetRiskAssessment LateralProximity::EvaluateSqueeze(const WorldModelObstacle& obstacle,
                                                      const Frame& frame) {
  TargetRiskAssessment a;
  // 当前 SideSqueezeAlarmTask::Execute 中：先 UpdateHighRiskDwell，再做适用过滤。
  // 计算 cutout_scenario、body_gap_m、corridor_gap_m，调用原 GradeSideSqueeze。
  // 原 EvalSideHit / SideFired 保持顺序；fit 原始命中才 Observe。
  if (!a.warning) return a;
  // 升级：grade 为 IMMINENT，或 fit_closing。不看 allow_motion，不分侧。
  // 降级：不再写 lateral_cap（Cap 已删）。
  // gap_m：保留 Grade 写出以及 left.gap / right.gap 命中后的覆盖。
  a.confirm_bypass = fit_closing;
  FinalizeSeverity(&a);
  return a;
}

// dwell_hit 是本目标求值时的 left_dwell || right_dwell 局部量，
// 在机制内部紧接 Evaluate 调用；不为它再新增公共状态 / 结果类型。
bool LateralProximity::AcceptSqueeze(uint32_t id, const TargetRiskAssessment& a,
                                     bool dwell_hit) {
  if (!a.warning) return false;
  const bool observed = squeeze_confirmation_.Observe(id, squeeze_frames_);
  if (!observed && !a.confirm_bypass) return false;
  if (dwell_hit) high_risk_dwell_reported_ids_.insert(id);
  return true;  // 之后才更新该档代表目标
}
```

侧 VRU：高危带即 `warning`，`gate = "high_risk"`。当前 `MeasureSideVru`、`VruSideGapM` 和 `GradeSideVru` 整段搬；两个 IMMINENT 条件写成 `imminent_coll`（接触仅 L/R/FL/FR）和 `imminent_gap`（间隙还要高危侧横向远离 ≤ 0.5 m/s，侧碰 TTC 不看），然后按 `upgrade_disabled`、`lon_depart`、`behind_imm_rear`（与挤压同 IMM 后杠）降级。

### 4.3 变道间隙 `LaneChangeGap`

| 层 | 条件 |
|---|---|
| 帧级 | `lane_intent::ResolveDeviationSide` 没有偏离侧 → 整档 `Reset`。mask=7：灯、领航、轨迹，不含压线 |
| 适用 | 车辆或骑行人（`IsVehicle` ∨ `IsCyclist`，行人不算）∧ `region.ego_rear_area` |
| 报警门 `gap_ttc` | `EvaluateRear` 原样：同向 ≤ 60°、`vel_x_rel ≥ 0.5`、gap > 0、gap TTC < 3.0，且目标 HMI 侧（\|l\| > 0.2 m）等于偏离侧 |
| 升级门 | 空。`imminent_ttc_coll_sec=2.0` 留着，以后要开就加在这里 |
| 降级 | `upgrade_disabled` / `lon_depart`（Cap / `lateral_cap` 已删） |
| 写出 | 目标侧灯。账本不禁刹，只禁偏离侧 |

车尾用现有 `collision_rear_filter::ActiveRearLongitudinalX`，在这个类里算，不和挤压的车尾口径合并。

### 4.4 视野存在 `BlindZonePresence`

不是逐目标运动学判断，不套 `TargetRiskConfirmation`。成员就是现在的 `prev_debug1_in_blind_ids_` 和全局 `consecutive_hit_frames_`（不按 ID）。

| 层 | 条件 |
|---|---|
| 帧级 | 自车车速在 [0, 15) km/h |
| 报警门 `stay` | `front_blind_area` 里有 debug1 或 debug2，全局连续 ≥ 2 帧 |
| 报警门 `vanish` | 上帧在盲区的 debug1，本帧没了。立即触发 |
| 升级门 | 无，恒 WARNING，不当 primary |
| 归属 | 同 ID 已有 `FRONT_VEHICLE` / `FRONT_VRU` / `PLATOON_LEAD_FCW` → 不写 HMI，也不写账本 |

stay 没被抑制就用 stay，否则用 vanish。和现 `front_blind_zone_alarm_task.cc` 223–224 行一样。`PLATOON_LEAD_FCW` 这一项现在碰不到，因为编队在本任务之后才写账本（§9 第 4 条）。保持这个时序。

---

## 5. 标签

| 机制 | 档位（现有配置） | `RiskType` | HMI 功能位 | 方位灯 |
|---|---|---|---|---|
| 纵向 | `front_vehicle_collision` | `FRONT_VEHICLE` | `front_veh_collision_warn` | `front_warn` |
| | `front_vru_collision` | `FRONT_VRU` | `front_vru_collision_warn` | `front_warn` |
| | `wrong_way_vehicle` | `WRONG_WAY` | `wrong_way_veh_warn` | `SetOneDirectionFromRegion` |
| | `platoon` | `PLATOON_LEAD_FCW` | OR 进 `front_veh_collision_warn` | `front_warn` |
| 横向 | `side_squeeze` | `SIDE_SQUEEZE` | `side_squeeze_warn` | 命中侧 |
| | `side_vru` | `SIDE_VRU` | `side_vru_warn` | 命中侧 |
| 变道间隙 | `rear_fast_approaching` | `REAR_FAST_APPROACH` | `rear_fast_approach_veh_warn` | 目标侧灯 |
| 视野存在 | `front_blind_zone` | `FRONT_BLIND_ZONE` | `front_blind_zone_warn` | `front_warn` |

禁轴、`allow_brake`、`target_deceleration_mps2`、`RiskDirection` 按现在各任务写账本的参数传给 `AppendClassifiedEvidenceWithSeverity`，不另做写出器。

---

## 6. 同一目标被多个机制命中

- **账本全写。** SearchSpace 用全账本合并禁轴：刹车取 AND，左右取 OR。同一目标的前车证据和挤压证据都要在。
- **灯的去重仍是** `SuppressSameIdClassifiedHmiAlarms`，在写出之后调用。不改这个函数的判断：

| 同一 ID 同时有 | 结果 |
|---|---|
| `REAR_FAST_APPROACH` + `SIDE_SQUEEZE` | 熄 `side_squeeze_warn` |
| `SIDE_SQUEEZE` + `FRONT_VEHICLE` | 熄 `front_veh_collision_warn` |
| `SIDE_SQUEEZE` + `FRONT_VRU` | 熄 `front_vru_collision_warn` |
| 上两条之一，且前车、前 VRU、盲区、逆行灯都灭 | 熄 `front_warn` |

- **盲区是例外。** 被前向证据抑制时账本也不写。函数仍是现在的 `HasFrontCollisionForTarget`，跟着盲区逻辑搬进 `BlindZonePresence`。

写出顺序：

```text
纵向（前车、前 VRU、逆行）→ 横向（挤压、侧 VRU）→ 变道间隙 → 盲区（读纵向账本）→ SuppressSameId
```

现在的顺序是前车、前 VRU、盲区、挤压、侧 VRU、后向、逆行。任务之间的依赖只有"盲区读前车和前 VRU"以及最后的去重。逆行不读盲区。上面的顺序满足这两处。账本里证据的排列会变。`HighestSeverityEvidence` 和 SearchSpace 都按 `BetterRiskEvidence` 排序，只有完全平手才看顺序。回放 diff 先把证据排序再比；如果发现有人依赖顺序，就改回旧顺序。

---

## 7. 编队 lead

`PlatoonSafetyTask` 的位置不变，仍在 `TargetRiskTask` 之后。选 lead、同向门、间隙、`BuildLeadObstacle`、enrich、碰撞查询、把代理插回 `processed_prediction_obstacles`、自己的 `TargetRiskConfirmation`、写 `PLATOON_LEAD_FCW` 并 OR 前车灯，都留在这个任务里。

只换判断那一次调用。`IsVehicle` 原来写在 `AssessFrontVehicleRisk` 入口，移走之后由这里补上：

```cpp
TargetRiskAssessment assessment;
if (classified_alarm::IsVehicle(proxy)) {
  assessment = lon_.EvaluateForward(proxy, *frame, ego_path, LeadRiskConfig(config), grade_params);
}
const bool raw_hit = assessment.warning;
const RiskSeverity severity = assessment.severity;
```

后面读 `assessment.gate` 拼 `reason` 的代码不动。确认不用纵向类里的前车确认器，继续用编队任务自己的。

---

## 8. 目录与配置

`CMakeLists.txt` 用 `GLOB_RECURSE`，新目录不用改构建。

```text
tasks/risk/target/
├── target_risk_task.{h,cc}                 取代 classified_risk_task
├── target_risk_assessment.h                由 front_vehicle_risk.h 改名并加字段
├── longitudinal_collision.{h,cc}
├── lateral_proximity.{h,cc}                GradeSideSqueeze 留在这个 cc 里当内部函数
├── lane_change_gap.{h,cc}
└── blind_zone_presence.{h,cc}
```

不新增这些文件：`frame_risk_context`、`target_metrics`、`lon_profile`、`mechanism_state`、`ownership`、`evidence_writer`。

`classified_alarm_utils.h` 继续放度量、过滤、封顶、写账本、去重。迁移期如果只是把函数搬到别的头文件，可以；不要为此新造类型。外部引用在 P3 再切，在此之前旧头可以变成转发头。

配置 key、`safety_guardian.conf`、`SafetyGuardianConfig` 在**后续 TargetRisk 结构迁移中**都不改。这不否认当前分支已经新增通道级 `past_lead_decel_mps2`、cut-out 参数并修改部分 conf；迁移必须从本文新基线出发，不回退到 11 月 5 日配置。

7 份 `*_代码走查.md` 在 P3 按机制归到 `tasks/risk/target/` 旁。

---

## 9. 代码与文档不一致（以代码和 conf 为准）

合入时同步改测试文档和风险设计文档。重构本身不改这些行为。

1. **挤压的 dwell / signal 单独命中，只在 Grade 为 NONE 时强制 WARNING。** 定级已经是 IMMINENT 时不会被压回；升级门不看 allow_motion。A/B（dwell/signal）常开，须 **区域∧纵向∧横向**（高危带 + 后杠<前杠 + 走廊 ContourGap≤`presence_max_gap_m`），迁移必须保留。
2. **挤压升级不分侧。** Grade 对目标整体求值，任一侧报警后不会只保留同侧升级依据；左侧报警、右侧占用 ≤ 0.50 m 也会升级。
3. **前向 `inside_ds` 不保证 IMMINENT。** 条件见 §4.1。
4. **盲区抑制不到编队。** 编队证据在盲区判断之后才写入。
5. **逆行升级在 conf 里是开的。** `upgrade_enabled=true`；已去掉 `upgrade_max_speed_mps`。IMM 另须 `front_driving_area` 与当前碰撞覆盖度（自车预测轨迹@ttc × 目标当前框）≥20%。代码默认 `enabled=false`，conf 为 true。
6. **侧向 VRU 纵向远离门限是 2.0 m/s。** 旧文档写 0.5；侧 VRU gap 还是原始 width/2，不是挤压的投影半宽或轮廓 gap。
7. **挤压默认值与 conf 不同。** 代码默认 `warning_gap_m=0.90`（兼 Path D ContourGap 与 Path E SideGapM）、`fit_closing_min_lat_mps=0.35`、`fit_closing_consecutive_frames=2`。conf 是 0.7、0.7、3。`side_coll_max_gap_m` 已删除，旧键解析后忽略。线上以实际加载 conf 为准。
8. **领航截断不是当前必过门。** `front_driving_clamp_to_lead` 结构体默认 true，当前 conf 为 false；三处前向门一起旁路，`inside_ds` 本来就不受这些门限制。past-lead req 只调升级门，不取消报警确认。
9. **挤压占用升级不看前伸区。** 当前 WARNING 用 body + 前向延伸 corridor，IMMINENT 用 body-only；cut-out 的侧碰 / 占用升级共用 0.30 m 确认，但两者对负 gap 的处理不同。
10. **dwell 是任务内同 ID 一次性脉冲。** reported ID 不随离开 / 重新进入高危带清除；原始脉冲与外层 HMI hold 分开验收。

本节用于标记旧文档描述和容易误读的现行为，不是本次允许顺手修复的缺陷清单。部分走查文档已经更新，仍需在 P3 与机制门目录逐项统一。

---

## 10. 不变量

1. `upgrade == true` 时 `warning == true`。由 `FinalizeSeverity` 保证。反过来，现有升级门为真时报警门必须已经为真（§3.5），不能靠收紧报警门去滤升级。
2. HMI 与账本逐帧一致：`type / severity / evidence_key / suggested_action / target_deceleration_mps2 / details / reason`。证据顺序见 §6，比较时排序。
3. 相对本文事实基线，配置 key 不改，conf 不动；入口 `grade` 与局部 `severity_grade` 不混用。
4. `PlatoonSafetyTask` 仍在本任务之后，代理插回时机不变。
5. `tracking_times`、观察员升级、`alarm_hold_` 仍在 `RiskAssessmentTask`。
6. 挤压的 body / corridor gap、cut-out 确认、dwell reported ID 生命周期，以及侧 VRU 专用 gap 口径不变。

---

## 11. 验证

| 手段 | 做法 | 通过标准 |
|---|---|---|
| 现有单测 | 7 路 + `platoon_safety_task_unit_test.cc` + `rear_collision_gate_unit_test.cc` | 全绿，不改断言 |
| 机制单测 | 门目录每一行一个正例一个反例。另加 §3.5 的跨门组合：升级门为真、同名报警门为假、另一条报警门为真，结果仍是 IMMINENT | 全绿 |
| 回放 diff | 同一批输入、同一风险识别配置和车型参数，比 debug JSONL 的分类报警、发布报警和目标风险账本（§14.5） | 逐帧一致 |
| 覆盖 | 近距切入、前 VRU 横穿、慢速对向、挤压并线、侧向 VRU、后方来车加打灯、低速盲区、编队跟车；增加 lead clamp 开关、past-lead 3/4 双门槛、body / corridor、cut-out、dwell 一次性用例 | 各档都有触发帧及边界反例 |

当前分支已有、重构时必须原样保留的回归锚点：

| 文件 | 用例 / 覆盖 |
|---|---|
| `front_vehicle_collision_alarm_task_unit_test.cc` | `TestLeadBoundSwitchControlsAllForwardEntries`、`TestPastLeadDecelThresholdSelection`、`TestPastLeadDecelUpgradePreservesOtherBranches`：车辆 / 行人 / 两轮，clamp 开关、有无有效 lead、路径 s、req 边界、独立 TTC / 安全距离升级 |
| `side_squeeze_alarm_task_unit_test.cc` | `TestHighRiskForwardBandOccupancy`、两个 `TestCutoutBufferedColl*`、`TestFrame563WeakHeadingStaysWarning`：前伸 WARNING 与 body-only IMMINENT、0.30 m 真轮廓确认、弱内收侧碰 |
| `side_squeeze_alarm_task_unit_test.cc` | `TestHighRiskDwellLatchesAfterFiveSeconds`、`TestHighRiskDwellResetsWhenLeavingHighRisk`、`TestHighRiskDwellPulseDoesNotBlockWarningGap`、`TestHighRiskDwellDoesNotInheritAcrossIds`：确认后消费、同 ID 重入不复报、其他路径不受影响 |
| `side_squeeze_alarm_task_unit_test.cc` | `TestOncomingTtc*`、`TestOncomingOccupancyIgnoresHeading`、`TestOccupancyIgnoresShallowHeading`、`TestStaticNegativeGapDoesNotOccupancy`：同向 / 对向双航向、近占用豁免、静态与负净空 |

以上是源码中已有用例清单，不代表本次文档更新已经执行了编译、单测或回放。

---

## 12. 分阶段

| 阶段 | 内容 | 验证 |
|---|---|---|
| P0 | `TargetRiskAssessment`；`TargetRiskTask` 先按原顺序调用 7 个旧任务。判断还不动 | 编译、单测、回放 diff 为零 |
| P1 | 纵向机制替换前车、前 VRU、逆行。编队改为调用它。删掉前 VRU 的内联拷贝；保留 lead clamp 与仅定级时的 past-lead req 调整 | 单测 + 回放 |
| P2 | 横向：先侧 VRU，再挤压；保留 VRU 专用 gap、挤压双轮廓净空、cut-out、双航向与一次性 dwell | 单测 + 回放 |
| P3 | 变道间隙、盲区；删 7 个旧任务和 `front_vehicle_risk.h`；走查文档按机制归组 | 全量单测 + 回放 |
| P4（可选，改行为） | 把 `inside_ds` 等从报警门移出去并补父门、统一纵向远离、修 §9 第 1 和第 2 条 | 每条单独 MR |

P1 到 P3 每个阶段一个 MR，可以单独回滚。

---

## 13. 风险

| 风险 | 对策 |
|---|---|
| 搬迁时漏掉入口 / 升级 req 分离、cut-out body-only 确认、dwell reported ID、gap 多次赋值或意图侧不看左右的提前过滤 | 以 §4 门目录为合同；保留 §11 当前回归锚点，回放 diff 兜底 |
| 前 VRU 并进前车函数时口径有漏 | 合并前用同一批输入跑旧内联和新函数，逐字段相同再删旧代码 |
| 为了统一，把逆行的走廊口径或后向的车尾口径并进前车 | 这两处保持各自的现有函数 |
| 证据顺序变化 | §6：先排序比较；确有依赖就改回旧顺序 |
| 又新造一套和 `Frame` 并列的公共结构 | §3.1、§14.1。评审时对着禁止清单看新增的 `struct` |

---

## 14. 实施手册

与前文冲突时，以代码现行为准，其次是本节。

### 14.1 硬约束

必须：

1. 每个阶段结束，回放 diff 为零，现有单测全过，不改已有断言。
2. 判断从旧代码搬，不重写。公式、比较符（`<` / `≤`）、短路顺序保持。升级门整段搬 `GradeTtcAndDecelProximity`、`GradeSideSqueeze`、`GradeSideVru`，不加报警门里才有的限制。必须重写时，MR 里列出旧行号到新行号。
3. 报警门比升级门松（§3.5）。任一报警门通过后计算全部升级门。禁止按同名门嵌套，禁止把 `side_ttc_ok`、`allow_motion`、opening exempt、`lead_ok` 补进报警门来「对齐」升级门。
4. 公共数据只用 §3.1 那一列。唯一允许的结构改动是 §3.2。
5. 跨帧状态的更新时机不变：报警门命中才 `Observe`；fit 只在原始命中时 `Observe`；停留计时在区域过滤前，dwell 在接受目标后、代表择优前消费，reported IDs 不随离开区域清空；opening exempt 只对报警门命中的目标求值。
6. 仓库风格：Google C++ Style、`deepway::safety_guardian`、文件头版权、`#ifndef` guard、成员后缀 `_`。
7. 新的判断函数要有单测，放 `tools/tests/*_unit_test.cc`。

禁止：

1. 相对本文新基线改配置 key、改 conf、改 `SafetyGuardianConfig`，或回退当前分支已有的风险识别参数。
2. 顺手修 §9，或任何看起来像 bug 的行为。新发现的不一致记进 §9 和 MR，不改代码。
3. 在账本上去重或删证据。
4. 新增与 `Frame`、`WorldModelObstacle`、现有 Config、`TargetRiskConfirmation`、`TargetRiskAssessment` 并列的上下文、度量、档位、状态、写出器、归属类型。
5. 把 7 个子任务留成最终结构。P0 暂时调用旧任务只是迁移步骤，P3 必须删除。
6. 改 `RiskAssessmentTask` 里 `tracking_times`、观察员升级、`alarm_hold_`，或改 `PlatoonSafetyTask` 在流水线中的位置。
7. 改 `RiskType`、HMI 位名、`reason` 里的 gate 字符串。
8. 用 `./build.sh -qm <模块>` 编译。那条路径会清掉 `output/`。

拿不准时停下来，写清旧行为是什么、两种理解差在哪，交给人决定。

### 14.2 旧代码搬到哪

| 旧位置 | 新位置 | 阶段 |
|---|---|---|
| `classified_risk_task.{h,cc}` | `target/target_risk_task.{h,cc}` | P0 壳，P3 删旧文件 |
| `front_vehicle_risk.h` 的结构体 | `target/target_risk_assessment.h` | P1 |
| `AssessFrontVehicleRisk` 中适用、五个报警门与 gate 优先级 | `LongitudinalCollision` 的报警门；含 clamp 开关，仍用原始 grade | P1 |
| `AssessFrontVehicleRisk` 命中后的定级块 | `EvaluateForward` 中 `WithPastLeadDecelThreshold` + `GradeForward`；给 `GradeTtcAndDecelProximity` 加出参重载 | P1 |
| `front_vehicle_collision_alarm_task.cc` | 前车档 + 全部已确认目标入账 + 升级确认成员 | P1 |
| `front_vru_collision_alarm_task.cc` 内联判断和 opening exempt | `EvaluateVru` + 类成员里的两个 id 集合 | P1 |
| `wrong_way_vehicle_alarm_task.cc` | `EvaluateOncoming` + `SetOneDirectionFromRegion` | P1 |
| `platoon_safety_task.cc` 的 `AssessFrontVehicleRisk` 调用 | `EvaluateForward(LeadRiskConfig)`，并补 `IsVehicle`；领航自身不调高 req | P1 |
| `side_vru_alarm_task.cc` 的 `VruSideGapM` / `MeasureSideVru` / `GradeSideVru` 与执行流程 | `EvaluateVru`，保留 width/2 和原择优规则 | P2 |
| `side_squeeze_alarm_task.cc` 的度量、`GradeSideSqueeze` / `EvalSideHit` / `SideFired` 和执行流程 | `EvaluateSqueeze` + 类上的确认、计时和 `high_risk_dwell_reported_ids_`；双 gap / cut-out / 弱内收均随原函数搬 | P2 |
| `rear_fast_approaching_alarm_task.cc` | `LaneChangeGap::Evaluate` | P3 |
| `front_blind_zone_alarm_task.cc` | `BlindZonePresence`，含 `HasFrontCollisionForTarget` | P3 |

### 14.3 阶段清单

每个 MR 写上：文件列表、diff 结果、单测结果、新发现的不一致。

**P0**

- [ ] 增加 `TargetRiskTask`，内部仍按现顺序调用 7 个旧任务和 `SuppressSameIdClassifiedHmiAlarms`。
- [ ] `CollisionRiskTask` 改为持有它。
- [ ] 加上 §14.5 的比较脚本。
- [ ] 编译、单测、回放 diff 为零。

**P1**

- [ ] 结果单改名并加字段。`GradeTtcAndDecelProximity` 加出参重载，原签名转调。
- [ ] `EvaluateForward` / `EvaluateVru` / `EvaluateOncoming`；前两者原始 grade 过报警门后才派生 `severity_grade`，逆行不新增 past-lead 调整。
- [ ] 领航门控三处一起验证：clamp=false 旁路，true 保持既有边界，领航代理不遮挡自身；`inside_ds` 不新增边界门。
- [ ] req 测试：3.0 ≤ req < 4.0 仍累计报警确认，4.0 等值可走减速度升级；TTC / 安全距离仍独立升级；无有效 lead / 边界内 / 领航自身门槛不变；弯路用 path-s。保留 §11 三个现有前向回归用例。
- [ ] 前 VRU 先做对比单测（旧内联对新函数，逐字段相同），再删内联。
- [ ] 编队改调用，并补 `IsVehicle`。
- [ ] 单测：§4.1 每个门一对正反例；`upgrade` 推出 `warning`；§3.5 的跨门组合（`inside_ds` 报警且 `required_decel` 为假时 `decel_hit` 仍升级；opening exempt 只挡 `gap_hit` / `decel_hit`，`ttc_hit` 仍升级）；前车升级确认不足时压回 WARNING。
- [ ] 旧的前车、前 VRU、编队、逆行单测原样通过。回放 diff 为零。

**P2**

- [ ] 先 `EvaluateVru`，再 `EvaluateSqueeze`。
- [ ] 挤压核对：`warning_gap` 依赖 `GradeSideSqueeze`、局部 `gap_m` 多次赋值、body / corridor 区分、cut-out 侧碰与紧占用确认、弱内收 TTC、同向 / 对向双航向与占用豁免、意图侧提前过滤不看左右、升级不看 allow_motion、`confirm_bypass`。
- [ ] dwell 状态核对：按侧计时、按 ID 消费；接受后且择优前标记；未确认不消费；离开 / 重入不清 reported ID；Reset / 关闭 presence 清空；不影响其他报警支路与外层 hold。
- [ ] 侧 VRU 核对：`VruSideGapM` 不换成挤压几何，`ttc_coll` 优先于 `ttc_lat` 择优，命中侧 OR 与代表目标分开。
- [ ] 单测：挤压 6 个报警门、3 个升级门各一对正反例。跨门组合：`ttc_lat` 报警且 `warning_gap` 为假时 `imminent_gap` 仍升级；`side_coll` 为假、dwell 为真时侧碰升级仍成立。补 body-only / forward-only、cut-out 0.30 等值 / 上下界 / 负净空、dwell 消费与同 ID 重入；保留 §11 已有回归。§9 第 1、2 条各锁一条现行为，注释写 `// locks current behavior, see design doc §9`。
- [ ] 旧挤压和侧 VRU 单测原样通过。回放 diff 为零。

**P3**

- [ ] 变道间隙、盲区搬进机制类。
- [ ] 按 §6 写顺序。排序后的 diff 若不为零，改回旧顺序并记下原因。
- [ ] 删除 7 个旧任务和 `front_vehicle_risk.h`。`rg 'tasks/risk/collision/(front|side|rear|wrong|classified)'` 为空。
- [ ] 迁走查文档。更新风险设计文档的代码索引。按 §9 改测试文档。
- [ ] 全部单测，回放 diff 为零。

### 14.4 编译与单测

在容器 `x86_dev_pnc_container` 里做，工程根是 `/workspace`。

```bash
docker exec -u developer x86_dev_pnc_container bash -lc '<cmd>'

cd /workspace && ./build.sh -q -a -t Debug

cd /workspace/build/pavaro_alog/build
cmake --build . --target help | grep -i safety_guardian
cmake --build . --target safety_guardian_tests -- -j5
ctest -R '_unit_test' --output-on-failure
cmake --build . --target safety_guardian_offline_replay -- -j5
```

### 14.5 回放 diff

```bash
# 在容器 /workspace 内执行；先按 §14.4 构建 CMake replay 目标
replay_bin=/workspace/build/pavaro_alog/build/modules/safety_guardian/safety_guardian_offline_replay
mkdir -p /tmp/before /tmp/after
"$replay_bin" \
  --input <case.csv> \
  --config /workspace/modules/configs/safety_guardian/safety_guardian.conf \
  --debug_jsonl /tmp/before/<case>.jsonl
# after 用同一命令，把 debug_jsonl 改到 /tmp/after/<case>.jsonl
# 二进制参数是 --debug_jsonl；脚本包装参数才是 --debug-jsonl
# ebag：./logsim.sh -b <ebag> -guardian
# -safe 是 safety / safety_monitor，不是本模块
# logsim 启动会清空 log 目录，结束后把 jsonl 拷走
```

重构前、重构后各跑一遍，输出放 `/tmp/before/` 和 `/tmp/after/`。优先使用 CMake 构建的 replay 目标；仓库旧 `safety_guardian_replay.sh` 的手工 g++ 源文件 / 依赖列表不能作为当前构建合同，不在本次文档同步中修改该脚本。

**固定基线再比**：保存同一份 `safety_guardian.conf`、车型参数和输入；before / after 仅替换目标风险识别的结构实现，不混用旧 output 配置或旧 .so。比较对象是分类报警、发布报警和目标风险账本，按下文规则归一化证据顺序。

JSONL 仅用于 x86 诊断 / 离线验证，遵守 `modules/safety_guardian/PRINCIPLES.md` 的 `SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL` 编译保护；不为本次 diff 增加 ARM / J6M 文件写盘。

比较脚本放 `modules/safety_guardian/tools/tests/compare_target_risk_jsonl.py`：

```python
#!/usr/bin/env python3
"""Compare classified alarms and risk evidences between two debug JSONL files."""
import json
import sys

ALARM_KEYS = [
    "front_veh_collision_warn", "front_vru_collision_warn", "front_blind_zone_warn",
    "side_squeeze_warn", "side_vru_warn", "rear_fast_approach_veh_warn",
    "wrong_way_veh_warn", "front_warn", "left_warn", "right_warn", "rear_warn",
]
TARGET_TYPES = {
    "FRONT_VEHICLE", "FRONT_VRU", "FRONT_BLIND_ZONE", "SIDE_SQUEEZE", "SIDE_VRU",
    "REAR_FAST_APPROACH", "WRONG_WAY", "PLATOON_LEAD_FCW",
}


def frame_key(frame):
    return (frame.get("frame_index"), frame.get("timestamp_sec"))


def project(frame):
    codriver = frame.get("safety_codriver", {})
    alarms = {k: codriver.get("alarms", {}).get(k) for k in ALARM_KEYS}
    published = {k: codriver.get("published_alarms", {}).get(k) for k in ALARM_KEYS}
    evidences = []
    for e in frame.get("risk_evidences", []):
        if e.get("type") not in TARGET_TYPES:
            continue
        e = dict(e)
        e.pop("evidence_id", None)  # 含帧内序号，写出顺序变化时会变
        evidences.append(json.dumps(e, sort_keys=True))
    return {"alarms": alarms, "published": published, "evidences": sorted(evidences)}


def load(path):
    frames = {}
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                frame = json.loads(line)
                frames[frame_key(frame)] = project(frame)
    return frames


def main(before_path, after_path):
    before, after = load(before_path), load(after_path)
    diffs = 0
    for key in sorted(set(before) | set(after), key=str):
        if before.get(key) != after.get(key):
            diffs += 1
            if diffs <= 20:
                print("DIFF frame", key)
                print("  before:", before.get(key))
                print("  after: ", after.get(key))
    print(f"frames={len(before)}/{len(after)} diffs={diffs}")
    return 1 if diffs else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
```

通过标准是所有用例 `diffs=0`。只允许日志文本不同。

用例至少覆盖：近距切入（`inside_ds`）、前车走廊 TTC、前 VRU 横穿、前 VRU 被超越（opening exempt）、慢速对向（可升级）、快速对向（压回）、挤压并线（软 TTC / 占用 / 侧碰 / fit_closing）、侧向 VRU、后方来车加打灯、低速盲区（stay / vanish）、编队跟车。现有 CSV 和 ebag 盖不到的，用单测补，并在 MR 里说明。

### 14.6 单测示例

直接构造 `WorldModelObstacle` 和 `EgoState`。参数从 conf 加载，不用结构体默认值（§9 第 7 条）。

```cpp
TEST(LongitudinalCollisionTest, InsideDsWarnsWithoutUpgradeWhenSideTtcTooLarge) {
  const SafetyGuardianConfig root = LoadConfFromFile();
  WorldModelObstacle obs = MakeVehicle(/*x=*/8.0, /*y=*/2.2);   // 车头碰，无当前横向重叠
  obs.collision_info = FrontLeftCollision(/*ttc=*/2.8);
  Frame frame = MakeFrame(/*ego_speed_mps=*/8.0);
  auto grade = MakeForwardGradeParams(root, root.classified_risk.front_vehicle_collision);
  LongitudinalCollision lon;

  const TargetRiskAssessment a = lon.EvaluateForward(
      obs, frame, /*ego_path=*/{}, root.classified_risk.front_vehicle_collision, grade);

  EXPECT_TRUE(a.warning);
  EXPECT_STREQ(a.gate, "inside_ds");
  EXPECT_FALSE(a.upgrade);                       // 2.8 > side_upgrade_max_ttc 2.5
  EXPECT_EQ(a.severity, RiskSeverity::WARNING);
}
```

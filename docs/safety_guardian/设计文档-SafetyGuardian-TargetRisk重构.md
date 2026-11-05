# 设计文档 · SafetyGuardian 目标类风险识别重构（按判断机制）

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 范围 | `ClassifiedRiskTask` 下 7 路分类预警 + `PlatoonSafetyTask` 的编队 lead FCW |
| 代码 | `modules/safety_guardian/tasks/risk/collision/`、`tasks/risk/platoon/` |
| 上游文档 | [设计文档-SafetyGuardian-Risk.md](./设计文档-SafetyGuardian-Risk.md)、[分类预警_测试文档.md](./分类预警_测试文档.md) |
| 状态 | 评审稿，尚未改代码 |
| 事实基线 | 2026-11-05，`develop_pavaro` @ `7bdb8ea7`；conf 取 `modules/configs/safety_guardian/safety_guardian.conf` |

---

## 0. 阅读指引

| 读者 | 先读 | 再读 |
|---|---|---|
| 评审人 | §1 结论、§3.0 结构图、§4 门目录、§9 不一致清单 | §6 归属、§12 分阶段 |
| 执行重构的模型 / 工程师 | **§14 实施手册** | §3 伪代码、§4 门目录（逐条对照实现） |

文中"现在 / 现行为"一律指事实基线提交上的代码行为。门目录表格是实现合同，代码必须与表格逐行一致。

两件事不要混：

- **组织要改。** 7 个子任务收成一个 `TargetRiskTask` 加 4 个机制类。报警类型不再各写一套判断。
- **公共数据不新造。** 帧用 `Frame`，目标用 `WorldModelObstacle`，参数用现有 AlarmConfig 和 `TtcAndDecelProximityParams`，确认用 `TargetRiskConfirmation`，结果用改造后的 `FrontVehicleRiskAssessment`。不建与它们并列的上下文、度量、档位、状态结构。

---

## 1. 结论先行

- **内部按判断机制组织，对外接口不变。** 8 路报警（7 路分类 + 编队 lead）背后只有 4 种判断机制：纵向碰撞、横向贴近、变道间隙、视野存在。HMI 位、`RiskType`、配置 key、测试文档章节都不变。
- **7 个子任务不再保留。** `ClassifiedRiskTask` 换成 `TargetRiskTask`。前车、前 VRU、逆行、挤压、侧 VRU、后向、盲区的判断分别收进 4 个机制类。`PlatoonSafetyTask` 仍留在流水线原位，只负责选 lead、建代理，判断改调纵向机制。
- **报警类型从分岔点变成标签。** 每个目标按"它是谁"路由到某机制下的一个档位，判断完再贴上 `RiskType`。档位不是新结构，就是现有的那份 AlarmConfig。
- **每个档位统一四层**：适用 → 报警门 → 升级门（只在报警门通过后求值）→ 降级，之后再做连续帧确认。升级门沿用已经验证过的 `GradeTtcAndDecelProximity`、`GradeSideSqueeze`、`GradeSideVru`，条件一句不改。报警门必须比升级门松：升级门为真时，至少有一个报警门为真。任一报警门通过后，整组升级门都要算，不能按同名门嵌套。详见 §3.5。
- **只改结构，不改行为。** 现在只为制动存在的入口（前向 `inside_ds` / `required_decel`、挤压的侧碰 / `fit_closing`）登记为报警门。HMI 与账本逐帧不变，以回放 diff 验收。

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
| 侧向 VRU 越过车头、往外走时压回 WARNING | `SideVruAlarmTask` 340–349 行 | 留在横向机制的降级层 |
| 盲区遇同 ID 前碰证据则不出 | `HasFrontCollisionForTarget` | 归属，写出前查账本 |
| 同 ID 报警灯：后向 > 挤压 > 前车 / 前 VRU | `SuppressSameIdClassifiedHmiAlarms` | 账本写完后调这同一个函数 |

### 2.3 前 VRU 现在就是一份拷贝

前车、前 VRU、逆行、编队 lead 的判断结构一致，差别是门限和开关（§4.1）。前 VRU 把 `AssessFrontVehicleRisk` 内联抄在 `front_vru_collision_alarm_task.cc` 约 63–128、302–380 行。按子任务各写一份，这份拷贝还会再出现。

---

## 3. 整体架构

### 3.1 公共数据：用现成的，只改结果单

| 需要的东西 | 用现有的 | 不新造 |
|---|---|---|
| 一帧的自车、障碍物、区域图、规划、领航、时间戳、报警、账本 | `Frame` | 不包一层上下文。车头车尾、偏离侧、意图侧各机制用现有函数自己算，口径本来就不同，不算进 `Frame` |
| 一个目标 | `WorldModelObstacle`（已有 `region`、`collision_info`、`sl_coordinate`、`front_gap`、`frenet_fit`、`is_platoon_lead`） | 不做度量缓存。gap、`d_s`、req、SideGap、横向 TTC 继续调 `classified_alarm_utils.h` 里的函数，在 `Evaluate` 里现算 |
| 目标是车还是 VRU、是不是对向 | `IsVehicle` / `IsVru` / `IsOncomingVehicle` | 不定义类别枚举 |
| 档位参数 | 现有 AlarmConfig + `TtcAndDecelProximityParams`。编队沿用 `LeadRiskConfig`，前 VRU 同样拷进一份 `FrontVehicleCollisionAlarmConfig` 局部变量 | 不定义 Profile 结构体 |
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
  const char* downgrade_reason = "-";       // fusion_cap / upgrade_disabled / imminent_pending / ...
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

  // 帧级开关不过：该档 Reset，本帧不 BeginFrame。局部布尔，不定义 ActiveProfiles
  const bool vehicle_on = Enabled(root.classified_risk.front_vehicle_collision, speed);
  const bool vru_on = Enabled(root.classified_risk.front_vru_collision, speed);
  const bool oncoming_on = Enabled(root.classified_risk.wrong_way_vehicle, speed);
  const bool squeeze_on = Enabled(root.classified_risk.side_squeeze, speed);
  const bool side_vru_on = Enabled(root.classified_risk.side_vru, speed);
  const bool rear_on = RearEnabled(root, *frame);          // 无偏离侧则 Reset，现后向任务同款
  const bool blind_on = BlindSpeedOk(speed);               // [0, 15) km/h

  lon_.BeginFrame(now, root.risk.confirmation_max_gap_sec, vehicle_on, vru_on, oncoming_on);
  lat_.BeginFrame(now, root.risk.confirmation_max_gap_sec, squeeze_on, side_vru_on);
  rear_.BeginFrame(now, root.risk.confirmation_max_gap_sec, rear_on);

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
| 纵向 `gap_hit` | 与 `inside_ds` 用同一次 `BumperGapInsideSafetyDist`、同一个 `imminent_safety_distance_ratio`。`gap_hit` 另外要求 `side_ttc_ok`，且不是 opening exempt | 不要把 `side_ttc_ok` 写进 `inside_ds`。现在「车头碰、无横向重叠、升级 TTC > 2.5 s」只报警、不升级 |
| 纵向 `decel_hit` | 不要求走廊，也不要求当前近端面 `lead_ok`。`required_decel` 报警门这两条都要，比它严 | 升级门在任一报警门通过后求值。`inside_ds` 或碰撞 TTC 报警时，`decel_hit` 仍要算 |
| 纵向 `ttc_hit` | 报警碰撞门用报警 TTC（3.5 / 3.0），升级用更短的升级 TTC。`soft_near` 不要求 `lead_ok` | opening exempt 只去掉 `gap_hit` 和 `decel_hit`，不能放到报警门上，否则 `ttc_hit` 一起被挡 |
| 挤压 `imminent_coll` / `intruding_coll` | 不看 `allow_motion`，侧别是宽侧带或高危带。`side_coll` 报警门要求 `allow_motion` 且在宽侧带 | `allow_motion` 只留在运动类报警门。dwell / signal 报警时，升级门照算（§9 第 1 条） |
| 挤压 `imminent_gap` | 只看 overlap ≤ 0.50。`warning_gap` 还要 `allow_motion`、远离速度、`on_side` | 不要挂在 `warning_gap` 下面。`ttc_lat` 报警、远离速度 > 1.0 时，占用仍可升级 |
| 挤压 `fit_closing` | 与 `fit_closing` 报警门同条件。这是边界，报警门不能再加条件 | 漏掉这个报警门，这条升级就没有入口 |
| 侧 VRU `coll` / `imminent_gap` | 报警门是高危带。没进高危带现在就 `continue`，升级不会单独输出 | 不要把报警门收成「侧碰或 gap ≤ 0.50」，否则高危带里只该 WARNING 的目标会被漏掉 |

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
| `hard_brake_decel` | 3.0 | 3.0 | 3.0 | 3.0 |
| 软近窗 | 60 | 25 | 40 | 40 |
| `side_upgrade_max_ttc` | 2.5 | 2.5 | 关 | 关 |
| 横穿航向门 | (15°, 165°) | 无 | — | 继承前车，产品不测 |
| `required_decel` 横向重叠 | conf，当前姿态 | conf，当前姿态 | 默认 | 固定当前姿态 |
| `lead_ok` 恒真 | 否 | 否 | — | 是，看 `obstacle.is_platoon_lead` |
| opening exempt | 否 | 进 4.0 / 出 3.0 m/s | 否 | 否 |
| `d_s` | 表 | 表 | 表 | 表 − 0.5 m，`LonBrakeSafetyDistM` 现有逻辑 |
| 升级开关 | 恒开 | 恒开 | `upgrade_enabled` 且目标速度 < 2.0 | 恒开 |
| 融合帽 | 是 | 是 | 是 | 豁免，`AllowsImminentObstacleEvidence` 现有逻辑 |
| 升级独立确认 | 是 | 否 | 否 | 否 |
| 入账 | 全部已确认 | 代表 | 代表 | proxy |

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
| `inside_ds` | 与 `gap_hit` 同一次 `BumperGapInsideSafetyDist`、同一个 `imminent_safety_distance_ratio`。不要求 `side_ttc_ok` | ✓ | ✓ | | ✓ |
| `required_decel` | （走廊，或横穿且 TTC 达标）∧ req 横向重叠 ∧ req ≥ `hard_brake` ∧ 当前近端面 `lead_ok` | ✓ | ✓ | | ✓ |
| `wrong_way_coll` | 目标速度 ≥ 1.0 ∧ 对向 ∧ 碰撞 TTC < 3.0 | | | ✓ | |

`inside_ds` 和 `required_decel` 原来是制动入口。登记成报警门后，亮灯行为不变。`required_decel` 比 `decel_hit` 严，不能当成 `decel_hit` 的外壳，见 §3.5。

**升级门**（四档都走 `GradeTtcAndDecelProximity`）

先过资格，不过就停在 WARNING：`inside_ds`，或车头碰且 TTC < 报警 TTC，或 `soft_near`，或 `independent_decel`。

| upgrade_gate | 条件 |
|---|---|
| `ttc_hit` | （车头碰或 `soft_near`）∧ 升级 TTC ≤ 升级门限。对向用 `oncoming_imminent_ttc` |
| `gap_hit` | 非 opening exempt ∧ `side_ttc_ok` ∧ gap < `d_s × imminent_safety_distance_ratio` |
| `decel_hit` | 非 opening exempt ∧（`side_ttc_ok` 或 req 横向重叠）∧ req ≥ `hard_brake` |

`side_ttc_ok` = 当前横向重叠，或 `side_upgrade_max_ttc < 0`，或升级 TTC 落在 `[0, side_upgrade_max_ttc]`。升级 TTC 用 `CollisionUpgradeTtcSec`，yaw-rate 命中只在 `yaw_rate_upgrade_horizon_sec` 内可信。

只有车头碰、没有当前横向重叠、且升级 TTC > 2.5 s 时，`inside_ds` 亮灯但不升级。

**降级**

| downgrade_reason | 条件 | 谁 |
|---|---|---|
| `upgrade_disabled` | `AllowsWrongWayUpgrade` 为假 | 逆行 |
| `fusion_cap` | `CapObstacleEvidenceSeverity` 把 IMMINENT 压回 | 前车、前 VRU、逆行 |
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

**伪代码**。函数体是现在 `AssessFrontVehicleRisk` 的 52–139 行，去掉入口的 `IsVehicle`，去掉末尾 140–145 行的定级。定级单独一步，因为前 VRU 要在两步之间求 opening exempt。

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
  // front_vehicle_risk.h 52–139 行原样：适用、五个报警门，结果写入 warning、gate
  if (!a.warning) return a;
  GradeForward(obstacle, ego, frame, grade, /*opening_exempt=*/false, &a);
  return a;
}

TargetRiskAssessment LongitudinalCollision::EvaluateVru(...) {
  // 任务里把 FrontVruCollisionAlarmConfig 同名字段拷进 FrontVehicleCollisionAlarmConfig
  // 航向门设成无效区间。与 LeadRiskConfig 同一做法
  TargetRiskAssessment a = WarningGates(...);            // 与 EvaluateForward 同一段，不含定级
  if (!a.warning) return a;
  const bool exempt = EvaluateOpeningExempt(obstacle);   // 现 FrontVru 148–201 行，写 next 集合
  GradeForward(obstacle, ego, frame, grade, exempt, &a);
  return a;
}

void LongitudinalCollision::GradeForward(..., bool opening_exempt, TargetRiskAssessment* a) {
  classified_alarm::GradeTtcAndDecelProximity(..., opening_exempt, a);  // 填 upgrade / upgrade_gate
  if (a->upgrade &&
      classified_alarm::CapObstacleEvidenceSeverity(RiskSeverity::IMMINENT, &obstacle) !=
          RiskSeverity::IMMINENT) {
    a->downgrade_reason = "fusion_cap";
  }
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

两档共用 `SideGapM`、`CurrentOverlapGap`、横向 TTC、`IsLongitudinallyDeparting`。报警门各写一套。合成一个函数会堆满 `if (is_vru)`。

停留计时和 fit 确认是这个类的成员，类型与现在 `SideSqueezeAlarmTask` 的成员相同。

| 参数 | 挤压 `side_squeeze` | 侧 VRU `side_vru` |
|---|---|---|
| 区域 | 宽侧带并上 2 m 高危带 | 2 m 高危带 |
| 横向接近速度 | Frenet `SL_l_dot`，静止目标置 0 | `vel_y_rel` |
| 纵向远离 | **适用否决**，只关运动类报警门，门限 0.5 m/s | **降级**，门限 **2.0 m/s**（conf） |
| 升级开关 | 恒开 | `upgrade_enabled`（true） |

纵向远离一个是否决、一个是降级。本次保持，以后再考虑统一。

**适用**

| 条件 | 谁 |
|---|---|
| 任一侧在宽侧带或高危带 | 挤压 |
| `allow_motion = ¬(横穿航向 (45°,135°) ∨ 纵向远离 > 0.5)`。不允许运动，且没有 dwell，且意图侧为空 → 跳过。意图侧不看左右 | 挤压 |
| 任一侧在高危带 | 侧 VRU |

**报警门**（按侧，下表以左为例）

| gate | 条件 | 挤压 | 侧 VRU |
|---|---|---|---|
| `ttc_lat` | allow_motion ∧ 宽侧带 ∧ soft_ttc ≤ 3.0 ∧ 内收 ≥ 4° ∧ 左向逼近 ≥ 0.35 | ✓ | |
| `side_coll` | allow_motion ∧ 宽侧带 ∧ 过车尾 ∧ SideGapM < 0.7 ∧ 左侧碰 ∧ 碰撞 TTC < 限值 | ✓ | |
| `warning_gap` | allow_motion ∧ `GradeSideSqueeze` 不是 NONE ∧ overlap 在 [0, 0.7] ∧ 高危带 ∧ on_left ∧ 左向远离 ≤ 1.0 | ✓ | |
| `fit_closing` | 已确认 ∧ 该侧 fit 原始命中。`confirm_bypass = true` | ✓ | |
| `hr_dwell` | `presence_intent_or` ∧ 同 ID 左高危超过 5 s | ✓ | |
| `signal_hr` | `presence_intent_or` ∧ 左高危 ∧ 意图侧是左 | ✓ | |
| `high_risk` | 左高危带 | | ✓ |

`warning_gap` 依赖 `GradeSideSqueeze != NONE`，必须保留。overlap 在 (0.50, 0.70] 时，还要求所有命中侧里最大的远离速度 ≤ 1.0，soft_ttc 成立时这条豁免。只有目标同时在左右带时才看得出差别。`GradeSideSqueeze` 留作内部函数。

侧碰 TTC 限值：默认 0.8；没过车头则 min(0.6, 0.8)；已经在前方行驶走廊则 max(限值, 2.0)。

**升级门**。条件保持 `GradeSideSqueeze` / `GradeSideVru` 原文。任一报警门通过后整组求值，不按同名报警门嵌套（§3.5）。挤压升级不看 `allow_motion`（§9 第 1 条）。

| upgrade_gate | 条件 | 挤压 | 侧 VRU |
|---|---|---|---|
| `imminent_coll` 或 `intruding_coll` | 取宽侧带或高危带那一侧，过车尾 ∧ SideGapM < 0.7 ∧ TTC < 限值 | ✓ | |
| `imminent_gap` | overlap 在 [0, 0.50] | ✓ | |
| `fit_closing` | fit 已确认 | ✓ | |
| `coll` | 侧碰 ∧ TTC ≤ 2.0 | | ✓ |
| `imminent_gap` | SideGapM ≤ 0.50 | | ✓ |

**降级**

| downgrade_reason | 谁 |
|---|---|
| `upgrade_disabled` | 侧 VRU，`upgrade_enabled=false` |
| `lon_depart`：越过车头或落后车尾，且纵向间隙张开 > 2.0 m/s | 侧 VRU |
| `lateral_cap`：`CapLateralObstacleEvidenceSeverity` | 两档 |

挤压的 `gap_m` 现在赋三次：先 SideGapM，升级占用时改成 overlap，`warning_gap` 命中再改成 overlap。写到 `a.gap_m` 时保持这个顺序，账本 `ObstacleNearDetails` 才不变。

现在 703–722 行的 `gate` 把升级门和报警门串在一条链上，而且只打日志（801 行），不进账本。拆开之后 `gate` 只记报警门，优先级为 `side_coll` > `fit_closing` > `ttc_lat` > `warning_gap` > `hr_dwell` > `signal_hr`；升级门名进 `upgrade_gate`。日志多两个字段，账本字段不因此改变。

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
  WR --> CP[lateral_cap]
  IM --> CP
  CP --> CF{confirm or fit bypass}
  CF -->|no| SK
  CF -->|yes| OUT[candidate]
```

```cpp
TargetRiskAssessment LateralProximity::EvaluateSqueeze(const WorldModelObstacle& obstacle,
                                                      const Frame& frame) {
  TargetRiskAssessment a;
  // 停留计时在区域过滤之前更新：现 side_squeeze_alarm_task.cc 521–531 行
  // 适用：532–562 行。度量与 GradeSideSqueeze：564–599 行
  // fit 原始命中才 Observe：659–677 行。报警门：600–690 行
  if (!a.warning) return a;
  // 升级：grade 为 IMMINENT，或 fit_closing。不看 allow_motion，不分侧
  // 降级：CapLateralObstacleEvidenceSeverity 会压回时写 lateral_cap
  // gap_m：GradeSideSqueeze 内部一次，692–694 行再覆盖
  a.confirm_bypass = fit_closing;
  FinalizeSeverity(&a);
  return a;
}

// 调用方：先 Observe 普通确认，再看旁路。旁路成立时普通计数已经加上
bool LateralProximity::AcceptSqueeze(uint32_t id, const TargetRiskAssessment& a) {
  if (!a.warning) return false;
  const bool observed = squeeze_confirmation_.Observe(id, squeeze_frames_);
  return observed || a.confirm_bypass;
}
```

侧 VRU：高危带即 `warning`，`gate = "high_risk"`。`GradeSideVru` 的两个 IMMINENT 条件写成 `coll` 和 `imminent_gap`。然后按 `upgrade_disabled`、`lon_depart`、`lateral_cap` 的现有顺序降级（`side_vru_alarm_task.cc` 332–394 行）。

### 4.3 变道间隙 `LaneChangeGap`

| 层 | 条件 |
|---|---|
| 帧级 | `lane_intent::ResolveDeviationSide` 没有偏离侧 → 整档 `Reset`。mask=7：灯、领航、轨迹，不含压线 |
| 适用 | `IsVehicle` ∧ `region.ego_rear_area` |
| 报警门 `gap_ttc` | `EvaluateRear` 原样：同向 ≤ 60°、`vel_x_rel ≥ 0.5`、gap > 0、gap TTC < 3.0，且目标 HMI 侧（\|l\| > 0.2 m）等于偏离侧 |
| 升级门 | 空。`imminent_ttc_coll_sec=2.0` 留着，以后要开就加在这里 |
| 降级 | `lateral_cap`。现在没有升级，实际不会发生 |
| 写出 | `rear_warn` 加目标侧灯。账本不禁刹，只禁偏离侧 |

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
| 变道间隙 | `rear_fast_approaching` | `REAR_FAST_APPROACH` | `rear_fast_approach_veh_warn` | `rear_warn` 加目标侧 |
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

配置 key、`safety_guardian.conf`、`SafetyGuardianConfig` 本次都不改。

7 份 `*_代码走查.md` 在 P3 按机制归到 `tasks/risk/target/` 旁。

---

## 9. 代码与文档不一致（以代码和 conf 为准）

合入时同步改测试文档和风险设计文档。重构本身不改这些行为。

1. **挤压的 dwell / signal 单独命中可以是 IMMINENT。** 文档写单独命中强制 WARNING，代码只在 severity 为 NONE 时置 WARNING。升级门不看 allow_motion。`presence_intent_or_enabled=false`，当前不会走到。
2. **挤压升级不分侧。** 左侧报警、右侧占用 ≤ 0.50 m 也会升级。
3. **前向 `inside_ds` 不保证 IMMINENT。** 条件见 §4.1。
4. **盲区抑制不到编队。** 编队证据在盲区判断之后才写入。
5. **逆行升级在 conf 里是开的。** `upgrade_enabled=true`，`upgrade_max_speed_mps=2.0`。两份文档写的是关闭。代码默认 `enabled=false`，conf 为 true。
6. **侧向 VRU 纵向远离门限是 2.0 m/s。** 文档写 0.5。
7. **挤压默认值与 conf 不同。** 代码默认 `side_coll_max_gap_m=1.0`、`warning_gap_m=0.90`、`fit_closing_min_lat_mps=0.35`、`fit_closing_consecutive_frames=2`。conf 是 0.7、0.7、0.7、3。线上以 conf 为准。

---

## 10. 不变量

1. `upgrade == true` 时 `warning == true`。由 `FinalizeSeverity` 保证。反过来，现有升级门为真时报警门必须已经为真（§3.5），不能靠收紧报警门去滤升级。
2. HMI 与账本逐帧一致：`type / severity / evidence_key / suggested_action / target_deceleration_mps2 / details / reason`。证据顺序见 §6，比较时排序。
3. 配置 key 不改，conf 不动。
4. `PlatoonSafetyTask` 仍在本任务之后，代理插回时机不变。
5. `tracking_times`、观察员升级、`alarm_hold_` 仍在 `RiskAssessmentTask`。

---

## 11. 验证

| 手段 | 做法 | 通过标准 |
|---|---|---|
| 现有单测 | 7 路 + `platoon_safety_task_unit_test.cc` + `rear_collision_gate_unit_test.cc` | 全绿，不改断言 |
| 机制单测 | 门目录每一行一个正例一个反例。另加 §3.5 的跨门组合：升级门为真、同名报警门为假、另一条报警门为真，结果仍是 IMMINENT | 全绿 |
| 回放 diff | 同一批用例，比 debug JSONL 的分类报警和账本（§14.5） | 逐帧一致 |
| 覆盖 | 近距切入、前 VRU 横穿、慢速对向、挤压并线、侧向 VRU、后方来车加打灯、低速盲区、编队跟车 | 各档都有触发帧 |

---

## 12. 分阶段

| 阶段 | 内容 | 验证 |
|---|---|---|
| P0 | `TargetRiskAssessment`；`TargetRiskTask` 先按原顺序调用 7 个旧任务。判断还不动 | 编译、单测、回放 diff 为零 |
| P1 | 纵向机制替换前车、前 VRU、逆行。编队改为调用它。删掉前 VRU 的内联拷贝 | 单测 + 回放 |
| P2 | 横向：先侧 VRU，再挤压 | 单测 + 回放 |
| P3 | 变道间隙、盲区；删 7 个旧任务和 `front_vehicle_risk.h`；走查文档按机制归组 | 全量单测 + 回放 |
| P4（可选，改行为） | 把 `inside_ds` 等从报警门移出去并补父门、统一纵向远离、修 §9 第 1 和第 2 条 | 每条单独 MR |

P1 到 P3 每个阶段一个 MR，可以单独回滚。

---

## 13. 风险

| 风险 | 对策 |
|---|---|
| 搬迁时漏掉 `warning_gap` 对 `GradeSideSqueeze` 的依赖、`gap_m` 三次赋值、意图侧不看左右 | 以 §4 门目录为合同；回放 diff 兜底 |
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
5. 跨帧状态的更新时机不变：报警门命中才 `Observe`；fit 只在原始命中时 `Observe`；停留计时在区域过滤前；opening exempt 只对报警门命中的目标求值。
6. 仓库风格：Google C++ Style、`deepway::safety_guardian`、文件头版权、`#ifndef` guard、成员后缀 `_`。
7. 新的判断函数要有单测，放 `tools/tests/*_unit_test.cc`。

禁止：

1. 改配置 key、改 conf、改 `SafetyGuardianConfig`。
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
| `AssessFrontVehicleRisk` 52–139 行 | `LongitudinalCollision` 的报警门 | P1 |
| `AssessFrontVehicleRisk` 140–145 行 | `GradeForward`，给 `GradeTtcAndDecelProximity` 加出参重载 | P1 |
| `front_vehicle_collision_alarm_task.cc` | 前车档 + 全部已确认目标入账 + 升级确认成员 | P1 |
| `front_vru_collision_alarm_task.cc` 内联判断和 opening exempt | `EvaluateVru` + 类成员里的两个 id 集合 | P1 |
| `wrong_way_vehicle_alarm_task.cc` | `EvaluateOncoming` + `SetOneDirectionFromRegion` | P1 |
| `platoon_safety_task.cc` 376–379 行 | `EvaluateForward(LeadRiskConfig)`，并补 `IsVehicle` | P1 |
| `side_vru_alarm_task.cc` | `EvaluateVru` | P2 |
| `side_squeeze_alarm_task.cc` 的 `GradeSideSqueeze` 和 521–754 行 | `EvaluateSqueeze` + 类上的确认和停留成员 | P2 |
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
- [ ] `EvaluateForward` / `EvaluateVru` / `EvaluateOncoming`。
- [ ] 前 VRU 先做对比单测（旧内联对新函数，逐字段相同），再删内联。
- [ ] 编队改调用，并补 `IsVehicle`。
- [ ] 单测：§4.1 每个门一对正反例；`upgrade` 推出 `warning`；§3.5 的跨门组合（`inside_ds` 报警且 `required_decel` 为假时 `decel_hit` 仍升级；opening exempt 只挡 `gap_hit` / `decel_hit`，`ttc_hit` 仍升级）；前车升级确认不足时压回 WARNING。
- [ ] 旧的前车、前 VRU、编队、逆行单测原样通过。回放 diff 为零。

**P2**

- [ ] 先 `EvaluateVru`，再 `EvaluateSqueeze`。
- [ ] 挤压核对：`warning_gap` 依赖 `GradeSideSqueeze`、`gap_m` 三次赋值、意图侧不看左右、升级门不看 allow_motion、停留计时的更新和帧末清理、`confirm_bypass`。
- [ ] 单测：挤压 6 个报警门、3 个升级门各一对正反例。跨门组合：`ttc_lat` 报警且 `warning_gap` 为假时 `imminent_gap` 仍升级；`side_coll` 为假、dwell 为真时侧碰升级仍成立。§9 第 1、2 条各锁一条现行为，注释写 `// locks current behavior, see design doc §9`。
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
bash modules/safety_guardian/tools/tests/safety_guardian_replay.sh \
  --input <case.csv> --debug-jsonl /tmp/before/<case>.jsonl
# ebag：./logsim.sh -b <ebag> -guardian
# -safe 是 safety / safety_monitor，不是本模块
# logsim 启动会清空 log 目录，结束后把 jsonl 拷走
```

重构前、重构后各跑一遍，输出放 `/tmp/before/` 和 `/tmp/after/`。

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

# 设计文档-platooning-编队后车鸣笛控制

|  项目名称  |  L4-Planning  |  项目编号  |   |  |  |
| --- | --- | --- | --- | --- | --- |
|  文件名称  |  设计文档-platooning-编队后车鸣笛控制  |  文件编号  |   |  版本  |  v1.0.0  |
|  发布日期  |  2026-05-12  |  文件类型  |  软件设计文档  |  页数  |   |

**决策规划模块-编队后车鸣笛控制设计文档**

|  编制：  |  魏守洋  |  日期：  |  2026-05-12  |
| --- | --- | --- | --- |
|  审核：  |   |  日期：  |   |
|  批准：  |   |  日期：  |   |

**修订记录**

|  撰写人  |  时间  |  版本  |  修改内容  |
| --- | --- | --- | --- |
|  魏守洋  |  2026-05-12  |  v1.0.0  |  初版设计文档  |
|   |   |   |   |

**目录**

1 功能描述

2 接口说明

2.1 调用位置

2.2 数据输入接口

2.3 数据输出接口

2.4 参数配置

3 具体实现方案

3.1 前置守卫条件

3.2 自车SL区间获取

3.3 领航车SL区间获取

3.4 切入/并行几何判定

3.4.1 纵向判定（s轴）

3.4.2 横向距离判定（l轴）

3.5 per-ID状态机

3.5.1 状态结构

3.5.2 状态转移逻辑（切入）

3.5.3 状态转移逻辑（并行）

3.6 active_horns队列与horn合并

3.6.1 活跃队列维护

3.6.2 与领航车透传horn合并

3.7 状态过期清理（CleanupExpired）

4 时序示意

5 调试日志

6 验证方法

6.1 单元验证场景

6.2 端到端验证

7 修改文件汇总

## 1 功能描述

编队跟随场景下，现有实现通过 `PlatoonInstruction::Update` 把领航车的 `vehicle_body_info.horn` 字段透传到后车 `command_.horn`，实现"领航车主动鸣笛时编队同步鸣笛"的功能。该机制缺少**后车自主检测并鸣笛**的能力：当社会车辆/行人/两轮车切入到后车与领航车之间的间隙，或长时间并行行驶时，后车应主动发出提示鸣笛。

本文档描述在 `PlatoonInstruction` 中新增 `UpdateHornRequest(Frame*)` 函数的设计，该函数实现以下功能：

1. **切入检测**：检测在后车与领航车之间间隙内有目标切入时，按目标类型与车速发出电喇叭或气喇叭；
2. **并行检测**：检测社会车辆长时间与后车并行行驶时（高速段），发出气喇叭；
3. **持续输出**：每次鸣笛持续 3s；
4. **领航车合并**：与领航车透传 horn 取并集，两者同时激活时输出 HORN_BOTH。

## 2 接口说明

### 2.1 调用位置

`UpdateHornRequest` 须在 `frame_->Init()` 之后调用，因为 `Init()` 之后 `ReferenceLineInfo` 与 `Obstacle::sl_boundary()` 才完整可用。在 `planning.cc` 中，调用顺序如下：

```
1. PlatoonInstruction::Instance()->Update(platoon_state, ...)   // 现有：透传领航车 horn
2. frame_->Init(...)                                            // 现有：构建 RLI + Obstacles
3. PlatoonInstruction::Instance()->UpdateHornRequest(frame)     // 新增
4. Plan(start_timestamp, ...)                                   // 现有
```

### 2.2 数据输入接口

| 数据 | 来源接口 |
| --- | --- |
| 领航车参考线 | `frame->GetPlatoonLeaderReferenceLineInfo()` |
| 自车牵引车 SL | `reference_line_info->tractor_sl_boundary()` |
| 自车挂车 SL | `reference_line_info->trailer_sl_boundary()`（有效性由 `trailer_sl_boundary_vailed()` 判断） |
| 领航车有效性 | `LeadVehicle::Instance()->is_valided()` |
| 领航车位置 | `LeadVehicle::Instance()->current_path_point()`（x, y） |
| 领航车包围盒 | `LeadVehicle::Instance()->obstacle_ptr()->bounding_box()` |
| 领航车车长 | `LeadVehicle::Instance()->length()` |
| 社会目标列表 | `reference_line_info->path_decision()->obstacles().Items()` |
| 目标 SL 边界 | `obstacle->sl_boundary()` |
| 目标感知类型 | `obstacle->perception_obstacle().type()` |
| 自车车速 | `pnc::TruckStateProvider::speed()`（单位 m/s） |
| 自车半宽 | `pnc::TruckConfigProvider::GetConfig().tractor_config().width() / 2.0` |
| 当前时刻 | `pnc::Time::NowInSeconds()` |

### 2.3 数据输出接口

`UpdateHornRequest` 最终通过 `command_.set_horn(merged)` 将合并后的鸣笛类型写入 `PlatoonCommand`，供 planning 下游模块读取并下发到车辆底盘。`pnc::HornType` 枚举值如下：

| 枚举值 | 含义 |
| --- | --- |
| `HORN_OFF` (0) | 不鸣笛 |
| `HORN_ELECTRIC` (1) | 电喇叭 |
| `HORN_AIR` (2) | 气喇叭 |
| `HORN_BOTH` (3) | 电喇叭和气喇叭同时鸣响 |

### 2.4 参数配置

所有标定参数以 `constexpr double` 定义于 `platoon_instruction.cc` 文件顶部匿名命名空间，调整参数无需修改其他模块。

| 参数名 | 默认值 | 单位 | 说明 |
| --- | --- | --- | --- |
| `kHornBufferVehicle` | 0.3 | m | 车辆目标横向判定 buffer |
| `kHornBufferPedestrian` | 1.0 | m | 行人目标横向判定 buffer |
| `kHornBufferBicycle` | 1.0 | m | 非机动车目标横向判定 buffer |
| `kHornCutinFirstSec` | 1.0 | s | 切入第一次鸣笛触发持续时间阈值 |
| `kHornCutinSecondSec` | 6.0 | s | 切入第二次鸣笛触发持续时间阈值 |
| `kHornParallelSec` | 10.0 | s | 并行鸣笛触发持续时间阈值 |
| `kHornParallelSpeed` | 60.0/3.6 | m/s | 并行鸣笛触发最低车速（60 km/h） |
| `kHornElecAirSpeed` | 30.0/3.6 | m/s | 电/气喇叭切换车速阈值（30 km/h） |
| `kHornDurationSec` | 3.0 | s | 单次鸣笛持续时长 |
| `kHornTrackExpireSec` | 10.0 | s | per-ID 状态过期/解锁时间 |

## 3 具体实现方案

### 3.1 前置守卫条件

`UpdateHornRequest` 在执行主体逻辑前依次检查以下条件，任一不满足则提前退出：

```cpp
// 1. 编队失效：清空状态后退出，避免恢复编队时残留旧状态
if (!is_valid_) {
  active_horns_.clear();
  track_states_.clear();
  return;
}
// 2. frame 无效
if (!frame) return;

// 3. 领航车参考线不可用
auto reference_line_info = frame->GetPlatoonLeaderReferenceLineInfo();
if (!reference_line_info) return;

// 4. 领航车单例数据无效：清空状态后退出
if (!LeadVehicle::Instance()->is_valided()) {
  active_horns_.clear();
  track_states_.clear();
  return;
}
```

### 3.2 自车SL区间获取

自车 SL 区间直接从领航车参考线 `ReferenceLineInfo` 读取已投影好的牵引车/挂车边界：

```cpp
const auto& tractor_sl = reference_line_info->tractor_sl_boundary();
const double ego_front_s = tractor_sl.end_s();   // 牵引车车头，s值较大
const double ego_rear_s = reference_line_info->trailer_sl_boundary_vailed()
    ? reference_line_info->trailer_sl_boundary().start_s()  // 有挂车，取挂车尾
    : tractor_sl.start_s();                                  // 无挂车，取牵引车尾
```

### 3.3 领航车SL区间获取

领航车 SL 区间通过 `LeadVehicle` 单例获取，优先使用包围盒投影，退化时用中心点加半车长估算：

```cpp
pnc::Vec2d leader_xy{LeadVehicle::Instance()->current_path_point().x(),
                     LeadVehicle::Instance()->current_path_point().y()};
pnc::SLPoint leader_sl;
reference_line_info->reference_line().XYToSL(leader_xy, &leader_sl);

double leader_start_s, leader_end_s;
SLBoundary leader_sl_boundary;
if (reference_line_info->reference_line().GetSLBoundary(
        LeadVehicle::Instance()->obstacle_ptr()->bounding_box(),
        &leader_sl_boundary)) {
  // 优先：包围盒投影
  leader_start_s = leader_sl_boundary.start_s();
  leader_end_s   = leader_sl_boundary.end_s();
} else {
  // 退化：中心点 ± 半车长估算
  leader_start_s = leader_sl.s() + LeadVehicle::Instance()->length() / 2;
  leader_end_s   = leader_sl.s() - LeadVehicle::Instance()->length() / 2;
}
```

### 3.4 切入/并行几何判定

#### 3.4.1 纵向判定（s轴）

对 `path_decision` 中每一个非虚拟障碍物，依据其 SL 边界与自车/领航车的位置关系进行纵向判定：

**切入判定**——目标 SL 与间隙区间 `[ego_front_s, leader_start_s]` 有纵向交集：

```cpp
const bool s_in_gap =
    tgt_sl.start_s() < leader_start_s && tgt_sl.end_s() > ego_front_s;
```

**并行判定**——目标 SL 与后车自身区间 `[ego_rear_s, ego_front_s]` 有纵向交集：

```cpp
const bool s_in_parallel =
    tgt_sl.start_s() < ego_front_s && tgt_sl.end_s() > ego_rear_s;
```

纵向示意（s 轴正方向向前）：

```
[ego_rear_s ··· ego_front_s] [── 间隙区间 ──] [leader_start_s ··· leader_end_s]
 ↑     并行判定区间     ↑      ↑ 切入判定区间 ↑
```

#### 3.4.2 横向距离判定（l轴）

取目标 SLBoundary 最靠近参考线的边沿作为横向距离：

```cpp
double lateral_dist;
if (tgt_sl.start_l() >= 0.0) {
  lateral_dist = tgt_sl.start_l();   // 目标整体在左侧，取左边沿
} else if (tgt_sl.end_l() <= 0.0) {
  lateral_dist = -tgt_sl.end_l();   // 目标整体在右侧，取右边沿（取正）
} else {
  lateral_dist = 0.0;               // 跨参考线压线，距离为 0
}
const double threshold = ego_half_width + GetBufferByType(tgt_type);
const bool lateral_in = lateral_dist < threshold;
```

横向阈值 buffer 按目标类型取值（`GetBufferByType`，类静态成员函数）：

| 目标类型（proto 枚举值） | buffer | 说明 |
| --- | --- | --- |
| `PEDESTRIAN` (3) | 1.0 m | 行人 |
| `BICYCLE` (4) | 1.0 m | 非机动车 |
| 其他（含 `VEHICLE` (5)） | 0.3 m | 车辆及默认 |

最终判定结果：

```cpp
const bool is_cutin    = s_in_gap      && lateral_in;
const bool is_parallel = s_in_parallel && lateral_in;
```

注意：`is_cutin` 与 `is_parallel` 的判定相互独立，但在后续状态转移中通过 `if (is_cutin) {...} else if (is_parallel) {...}` 保证切入优先于并行处理。

### 3.5 per-ID状态机

#### 3.5.1 状态结构

对每个感知目标（key = `perception_id`，`int32_t`）维护独立状态，跨周期保存在单例成员 `track_states_` 中：

```cpp
struct HornTrackState {
  double first_cutin_ts    = -1.0;  // 首次满足切入条件的时间戳，-1 表示未开始
  double first_parallel_ts = -1.0;  // 首次满足并行条件的时间戳
  bool   honked_1s         = false; // 1s 阈值鸣笛已触发
  bool   honked_6s         = false; // 6s 二次鸣笛已触发
  bool   honked_parallel   = false; // 并行 10s 鸣笛已触发
  double last_seen_ts      = -1.0;  // 最近一次命中条件的时间戳，用于过期清理
};
std::unordered_map<int32_t, HornTrackState> track_states_;
```

#### 3.5.2 状态转移逻辑（切入）

当 `is_cutin == true` 时，更新切入状态并按阈值触发鸣笛：

```cpp
if (is_cutin) {
  if (state.first_cutin_ts < 0.0) state.first_cutin_ts = now;  // 记录首次切入时刻
  state.last_seen_ts = now;
  const double dur = now - state.first_cutin_ts;

  // 第一次鸣笛（切入超过 1s）
  if (dur > kHornCutinFirstSec && !state.honked_1s) {
    state.honked_1s = true;
    pnc::HornType ht;
    if (tgt_type == pnc::PerceptionObstacle::VEHICLE) {
      ht = (v_ego < kHornElecAirSpeed) ? pnc::HORN_ELECTRIC : pnc::HORN_AIR;
    } else {
      ht = pnc::HORN_ELECTRIC;  // 行人/非机动车固定电喇叭
    }
    active_horns_.push_back({ht, now + kHornDurationSec});
  }

  // 第二次鸣笛（切入超过 6s）
  if (dur > kHornCutinSecondSec && !state.honked_6s) {
    state.honked_6s = true;
    const pnc::HornType ht = (tgt_type == pnc::PerceptionObstacle::VEHICLE)
                                 ? pnc::HORN_AIR
                                 : pnc::HORN_ELECTRIC;
    active_horns_.push_back({ht, now + kHornDurationSec});
  }
}
```

#### 3.5.3 状态转移逻辑（并行）

当 `is_cutin == false` 且 `is_parallel == true` 时，更新并行状态并在满足条件时触发鸣笛：

```cpp
} else if (is_parallel) {
  if (state.first_parallel_ts < 0.0) state.first_parallel_ts = now;  // 记录首次并行时刻（不受车速限制）
  state.last_seen_ts = now;
  if (now - state.first_parallel_ts > kHornParallelSec
      && !state.honked_parallel
      && v_ego > kHornParallelSpeed) {        // 触发时才检查车速
    state.honked_parallel = true;
    active_horns_.push_back({pnc::HORN_AIR, now + kHornDurationSec});
  }
}
```

并行计时（`first_parallel_ts`）从首次满足几何条件时即开始，不受车速限制；车速 `v_ego > 60 km/h` 的检查仅在实际触发鸣笛时进行。

### 3.6 active_horns队列与horn合并

#### 3.6.1 活跃队列维护

遍历所有障碍物完成状态更新（并在过程中 `push_back` 新触发的 horn）之后，统一清理过期记录并取最强类型：

```cpp
// 移除已到期项（先遍历 obstacle push，再统一清理）
active_horns_.erase(
    std::remove_if(active_horns_.begin(), active_horns_.end(),
                   [now](const ActiveHorn& h) { return h.expire_ts <= now; }),
    active_horns_.end());

// 取最强类型（依赖枚举值顺序：OFF=0 < ELECTRIC=1 < AIR=2 < BOTH=3）
pnc::HornType cutin_horn = pnc::HORN_OFF;
for (const auto& h : active_horns_) {
  if (h.type > cutin_horn) cutin_horn = h.type;
}
```

#### 3.6.2 与领航车透传horn合并

`Update()` 已将领航车 horn 写入 `command_.horn`，`UpdateHornRequest()` 在其基础上与切入检测结果取并集（`MergeHorn`，类静态成员函数）：

```
MergeHorn(leader_horn, cutin_horn) 规则：
  两者均为 OFF               → OFF
  任一为 BOTH                → BOTH
  AIR 与 ELECTRIC 同时存在   → BOTH
  仅有 AIR                   → AIR
  仅有 ELECTRIC              → ELECTRIC
```

```cpp
command_.set_horn(MergeHorn(command_.horn(), cutin_horn));
```

### 3.7 状态过期清理（CleanupExpired）

`UpdateHornRequest` 末尾调用 `CleanupExpired(now)`，清理在 `kHornTrackExpireSec`（10s）内未再次命中条件的目标状态记录：

```cpp
void PlatoonInstruction::CleanupExpired(double now) {
  for (auto it = track_states_.begin(); it != track_states_.end(); ) {
    if (it->second.last_seen_ts >= 0.0
        && now - it->second.last_seen_ts > kHornTrackExpireSec) {
      it = track_states_.erase(it);
    } else {
      ++it;
    }
  }
}
```

被 erase 的目标若再次出现，将被视为全新目标，所有 `honked_*` 标志位归零，重新开始计时。

## 4 时序示意

**场景一：社会车辆从右侧切入，v_ego = 50 km/h（≥ 30 km/h 门限）**

```
t = 0s    目标进入间隙区间，is_cutin=true，first_cutin_ts = t0
t = 1s    dur = 1s > kHornCutinFirstSec(1.0s)
          → VEHICLE + v_ego ≥ 30km/h → push HORN_AIR，expire = t+3s
t = 1~4s  active_horns_ 有效 AIR → cutin_horn=AIR → command_.horn=AIR
t = 4s    HORN_AIR 到期，active_horns_ 清空 → cutin_horn=OFF
          若领航车 horn=OFF → command_.horn=OFF
t = 6s    dur = 6s > kHornCutinSecondSec(6.0s)
          → VEHICLE → push HORN_AIR，expire = t+3s
t = 6~9s  active_horns_ 有效 AIR → command_.horn=AIR
t = 9s    HORN_AIR 到期
t = 9s+   目标离开，last_seen_ts 不再更新
t = 19s+  CleanupExpired：now - last_seen_ts > 10s → track_states_ erase，状态解锁
```

**场景二：领航车透传 HORN_ELECTRIC，后车同时检测到切入触发 HORN_AIR**

```
Update():             command_.horn = HORN_ELECTRIC
UpdateHornRequest():  cutin_horn    = HORN_AIR
MergeHorn(ELECTRIC, AIR) → HORN_BOTH
最终输出：            command_.horn = HORN_BOTH
```

**场景三：并行场景，v_ego = 70 km/h（> 60 km/h 门限）**

```
t = 0s    目标与后车并行，is_parallel=true，first_parallel_ts = t0
t = 10s   now - first_parallel_ts > kHornParallelSec(10.0s)
          && v_ego > kHornParallelSpeed(60km/h) → push HORN_AIR，expire = t+3s
t = 10~13s command_.horn=AIR
t = 13s   到期 → command_.horn=OFF
```

## 5 调试日志

`UpdateHornRequest` 在以下关键节点输出 `ADEBUG` 日志：

| 事件 | 日志 key 字段 |
| --- | --- |
| 自车 SL 区间 | `Ego SL: front_s=..., rear_s=...` |
| 领航车 SL 区间 | `leader_start_s=..., leader_end_s=...` |
| 每个障碍物判定结果 | `Obstacle obs_pid: s_in_gap=..., s_in_parallel=..., lateral_dist=..., threshold=..., is_cutin=..., is_parallel=...` |
| 切入第一次触发（1s） | `CutIn 1s horn: obs_pid=... type=... horn=... cutin_dur=...` |
| 切入第二次触发（6s） | `CutIn 6s horn: obs_pid=... type=... horn=...` |
| 并行触发（10s） | `Parallel 10s horn: obs_pid=...` |
| 每帧合并结果 | `UpdateHornRequest, cutin_horn=...` |

查看日志示例：

```bash
grep "Platoon horn\|CutIn\|Parallel\|Ego SL\|leader_start" planning.log | head -50
```

## 6 验证方法

### 6.1 单元验证场景

| 场景描述 | 初始条件 | 期望输出 |
| --- | --- | --- |
| 低速切入，第一次鸣笛 | v_ego=20km/h，目标进入间隙后持续 2s | 2s 时输出 HORN_ELECTRIC，持续 3s 后 OFF |
| 高速切入，第一次鸣笛 | v_ego=50km/h，目标进入间隙后持续 2s | 2s 时输出 HORN_AIR，持续 3s 后 OFF |
| 切入两次鸣笛 | v_ego=任意，目标切入持续 7s | 1s 触发第一次，6s 触发第二次 HORN_AIR |
| 行人切入 | PEDESTRIAN，持续 7s | 1s 时 HORN_ELECTRIC，6s 时 HORN_ELECTRIC |
| 高速并行触发 | v_ego=70km/h，并行持续 11s | 10s 时触发 HORN_AIR |
| 低速并行不触发 | v_ego=50km/h（< 60km/h），并行 15s | 不触发（车速未达门限） |
| 并行低速计时、高速触发 | 目标 0s 开始并行，v_ego 前 5s=50km/h，后升至 70km/h | 超过 10s 且车速满足时触发 HORN_AIR |
| 目标离开 9s 后重入 | 离开 9s < kHornTrackExpireSec | 状态保留，不重置 honked_* |
| 目标离开 11s 后重入 | 离开 11s > kHornTrackExpireSec | CleanupExpired erase，重新开始计时 |
| 领航车同步鸣笛合并 | leader=HORN_AIR，cutin=HORN_ELECTRIC | merged=HORN_BOTH |
| 编队失效清理 | is_valid_=false | track_states_ 和 active_horns_ 清空，不改 horn |

### 6.2 端到端验证

1. 启动 planning 与编队仿真，编队状态置为 FOLLOW，领航车距后车约 25m；
2. 在 s=12m 处注入社会车辆（v_ego=50km/h），持续 2s；
3. 检查 `ADCTrajectory.platoon_command.horn` 时序：
    - t < 1s：`HORN_OFF`
    - 1s < t < 4s：`HORN_AIR`（v_ego ≥ 30km/h）
    - t > 4s：`HORN_OFF`
4. 同时令领航车 horn=HORN_ELECTRIC，验证合并后输出为 `HORN_BOTH`；
5. 注入并行目标（v_ego=70km/h），持续 11s，验证 10s 后输出 `HORN_AIR`；
6. 使用 debug_tool 查看 `cutin_horn` 与合并后 horn 字段的时序，与预期对齐。



# Safety Guardian 自车区域地图（Ego Region Map）设计说明

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 相关代码 | `common/world/ego_region_map.h`、`tasks/builders/ego_region_map_task.*` |
| 管线位置 | Context：`PrimaryDriverModelTask` → `EgoRegionMapTask` → `PredictionObstacleProcessTask`（相交打标） |
| 总览 | [设计文档-SafetyGuardian-Context.md](./设计文档-SafetyGuardian-Context.md) |
| 状态 | 区域多边形已落地；`PredictionObstacleProcessTask` 已用轮廓相交填 `obstacle.region.*`；`FrontBlindZoneAlarmTask` 读 `region.front_blind_area` |

---

## 1. 目的

在自车周围建立一套**可可视化、可配置**的空间区域多边形（Region Map），用于：

1. **调试可视化**：在 Foxglove / debug JSONL 中画出各风险关注区；
2. **目标分类**：`PredictionObstacleProcessTask` 用目标轮廓与各 polygon 相交，给 `obstacle.region.*` 打标；
3. **风险监控前置**：为前向、侧向、横穿、切入、后方等场景提供统一几何底座。`FrontBlindZoneAlarmTask` 读 processed 上的 `region.front_blind_area`。

区域之间**允许重叠**；是否互斥留给分类阶段的优先级与运动学门控，不在画图时裁切。

---

## 2. 坐标系与车身基准

```
        +y（左）
         ↑
         |
         ········ 车头方向 → +x（前）
         |
    后轴原点（牵引车参考点）
```

| 符号 | 含义 | 默认值 |
|---|---|---|
| `x_front` | 保险杠相对后轴 | `6.521 m`（`ego_front_offset_m`） |
| `x_rear_tractor` | 牵引车尾相对后轴 | `1.454 m` 后方（`ego_rear_offset_m`） |
| `half_w` | 车半宽 | `1.3 m` |
| 挂车 | hitch + `trailer_detection.theta` | 与 collision / debug 一致 |

世界系与 `EgoState` / planning 轨迹相同；实现时在世界系生成 polygon。

---

## 3. 总览图

俯视示意（+x 朝上 = 车头方向）：

```text
                         ▲ +x 前
                         │
         切入(左·1邻道)   │   前方行驶区(沿 planning，≤80m)   切入(右·1邻道)
              \          │          │                          /
               \    横穿左半(扩散) 盲区(车宽×前7m,沿姿态)  横穿右半(扩散)
                \        │          │                          /
     左侧带(2邻道,+前后3m) │    ★牵引车 | 绞盘空隙 | 挂车★     右侧带
              高危(2m,不前后伸)                              高危(2m)
                         │
                    后方区 = 车尾朝向直线矩形 × (本车道+左右邻道)
                         │
                         ▼ 后
```

数据流：

```mermaid
flowchart LR
  WM[WorldModelTask<br/>ego + history]
  SR[SceneRecognitionTask]
  PD[PrimaryDriverModelTask<br/>PredictedPath]
  RM[EgoRegionMapTask<br/>画区域 polygon]
  FS[FreeSpaceTask]
  POP[PredictionObstacleProcessTask<br/>目标 × polygon → region 标志]

  WM --> SR --> PD --> RM --> POP --> FS
```

---

## 4. 各区域定义

### 4.1 `ego_body` — 自车车身（精确两块）

| 项 | 说明 |
|---|---|
| 存储 | `tractor_polygon` + `trailer_polygon`（可无挂） |
| 牵引车 | `BuildVehicleBoxFromReference(后轴, heading, front, rear, half_w)` |
| 挂车 | 有挂且 trailer 话题新鲜：按 hitch + 铰接角建第二块矩形 |
| 绞盘空隙 | **不属于**车身；目标落在空隙中不得标 `ego_body_area` |

```text
  ┌──────────┐
  │  牵引车   │  ← tractor_polygon
  └────┬─────┘
       ○ 绞盘（空隙，不画进 body）
  ┌────┴─────┐
  │   挂车    │  ← trailer_polygon
  └──────────┘
```

---

### 4.2 `front_blind_area` — 前方盲区

| 项 | 说明 |
|---|---|
| 参考点 | 车头中点（保险杠）起向前 |
| 形状 | 沿 planning 姿态铺的等宽廊道（无轨迹时：沿航向矩形） |
| 宽度 | 自车宽度（`2 * ego_half_width_m`） |
| 长度 | `min(7.0 m, 沿轨迹从保险杠到进入领航车包络的弧长)`（`ego_region_map.front_blind_length_m`；轨迹碰不到包络则 7 m）。弧长是该区域所铺轨迹中心线第一次进入领航车有向包络的 path-s，减去保险杠 s 与 margin。不用自车航向的最小纵向投影：掉头跟车时包络的最小 x 可以落到保险杠后面，按航向会裁成零长度。规划/运动学刹停把路径截短时**不缩短**，沿末端姿态补到该长度 |
| 车身 | 廊道从保险杠起，不往后盖车身；若仍与牵引/挂车盒子相交，只标 `ego_body_area`，不再标盲区 |
| 用途 | 车头近距不可见区。`FrontBlindZoneAlarmTask` 读 `region.front_blind_area`：`is_debug==1` 或 `==2` 三帧闩锁；`is_debug==1` 消失边沿报 1 帧 |

```text
          ┌─────────────┐
          │ min(7m,沿轨迹到包络) │    宽度 = 自车宽，沿规划姿态弯曲
          └──────┬──────┘
               车头边
```

---

### 4.3 `front_driving_area` — 前方行驶区

| 项 | 说明 |
|---|---|
| 路径 | `ego_model.PredictedPath()`（planning） |
| 半宽 | `half_w + 0.5 m` |
| 最大长度 | 沿 path s 截断 **80 m** |
| 刹停 | 规划轨迹已减速到接近 0 时**提前截断**，不硬拉到 80 m |
| 领航车 | `front_driving_clamp_to_lead`：远界钳到轨迹中心线进入领航车包络的 path-s（沿轨迹，不是航向投影；碰不到包络则不裁）。**切入**与**高危前向帽**共用该远 s；**横穿不钳领航车尾** |
| Fallback | 无 planning 时：车头起直行矩形 |

```text
  planning 轨迹
       │
  ╭────┼────╮  half_w+0.5
  │    │    │
  │    │    │  ... 最长 80m，或到刹停点
  │    ●────│  ● 自车
```

---

### 4.4 `ego_rear_area` — 自车后方

| 项 | 说明 |
|---|---|
| 形状 | 车尾起、沿车身朝向的直线矩形。有挂车时锚在挂车尾、朝向用挂车航向；无挂车时锚在牵引车尾 |
| 长度 | `world_model.history_retain_length_m`（默认 50 m）。**不跟历史轨迹**：掉头后历史路径已经转到侧面，再沿历史铺会扫成一块不在正后方的楔形 |
| 宽度 | 本车道 + 左邻道 + 右邻道 |
| 车道宽 | 默认 `3.75 m`，单道上限 `5.0 m` |
| 半宽 | `0.5 × 3 × lane_width`（默认约 `5.625 m`） |
| 倒车 | 仅 R 挡，或底盘 `BACKWARD` 且车速 `> 0.2 m/s` 时**置空**。停车时定位纵向速度在 0 附近抖动不关后区 |

```text
  ★ 自车
  │
  │████████████████│  ← 车尾朝向直线矩形（约三车道宽，长度 = history_retain）
  │████████████████│
```

---

### 4.5 `ego_left_area` / `ego_right_area` — 自车左 / 右侧

| 项 | 说明 |
|---|---|
| 纵向 | 无挂车：车身包络 **前后各再伸出 3 m**；有挂车：挂车尾贴齐（**不再往后伸**），牵引车前仍伸出 3 m |
| 侧向 | **2 条邻道**（`2 × 3.75 m`），覆盖匝道并线观察 |
| 挂车 | 挂车位姿有效时对 **牵引车 + 挂车分别扩带再合并**（不看铰接角） |

```text
  ←3m→┌──────┐←3m→
  ████│ 自车 │████   侧向 2 邻道
  ████│      │████
  ←3m→└──────┘←3m→
```

---

### 4.6 `ego_left_high_risk_area` / `ego_right_high_risk_area` — 侧向高危

| 项 | 说明 |
|---|---|
| 纵向 | 无挂车：车身包络 **前后各再伸出 3 m**；有挂车：挂车尾贴齐（**不再往后伸**），牵引车前仍伸出 3 m |
| 侧向 | 贴车约 **2 m** |
| 挂车 | 同左右侧：挂车位姿有效时双体分别计算再合并 |
| 关系 | 嵌在 left/right 内，重叠保留 |

```text
  ←3m→┌──────┐←3m→
  █   │ 自车 │   █  ← 仅 ~2m 贴身带，纵向与宽区相同外伸规则
  █   └──────┘   █
  ←3m→          ←3m→
```

---

### 4.7 `left_crossing_area` / `right_crossing_area` — 左 / 右横穿

**形状约定（已定）：车头处底宽，向前扩散**（正三角 / 扇形开口朝前），不是收尖倒三角。沿规划路径铺，转弯姿态与切入一致；远界不跟领航车尾。

| 项 | 说明 |
|---|---|
| 底（车头） | 覆盖本车道半宽（与 `front_driving` 半宽一致：`half_w+0.5`），左右对半分 |
| 前向 | 侧向随纵深变宽：`w_far = w_base + v_cross × T` |
| `v_cross` | 最大横穿速度 **25 kph** |
| `T` | **2.5 s** |
| 远点 | **`max_s` / 规划刹停**（不钳领航车尾） |
| 姿态 | 沿 planning 路径（含转弯）；无 path 时沿车头航向 |
| 合起来 | 左右半区合成为覆盖正前方的扩散漏斗 |
| 分类门控（后续） | 几何命中 **且** 横向靠近 ≥ 0.3 m/s |

```text
  远边（更宽）
  ╲           ╱
   ╲  左半  中线  右半  ╱
    ╲               ╱
     ■■■■■■■■■■■■■    ← 车头底宽 ≈ 本车道
           车头
```

几何上可与 `front_driving` / 切入重叠；后续用相对速度区分：

- 横向靠近 ≥ 0.3 m/s → 横穿；
- 同向且向本车道的 `v_lat` → 切入。

---

### 4.8 `left_front_cut_in_area` / `right_front_cut_in_area` — 左 / 右前方潜在切入

| 项 | 说明 |
|---|---|
| 起点 | **仅从车头往前**（不含车身平行段） |
| 远点 | **与 `front_driving_area` 同一段轨迹 s**（`max_s` / 轨迹进入领航车包络的 s / 规划刹停），不再用独立的 `v×2.5` |
| 侧向 | **1 条邻道** `3.75 m` |
| 用途 | 同向邻道加塞；匝道并线观察主要靠 left/right 侧带 |

```text
  ████ 切入带(1邻道)
  ████
  ████←—— 与行驶区同一远 s
    ┌──────┐
    │ 自车 │
```

---

## 5. 参数汇总（`EgoRegionMapConfig`）

| 配置键前缀 `ego_region_map.` | 默认 | 含义 |
|---|---|---|
| `enabled` | true | 总开关 |
| `ego_half_width_m` | 1.3 | 车半宽 |
| `ego_front_offset_m` | 6.521 | 前悬 |
| `ego_rear_offset_m` | 1.454 | 后悬 |
| `front_blind_length_m` | 7.0 | 盲区纵向上限：车头起、自车宽度、沿规划姿态；有领航则与「轨迹进入包络的弧长」取小；刹停不缩短 |
| `front_driving_lateral_offset_m` | 0.5 | 行驶区相对半宽的外扩 |
| `front_driving_max_s_m` | 80 | 行驶区最大弧长 |
| `front_driving_stop_speed_mps` | 0.2 | 视为刹停的速度 |
| `front_driving_clamp_to_lead` | true | 行驶区/切入/高危前向帽远界钳到轨迹进入领航车包络的 s；横穿不钳；碰不到包络则不裁 |
| `front_driving_lead_bound_margin_m` | 0 | 相对该进入点再沿轨迹内收 |
| `default_lane_width_m` | 3.75 | 默认车道宽 |
| `max_lane_width_m` | 5.0 | 车道宽上限 |
| `rear_lane_count` | 3.0 | 后方矩形车道数（自车+左右）；沿车尾朝向直线后伸，不跟历史 |
| `side_longitudinal_extend_m` | 3.0 | 宽区/高危共用。无挂：前后伸出；有挂：挂车尾贴齐 |
| `side_adjacent_lane_count` | 2.0 | 侧带邻道数 |
| `high_risk_lateral_m` | 2.0 | 高危侧向厚度 |
| `crossing_ttc_sec` | 2.5 | 横穿扩散时间窗（只定远边半宽） |
| `crossing_max_speed_kph` | 25 | 横穿设计速度 |
| `cut_in_adjacent_lane_count` | 1.0 | 切入邻道数；远界跟随 `front_driving` |

---

## 6. 与障碍物标志位的对应

`WorldModelObstacle::Region`（目标侧布尔标志，由后续分类填写）：

| 字段 | 对应 polygon |
|---|---|
| `front_driving_area` | `front_driving_area` |
| `front_blind_area` | `front_blind_area` |
| `ego_body_area` | `tractor_polygon` ∪ `trailer_polygon` |
| `ego_rear_area` | `ego_rear_area` |
| `ego_left_area` / `ego_right_area` | 同名 |
| `ego_left_high_risk_area` / `ego_right_high_risk_area` | 同名 |
| `left_crossing_area` / `right_crossing_area` | 同名 |
| `left_front_cut_in_area` / `right_front_cut_in_area` | 同名 |

`ego_body_area` 视为感知误识别（目标多边形落在牵引车或挂车盒子上）。分类互斥：一旦命中车身，只保留 `ego_body_area`，不再标高危 / 盲区 / 走廊 / 左右 / 横穿 / 切入。绞盘空隙不属于车身（两块盒子未覆盖的空带；当前车型俯视盒子在鞍座处交叠，该空带通常不存在）。
---

## 7. 调试输出

Debug frame 字段：`ego_region_map`

```json
{
  "valid": true,
  "has_trailer": true,
  "articulation_angle_rad": 0.12,
  "polygons": [
    {"name": "tractor_polygon", "points":[{"x":...,"y":...}, ...]},
    {"name": "front_blind_area", "points":[...]},
    ...
  ]
}
```

可用 `polygons[].name` 在可视化工具中分色绘制。

---

## 8. 覆盖范围自评与后续缺口

**当前集合对近场风险粗分类足够**：正前跟车、车头盲区、侧碰/并行、贴身高危、横穿、切入、后方接近。

可选后续增强（非本版必须）：

| 缺口 | 说明 |
|---|---|
| 绞盘空隙专用区 | 现靠「非 body」间接覆盖；若要专监控可加 `hitch_gap_area` |
| 侧后方 BSD 扇形 | 现用 rear ∩ left/right；经典后视镜盲区可另加扇形 |
| 场景自适应 | 路口加宽横穿、匝道加长切入（可用 `SceneContext`） |

---

## 9. 相关文件

- `modules/safety_guardian/common/world/ego_region_map.h`
- `modules/safety_guardian/common/world/world_model.h`（`EgoRegionMap`、`WorldModelObstacle::Region`）
- `modules/safety_guardian/common/config/safety_guardian_config.h`（`EgoRegionMapConfig`）
- `modules/safety_guardian/tasks/builders/ego_region_map_task.cc`
- `modules/safety_guardian/tasks/stages/context_build_task.cc`
- `modules/safety_guardian/common/debug/debug_frame.h`（`DebugEgoRegionMap`）

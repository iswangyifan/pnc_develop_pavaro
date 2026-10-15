# 设计文档 · SafetyGuardian 车道拓扑识别与可视化

| 项 | 内容 |
|---|---|
| 模块 | `safety_guardian` |
| 功能 | 从感知 `EmLanes` 车道中心线识别相邻车道的重叠、分流、汇流和交叉关系，并输出到调试帧与 Web 可视化 |
| 本次依据 | 当前 `git diff --cached` 中的 12 个暂存文件 |
| 主要入口 | `WorldModelTask::Execute()` → `UpdateLaneTopology()` |
| 主要输出 | `WorldModelLaneTopologySet`、`debug_frame.v2` 的可选 `lane_topology` 字段 |
| 安全边界 | 不改变 Risk / Active / 最终 `SafetyOutput`；`world_model.enable_lane_topology` 当前 conf 默认 **false**（临时关闭） |
| 时序能力 | 当前实现为单帧计算；未实现跨帧拓扑跟踪、确认和滞回 |
| 对照 | 2026-10-14 |

> 开启拓扑计算前确认 conf；关闭时不跑 `UpdateLaneTopology`，debug JSONL 可不含 `lane_topology`。

## 1. 设计结论

本次改动增加了一条完整的“感知车道中心线 → 世界模型 → 调试 JSONL → Web 图形化”的观测链路：

```text
InputSnapshot.em_lane_snapshot
        │
        ▼
WorldModelTask::UpdateLaneTopology
        │  新鲜性检查、构建中心线、两两车道几何比较
        ▼
WorldModelLaneTopologySet
        │
        ├── WorldModel / 下游可查询的本帧结构
        │
        └── BuildSafetyGuardianDebugFrame
                │
                ▼
        safety_guardian.debug_frame.v2 JSONL
                │
                ▼
        PixiWorldView：SPLIT / MERGE / CROSS / OVERLAP / NO_OVERLAP
```

核心算法不是语义车道图，也没有读取地图拓扑关系。它使用感知输出的二维中心线，通过以下几何规则估计关系：

- 两条中心线在大部分公共区间近似重合：直接判定为 `OVERLAP`，不进行全量线段相交检测；
- 线段相交且满足最小交叉角、交点前后两侧分离和符号翻转：判定为 `CROSS`；
- 同一 `x` 范围内距离小、航向相近：判定为重叠区；
- 重叠区靠近车道起点：判定为 `SPLIT`；
- 重叠区靠近车道终点：判定为 `MERGE`；
- 重叠区既不靠近起点也不靠近终点：判定为 `OVERLAP`，不再误报为 `CROSS`。

因此，这项功能适合调试、回放和验证感知车道几何，不应直接被解释为规划可执行的 lane graph，也不应直接作为安全控制触发条件。

## 2. 系统架构

### 2.1 分层结构

| 层次 | 文件 | 职责 |
|---|---|---|
| 输入层 | `common/input/input_snapshot.h`、`em_lane.proto` | 保存最新的 `EmLanes` 快照及接收时间，用于新鲜性判断 |
| 世界模型层 | `tasks/builders/world_model_task.*` | 每帧构建 `WorldModel`，调用拓扑计算器并写入本帧结果 |
| 算法层 | `common/world/lane_topology_calculator.*` | 将 `LaneInfo` 转换成中心线，执行相交和近距离重叠计算 |
| 数据结构层 | `common/world/lane_topology.h`、`world_model.h` | 定义单条拓扑关系、拓扑集合和查询接口 |
| 调试帧层 | `common/debug/debug_frame.*` | 将世界模型的拓扑结果附着到对应车道中心线 |
| 序列化层 | `common/debug/debug_frame_jsonl_writer.cc` | 把拓扑字段写入 `safety_guardian.debug_frame.v2` JSONL |
| 前端类型层 | `tools/visualizer/web/src/data/debugFrame.ts` | 声明 JSONL 对应的 TypeScript 类型 |
| 前端展示层 | `tools/visualizer/web/src/scene/PixiWorldView.tsx` | 在车道线上绘制标签，并在点选检查面板显示字段 |

### 2.2 与 SafetyGuardian 主流程的关系

`WorldModelTask` 属于 Context 构建阶段。它负责把输入整理为 `WorldModel`，不负责风险评估和动作选择。本次拓扑结果只增加 `WorldModel` 的一组观测数据：

```text
SafetyGuardianNode::Proc
  └─ Guardian::Process
      └─ ContextBuildTask
          └─ WorldModelTask
              ├─ 构建 EgoModel / lane_lines / obstacle 等既有数据
              └─ 计算 lane_topology（本次新增）
      ├─ RiskAssessmentTask       // 暂存区未改动
      └─ ResponseActionTask       // 暂存区未改动
```

当前暂存区没有发现 Risk 或 Active 阶段消费 `QueryLaneTopology()` 的代码，也没有新增控制或安全输出字段。因此，该功能在当前版本中的实际作用是世界模型可观测性和调试可视化。

## 3. 输入与前置条件

### 3.1 原始输入

算法使用 `pnc::EmLanes` 中的 `lane_info`：

| 字段 | 用途 |
|---|---|
| `lane_id` | 当前车道的稳定标识，用于建立 `lane_id ↔ overlap_lane_id` 关系 |
| `pts_center[]` | 优先使用的离散车道中心线点，坐标为二维 `x/y` |
| `curve_center` | 当离散中心线不足两个有效点时，使用三次曲线回退采样 |
| `curve_center.c0...c3` | 计算 `y(x)=c0+c1x+c2x²+c3x³` |
| `curve_center.start/end` | 三次曲线采样的 `x` 区间 |
| `header` / TopicState | 由 `WorldModelTask` 用于判断 `EmLanes` 是否新鲜 |

输入不是地图车道图，不包含显式的 predecessor、successor、left/right 或 incoming/outgoing 关系。拓扑关系完全由几何推断产生。

### 3.2 执行前置条件

`UpdateLaneTopology()` 执行以下门控：

1. `Frame*`、`WorldModel*`、`injector_` 均非空；
2. `input.em_lanes` 在 `world_model.topic_timeout_sec` 内新鲜；
3. `input.em_lane_snapshot.lane_info_size() >= 2`；
4. 每条车道必须能够构建出至少两个不同的有限二维点。

任一条件不满足时，本帧拓扑被清空，`has_lane_topology=false`。

需要特别区分两种有效性：

| 字段 | 含义 |
|---|---|
| `world_model.valid` | 世界模型对象本帧已经完成基本构建，不代表拓扑有效 |
| `world_model.has_lane_topology` | 本帧找到了至少一条有效拓扑记录 |
| `world_model.lane_topology.valid` | 拓扑集合非空 |
| `WorldModel::HasLaneTopology()` | 上述标志均满足，且 `infos` 非空 |

没有检测到重叠时，当前实现同样会让 `has_lane_topology=false`；这意味着“没有拓扑”“输入不新鲜”“算法没有产出”在 WorldModel 层尚未被区分。

## 4. 数据结构与输出

### 4.1 单条拓扑记录

定义位置：[lane_topology.h](../../modules/safety_guardian/common/world/lane_topology.h)

```cpp
struct WorldModelLaneTopology {
  int32_t lane_id;
  int32_t overlap_lane_id;
  double start_s;
  double end_s;
  double lane_length;
  bool lane_split;
  bool lane_merge;
  bool lane_cross;
  bool lane_overlap;
  bool valid;
  LaneTopologyType type;
};
```

| 字段 | 语义 | 单位/约束 |
|---|---|---|
| `lane_id` | 当前记录所属车道 | 整数，来自 `LaneInfo.lane_id` |
| `overlap_lane_id` | 与当前车道发生几何关系的另一车道 | 整数 |
| `start_s` | 当前车道拓扑区间起点 | m，当前车道自身累计弧长坐标 |
| `end_s` | 当前车道拓扑区间终点 | m，当前车道自身累计弧长坐标 |
| `lane_length` | 当前车道中心线长度 | m |
| `lane_split` | 区间靠近车道起点且非交叉 | 布尔 |
| `lane_merge` | 区间靠近车道终点且非交叉 | 布尔 |
| `lane_cross` | 满足交叉角度和两侧分离条件的真实几何交叉 | 布尔 |
| `lane_overlap` | 两条中心线存在近似重合/近距离重叠关系 | 布尔 |
| `valid` | 当前记录是否有有效几何结果 | 布尔 |
| `type` | 内部枚举，`kUnknown/kNoOverlap/kOverlap` | 当前有效算法结果均为 `kOverlap` |

`start_s/end_s` 是每一条车道自身的局部累计距离，不是全局地图 `s`，也不是主参考线的 `s`。因此一对车道会生成两条对称记录，每条记录的 `s` 都按自己的中心线计算。

### 4.2 拓扑集合

`WorldModelLaneTopologySet` 包含：

- `valid`：集合中是否存在至少一条记录；
- `infos`：所有车道对产生的记录。

对于一对满足条件的车道，算法通常写入两条记录：

```text
lane A: overlap_lane_id = B, start_s/end_s 按 A 的弧长
lane B: overlap_lane_id = A, start_s/end_s 按 B 的弧长
```

### 4.3 调试帧输出

`DebugLaneLine` 增加可选字段：

```json
"lane_topology": [
  {
    "lane_id": 101,
    "overlap_lane_id": 102,
    "start_s": 18.0,
    "end_s": 42.0,
    "lane_length": 80.0,
    "lane_split": false,
    "lane_merge": true,
    "lane_cross": false,
    "lane_overlap": true,
    "valid": true
  }
]
```

JSONL 写出 `lane_id`、`overlap_lane_id`、三个区间数值、四个关系布尔值和 `valid`，没有写出 `LaneTopologyType type`。字段是可选的，原有不带拓扑字段的调试帧仍可被读取。

拓扑只挂到 id 形如 `lane_center_<lane_id>` 的非参考线车道中心线。车道标线、道路边界和 PNC reference line 不挂拓扑记录。

## 5. 端到端数据流

### 5.1 WorldModel 构建

`WorldModelTask::Execute()` 每帧开始时重新初始化 `WorldModel` 和 `EgoModel`，然后按当前输入快照构建各类世界信息。车道输入新鲜时，既有逻辑先调用 `AppendEmLanesToWorldModel()` 生成 `lane_lines`，随后调用本次新增的 `UpdateLaneTopology()`。

```text
EmLanes 快照
  ├─ AppendEmLanesToWorldModel
  │    └─ lane_center_<lane_id> 的 Debug/WorldModel lane line
  └─ UpdateLaneTopology
       └─ LaneTopologyCalculator::Calculate
            └─ world_model->lane_topology
```

### 5.2 调试帧组装

`BuildSafetyGuardianDebugFrame()` 调用 `AppendLaneLines()`：

1. 将当前帧 EM lane 线追加到调试帧；
2. 将 reference-line snapshot 追加到调试帧；
3. 如果 `world_model.HasLaneTopology()` 为假，直接结束拓扑附加；
4. 对 `lane_center_<id>` 解析 `id`；
5. 在 `world_model.QueryLaneTopology().infos` 中查找相同 `lane_id`；
6. 找到则挂载对应记录；否则创建 `valid=false`、`type=kNoOverlap` 的占位记录。

这里有一个当前实现的边界：如果本帧全局没有任何拓扑结果，函数在第 3 步直接返回，因此不会为每条中心线生成 `NO_OVERLAP` 占位项。只有“本帧至少有一条拓扑结果，但某一条中心线没有匹配关系”时，才会产生占位记录。

### 5.3 JSONL 与 Web

```text
DebugLaneLine.lane_topology
  → WriteLaneLines()
  → 每帧一行 JSON
  → TypeScript LaneLineDebug.lane_topology?
  → PixiWorldView.drawFrame()
  → 标签 / inspectFrameAt() 字段
```

此链路是调试输出链路，不是 Pavaro runtime topic 发布链路。暂存区没有新增 DDS/FastDDS topic，也没有改变 `SafetyOutput` 的序列化或发布。

对每个 `LaneInfo` 执行 `BuildLanePolyline()`：

## 6. 算法实现

### 6.1 中心线构建

对每个 `LaneInfo` 执行 `BuildLanePolyline()`：

1. 遍历 `pts_center`，丢弃非有限点；
2. 丢弃与前一个点距离不大于 `1e-6 m` 的重复点；

3. 若有效点数少于 2 且存在 `curve_center`，按 1 m 的 `x` 间隔采样三次曲线：

   ```text
   y(x) = c0 + c1*x + c2*x^2 + c3*x^3
   ```

4. 若仍少于两个点，则该车道不参与计算；
5. 按 `x` 升序排序；
6. 再次去除相邻重复点；
7. 计算累计弧长：

   ```text
   s0 = 0
   sk = s(k-1) + sqrt((xk-x(k-1))^2 + (yk-y(k-1))^2)
   ```

8. 总长度必须大于 `1e-6 m`。

排序的原因是当前算法假设 EM lane 的纵向坐标为 `x`，后续需要在两个车道的公共 `x` 区间内比较中心线。该假设适用于通常沿车辆前进方向展开的车道，但不适用于任意形状的闭环、急转弯或 `x` 不单调的轨迹。

### 6.2 公共位置插值

对中心线在给定 `x` 处做线性插值。设相邻点为 `p_i`、`p_(i+1)`，则：

```text
r = clamp((x - x_i) / (x_(i+1) - x_i), 0, 1)
p(x) = p_i + r * (p_(i+1) - p_i)
s(x) = s_i + r * (s_(i+1) - s_i)
theta(x) = atan2(y_(i+1)-y_i, x_(i+1)-x_i)
```

`InterpolateAtX()` 使用二分查找确定线段，返回位置、车道局部弧长 `s` 和局部航向 `theta`。

### 6.3 车道对筛选

有效中心线按输入顺序组成列表，对所有 `i < j` 的车道对进行比较。对一对车道，先计算公共 `x` 区间：

```text
```

x_start = max(lhs.x_first, rhs.x_first)
x_end   = min(lhs.x_last, rhs.x_last)
```

若 `x_end < x_start - 1e-6`，两条车道没有公共纵向范围，跳过。

### 6.4 近似重合过滤

在相交检测之前，算法会对两条中心线的公共 `x` 区间进行采样。若至少 80% 的有效采样点同时满足：

- 中心线间距不超过 `0.5 m`；
- 局部航向差不超过 `15°`；

则认为两条中心线近似重合，跳过全量线段相交检测，直接进入后面的 overlap 扫描。该步骤可以处理重复 lane ID、重复几何中心线以及感知输出的轻微点位差异。

```

对右侧线段表示为：
### 6.5 线段相交检测

对于没有被近似重合过滤的车道对，算法再做相交检测，以覆盖两条车道近似垂直、距离并不小但几何上穿过的情况。

对左侧线段表示为：

```text
p + t*r,  t ∈ [0, 1]
```

对右侧线段表示为：

```text
q + u*s,  u ∈ [0, 1]
```

用二维叉积求解：

```text
denominator = cross(r, s)
t = cross(q-p, s) / denominator
u = cross(q-p, r) / denominator
```

当 `|denominator| > 1e-6` 且 `t/u` 在线段范围内时，得到一个相交候选。候选还必须满足：

1. 两个线段的锐角夹角不小于 `20°`；
2. 在交点前后各 `2 m` 处都能得到有效采样；
3. 交点前后两侧的中心线距离均不小于 `0.25 m`；
4. 以 lhs 中心线局部切向量计算的有符号横向间隔，在交点前后发生符号翻转。

只有同时满足这些条件，才将相交点对应的两条局部弧长写入两车道的 `start_s=end_s`，并将 `lane_cross=true`。因此，重复中心线的相邻折点不会再被当成真实交叉。

平行或共线线段会被跳过；当前实现不计算共线重叠区的精确几何交集，而由后面的近距离采样逻辑处理。

### 6.6 近距离重叠检测

没有检测到线段相交时，按 `1.0 m` 的 `x` 步长扫描公共区间。每个采样位置计算：

```text
d(x) = ||p_lhs(x) - p_rhs(x)||
e(x) = |NormalizeAngle(theta_lhs(x) - theta_rhs(x))|
```

阈值如下：

| 常量 | 当前值 | 作用 |
|---|---:|---|
| `kSampleStepM` | 1.0 m | 公共区间采样步长 |
| `kMinOverlapDistanceM` | 1.0 m | 尚未进入重叠时的进入阈值 |
| `kMaxOverlapDistanceM` | 2.0 m | 已进入重叠后的保持阈值 |
| `kOverlapHeadingRad` | 30° | 航向差阈值 |
| `kNearCoincidentDistanceM` | 0.5 m | 近似重合过滤的距离阈值 |
| `kNearCoincidentHeadingRad` | 15° | 近似重合过滤的航向阈值 |
| `kNearCoincidentCoverage` | 80% | 近似重合采样覆盖率 |
| `kMinCrossingAngleRad` | 20° | 真实交叉的最小夹角 |
| `kCrossingSideSampleM` | 2.0 m | 交点两侧分离检查距离 |
| `kMinCrossingSideSeparationM` | 0.25 m | 交点两侧最小分离距离 |
| `kTopologyEndToleranceM` | 2.0 m | 起点/终点拓扑分类容差 |

状态转移为：

```text
in_overlap = false

if !in_overlap:
    d <= 1m 且 e <= 30°  → 进入重叠，记录 lhs/rhs start_s
    其他                 → 继续扫描

if in_overlap:
    d > 2m               → 结束扫描
    d <= 2m              → 更新 lhs/rhs end_s
```

算法只保留第一个连续重叠区。如果扫描到入口后立即结束，`end_s` 会被设置为 `start_s`，因此可能产生零长度拓扑区间。

### 6.7 SPLIT、MERGE、CROSS、OVERLAP 分类

对每条车道分别使用它自己的 `start_s/end_s/lane_length`：

```text
lane_overlap = !is_crossing
lane_split = lane_overlap && start_s <= 2m && end_s < lane_length - 2m
lane_merge = lane_overlap && start_s > 2m && end_s >= lane_length - 2m
lane_cross = is_crossing
```

对于 UI 显示，优先级是：

```text
SPLIT > MERGE > CROSS > OVERLAP
```

注意：`lane_split` 和 `lane_merge` 并不表示算法已经证明了真实道路的分流/汇流语义，而只是拓扑区间相对于当前中心线首尾的位置分类。

### 6.8 伪代码

```text
Calculate(em_lanes):
    infos = []
    lanes = BuildValidPolylines(em_lanes)

    for each unordered pair (lhs, rhs):
        common_x = intersection(lhs.x_range, rhs.x_range)
        if common_x is empty:
            continue

        near_coincident = IsNearCoincident(lhs, rhs, common_x)

        if !near_coincident and FindValidatedIntersection(lhs, rhs):
            append symmetric CROSS records at intersection s
            continue

        overlap = first contiguous region where:
            distance <= 1m and heading_error <= 30deg
        while overlap:
            keep scanning while distance <= 2m

        if overlap exists:
            append symmetric records
            classify each record as SPLIT/MERGE/OVERLAP

    return infos
```

## 7. 前端展示行为

### 7.1 图上标签

对于非 reference line 且开启 lane 可见性的车道线：

1. 取 `(start_s + end_s) / 2` 作为标签中心距离；
2. 在前端按调试帧 `points` 重新累计折线距离；
3. 线性插值得到标签锚点；
4. 显示 `SPLIT 12.0–28.0m`、`MERGE ...`、`CROSS ...` 或 `OVERLAP ...`。

颜色分别为蓝、绿、红。无效拓扑不绘制图上标签。

### 7.2 点选检查信息

点选车道线时，前端额外显示：

- 对 `LANE_CENTER` 中心线：
  - `start.s`：中心线起点转换到相对车体坐标后的纵向坐标，车体前方为正；
  - `start.d`：中心线起点转换到相对车体坐标后的横向坐标，车体左侧为正；
  - 转换复用前端 `worldToEgoLocal`，即先减去自车位置，再按自车航向旋转到车体坐标系；
- 对其他非 reference line 车道线：
  - `ego_to_lane_start`：自车到车道折线起点的欧氏距离；
  - `ego_to_lane_end`：自车到车道折线终点的欧氏距离；
- `lane_topology`：`NO_OVERLAP`、`SPLIT/MERGE/CROSS/OVERLAP lane=<id> [start–endm]`；
- `ego_to_intersection`：自车到 `start_s` 位置的欧氏距离。

中心线不再显示 `ego_to_lane_start` 和 `ego_to_lane_end`，避免把起点到自车的
欧氏距离误认为车道坐标。`start.s/start.d` 是车体坐标分量，不是拓扑记录中的
车道弧长 `start_s`；前者用于查看中心线起点相对车辆的位置，后者用于描述两条
中心线拓扑区间在各自中心线上的弧长位置。

`ego_to_intersection` 这个字段名在当前实现中也用于普通重叠区的起点，并不保证该点是数学意义上的线段交点。该命名应视为调试 UI 约定，而不是算法输出的严格语义。

## 8. 准确性与健壮性分析

### 8.1 已有保护

- 丢弃非有限中心线点；
- 去除相邻重复点，避免零长度线段造成异常；
- 对输入对象、输出指针和关键依赖做空指针检查；
- 插值结果、弧长、航向经过有限性检查；
- 对弧长结果 clamp 到 `[0, lane_length]`；
- 对平行线段跳过不稳定的相交计算；
- JSON 数值通过 `WriteNumber()` 写出，避免非法浮点值破坏 JSON；
- 前端对点坐标、距离和自车坐标做有限性检查；
- 输出字段为可选字段，旧调试帧兼容性较好。

### 8.2 影响准确性的因素

1. **几何代替语义**：仅凭距离、航向和端点位置不能可靠区分真实的分流、汇流、平行车道、服务区车道和临时感知误检。
2. **按 `x` 排序的假设**：适合纵向道路，遇到回头弯、环岛或横穿结构可能改变原始曲线顺序。
3. **固定阈值**：近似重合距离、航向覆盖率、交叉角度、两侧分离距离以及 overlap 的 1 m、2 m、30° 阈值均硬编码，不随车速、感知误差、道路类型或采样密度调整。
4. **1 m 采样误差**：短重叠区、窄交叉区和阈值边界可能被漏检或产生约 1 m 的定位误差。
5. **只取第一个区间**：同一对中心线存在多个分离重叠区时，只输出第一个连续区间。
6. **只取第一个交点**：验证通过的线段相交函数发现第一组相交线段后立即返回，不输出多个交点。
7. **共线情况不完整**：相交检测跳过平行/共线线段，依赖近似重合过滤和后续采样识别。
8. **车道 ID 假设**：没有对重复 `lane_id`、ID 重排或感知 ID 跨帧不稳定做处理。
9. **世界模型有效性歧义**：全局没有拓扑结果时，不区分“没有重叠”和“输入缺失/算法未产出”。
10. **WorldModel 与调试折线的坐标一致性假设**：算法按排序后的中心线计算 `s`，而调试帧/UI 使用其自身保存的点序列重新计算距离。若两者点序不同，标签可能出现位置偏差。

### 8.3 当前没有跨帧稳定性

虽然 `lane_topology_calculator.h` 的注释将时间过滤留给 `WorldModelTask`，但当前暂存区实际没有 `LaneTopologyTracker`、历史缓存、连续帧计数或滞回状态。`WorldModelTask::Execute()` 每帧清空并重建拓扑，因此：

- 感知短暂抖动会立即反映到 debug frame；
- `lane_id` 变化时没有几何关联；
- 没有“连续 N 帧确认”机制；
- 没有“丢失后保持 M 帧”机制；
- 没有输入时间回退、定位跳变或场景切换时的 tracker reset。

因此，当前结果应称为“本帧几何拓扑候选”，而不是稳定的跨帧道路拓扑。

## 9. 性能与复杂度

设有效车道数为 `N`，第 `i` 条车道包含 `P_i` 个点：

- 中心线构建和排序：约 `O(sum(P_i log P_i))`；
- 线段相交：最坏约 `O(Σ_i<j P_i P_j)`；
- 近距离采样：约 `O(N² X)`，其中 `X` 为公共 `x` 区间的 1 m 采样数量；
- 拓扑输出空间：`O(R)`，`R` 为输出关系记录数，最多与车道对数量同阶；
- 计算器本身无跨帧缓存，额外状态空间为当前帧中心线和结果集合。

在感知车道数量较少、中心线点数受控的常规道路场景下，该复杂度通常可接受。若未来输入包含大量车道、长中心线或密集临时线，建议先按包围盒、`x` 区间和横向距离做候选过滤，再执行线段级精确计算。

## 10. 优点

### 10.1 架构优点

- 算法与 WorldModel 解耦，`LaneTopologyCalculator` 是无状态、可单测的几何组件；
- WorldModel 只增加查询接口和数据字段，不侵入既有障碍物、道路边界和风险逻辑；
- 从输入到可视化形成闭环，便于回放验证算法假设；
- 调试字段为可选扩展，不破坏旧 JSONL 消费者；
- 不把调试候选关系直接升级为安全动作，安全边界清晰。

### 10.2 算法优点

- 同时支持离散中心线和三次曲线回退；
- 同时处理近似平行重叠与几何交叉；
- 使用进入阈值 1 m、保持阈值 2 m，单帧扫描内具有一定的空间滞回效果；
- 输出双向车道关系，前端可以从任意一条车道查看配对车道；
- `s` 坐标和 `lane_length` 使可视化不依赖固定点索引。

## 11. 缺点、风险与改进建议

### 11.1 近期修正建议

1. 增加 `calculation_status` 或 `input_valid`，区分无输入、不新鲜、无有效车道、无拓扑和计算失败。
2. 让 `AppendLaneLines()` 即使全局无拓扑也为每条中心线输出明确的 `NO_OVERLAP`，避免“字段不存在”与“无拓扑”混淆。
3. 将阈值移入 SafetyGuardian 配置，并记录实际阈值到调试帧元数据。
4. JSONL 增加 `type`、算法版本或 `classification_source`，避免前端只能依靠三个 bool 推断类型。
5. 统一算法和 UI 的中心线采样/点序，或者直接在调试帧中输出拓扑锚点坐标，避免二次累计距离造成偏移。
6. 清理未使用的 `<limits>`，并为 `lane_id` 重复、共线重叠、短线和非单调 `x` 增加单元测试。

### 11.2 增加跨帧跟踪的建议方案

如果要把“本帧候选”升级为“稳定拓扑”，建议保持当前计算器无状态，在 `WorldModelTask` 或独立 `LaneTopologyTracker` 中增加时序层：

```text
本帧 EmLanes
  → LaneTopologyCalculator
  → 几何关联 / lane pair matching
  → 连续帧确认与丢失滞回
  → 稳定 topology 输出
```

建议的最小状态包括：

| 状态 | 作用 |
|---|---|
| `first_seen_time` | 记录候选首次出现时间 |
| `last_seen_time` | 判断结果是否超时 |
| `observed_count` | 连续观测帧数 |
| `missed_count` | 连续丢失帧数 |
| `stable` | 是否达到确认门槛 |
| `last_geometry` | 在 lane ID 变化时做几何匹配 |

推荐策略：

1. 先用 `(min(lane_id), max(lane_id))` 作为快路径 key；
2. ID 不一致时，用中心线中点距离、航向差、区间重叠和 `start_s/end_s` 差值做几何匹配；
3. 连续 2～3 帧满足条件后再对外标记 `stable=true`；
4. 已确认关系连续丢失 2～3 帧后再清除；
5. `EmLanes` 超时、时间戳回退、定位跳变、车辆模式切换时清空 tracker；
6. 同时保留 `observed` 和 `stable`，调试界面显示二者，避免把滞回结果误认为当前帧精确观测。

若未来拓扑结果会参与安全决策，则还需要增加置信度、输入质量、最大保持时长和 fail-safe 策略，不能只靠前端显示用的 bool 字段。

## 12. 验证与验收建议

### 12.1 已完成的构建验证

本次暂存代码已在 x86 容器中完成：

- `safety_guardian_component` 目标编译和链接成功；
- `safety_guardian_tests` 目标及其测试可执行文件编译和链接成功；
- `lane_topology_calculator_unit_test` 直接执行通过，覆盖重复弯曲中心线和真实交叉两类核心场景；
- 构建过程中存在工程原有警告，但没有拓扑相关编译错误。

以上是编译级验证，不等价于算法准确率验证；当前没有完成 ebag 回放、实车数据回归或几何标注对比。

### 12.2 建议的单元测试集合

至少覆盖以下输入：

| 用例 | 期望 |
|---|---|
| 两条平行且间距 0.5 m 的中心线 | 产生对称重叠记录 |
| 两条平行且间距 3 m 的中心线 | 不产生记录 |
| 起点附近逐渐分开的中心线 | `lane_split=true` |
| 终点附近逐渐靠近的中心线 | `lane_merge=true` |
| 两条近似垂直且相交的中心线 | `lane_cross=true`，起止点为交点弧长 |
| 仅有 `curve_center` | 能按曲线采样计算 |
| 非有限点、重复点、单点中心线 | 丢弃无效车道，不崩溃 |
| 无新鲜 `EmLanes` | `has_lane_topology=false` |
| 多个不连续重叠区 | 明确验证当前只保留第一个区间的行为 |
| 车道 ID 改变但几何连续 | 当前单帧结果正常；未来 tracker 再验证连续性 |

### 12.3 建议的回放验收指标

- 车道对召回率、误报率；
- `start_s/end_s` 与标注的平均误差和 P95 误差；
- 分流/汇流/交叉分类混淆矩阵；
- 感知抖动下标签闪烁次数；
- 拓扑计算耗时 P50/P95/P99；
- 输入超时、lane ID 重排和定位跳变场景下的 fail-safe 行为。

## 13. 代码索引

- 数据结构：[lane_topology.h](../../modules/safety_guardian/common/world/lane_topology.h)
- 几何算法：[lane_topology_calculator.cc](../../modules/safety_guardian/common/world/lane_topology_calculator.cc)、[lane_topology_calculator.h](../../modules/safety_guardian/common/world/lane_topology_calculator.h)
- WorldModel 接入：[world_model.h](../../modules/safety_guardian/common/world/world_model.h)
- 每帧计算：[world_model_task.cc](../../modules/safety_guardian/tasks/builders/world_model_task.cc)、[world_model_task.h](../../modules/safety_guardian/tasks/builders/world_model_task.h)
- Debug 数据结构：[debug_frame.h](../../modules/safety_guardian/common/debug/debug_frame.h)
- Debug 帧组装：[debug_frame_builder.cc](../../modules/safety_guardian/common/debug/debug_frame_builder.cc)
- JSONL 序列化：[debug_frame_jsonl_writer.cc](../../modules/safety_guardian/common/debug/debug_frame_jsonl_writer.cc)
- Web 数据类型：[debugFrame.ts](../../modules/safety_guardian/tools/visualizer/web/src/data/debugFrame.ts)
- Web 绘制与检查：[PixiWorldView.tsx](../../modules/safety_guardian/tools/visualizer/web/src/scene/PixiWorldView.tsx)
- 回归测试：[lane_topology_calculator_unit_test.cc](../../modules/safety_guardian/tools/tests/lane_topology_calculator_unit_test.cc)

## 14. 总结

本次暂存区实现完成了一个低侵入的车道拓扑观测闭环：从新鲜的 EM lane 中提取中心线，先过滤近似重合几何，再按经过验证的几何相交和近距离规则生成车道对关系，将结果存入本帧 WorldModel，并通过 `debug_frame.v2` 传递给前端显示。其优点是实现简单、边界清晰、易于回放验证，且不改变现有安全决策链；其主要局限是几何启发式、固定阈值、单帧计算和若干输入/无拓扑状态未区分。

当前版本可以作为调试和算法验证基础。若要满足生产级稳定性，应优先补充明确的输入状态、标注驱动的精度回归、阈值配置化和跨帧 tracker，再评估是否允许任何安全功能消费稳定拓扑结果。

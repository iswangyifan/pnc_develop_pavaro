# Safety Guardian Visualizer 原则

本文档记录可视化工具的硬性原则。实现与后续改动必须遵守。

模块级原则见 `modules/safety_guardian/PRINCIPLES.md`。

## 1. OCC / Obstacle 信息必须展示原始值

**原则**：可视化渲染（地图叠加、坐标变换、prediction step 几何外推等）可以为了显示方便做 world / ego 变换；但**所有面向用户展示的 OCC 与 prediction obstacle 数值信息**，必须来自 debug JSONL **原始帧**，不得使用 `adaptDisplayFrame()` 或其它 display adapter 变换后的值。

### 必须保持原始（vehicle frame）的字段

适用于 OCC polygon（含 `occ_polygons`、`processed_occ_polygons`）与 prediction obstacle，包括但不限于：

- 位置：`x`、`y`、`heading`（若有）
- 速度：`vx`、`vy`、`speed`
- 尺寸：`length`、`width`
- 其它感知/预测原始属性：`id`、`type`、`sub_type`、`classification`、`source`、`tracking_times` 等

### 原始坐标系约定

与 safety_guardian 输入及 PNC 其它模块一致：

- **原点**：自车**后轴中心**
- **x**：车头方向（前）
- **y**：车身左侧（左）

### 允许变换的部分（不受本条限制）

- 多边形顶点、轨迹点、车道线等**几何绘制**坐标（可变换到 localization world 以便与 ego 定位对齐）
- prediction step 下的**几何外推**（用原始速度在对应坐标系下外推后，再变换到 display world 绘制）
- planning trajectory、ego localization 等**本来就是 world frame** 的数据

### 实现要求

- 场景 hover / click 的 inspector tooltip：`fields` 必须从 `frames[i]` 原始帧读取，不得从 `adaptDisplayFrame(...).frame` 读取 OCC / obstacle 数值。
- Debug target selection 携带的 `fields`：同上。
- 若 Inspector 面板或其它 UI 展示 OCC / obstacle 标量，同样必须使用原始帧。

### 反例（禁止）

- 在 tooltip 中展示 `adaptDisplayFrame` 变换后的 `vx` / `vy`，却让用户误以为是自车系速度。
- 仅为了“与地图方向一致”而改写 OCC / obstacle 的标量字段。

## 2. JSONL 只来自 x86 / 离线，车上不写 JSONL

**原则**：Visualizer 优先读 x86 logsim / 离线 replay 的完整 debug_frame JSONL（控制中间量已在帧内，与其它数据对齐）。车上不能写 JSONL。ARM 与 x86 的 `AINFO SG_CONTROL` 内容相同，visualizer 可从 glog 抽取。

### 实现要求

- 不得假设车端 log 目录里会有 `*.jsonl`。
- 有 `debug_frame` JSONL 时优先用它；否则从 `*safety_guardian*.log` 抽取 `SG_CONTROL` 键值行。
- 禁止再引入单独的 control jsonl 文件。

详见模块原则 `modules/safety_guardian/PRINCIPLES.md` §1。

## 3. 分区标题用 Title Case，禁止全大写

**原则**：面向用户的分区 / 面板 / Tab 标题使用 **Title Case**（英文实词首字母大写，其余小写），禁止源文字面量写成全大写，也禁止用 CSS `text-transform: uppercase` 把标题撑成全大写。

### 写

- `Alarms`、`Evidence`、`Collision Events`、`Risk Summary`
- Tab：`Model`、`Risk`、`Action`、`Other`
- 侧栏：`Frame`、`Playback`、`Layers`

### 禁止

- `ALARMS`、`EVIDENCE`、`COLLISION EVENTS`、`MODEL`、`RISK`
- 给 `.panel-title`、`.layer-section-title`、`.analysis-section h3`、`.inspector-tab-label` 等标题类加 `text-transform: uppercase`

### 不受本条限制

- 协议枚举与原始字段**值**：`WARNING`、`PREDICTION`、`FRONT_LEFT`、`FUTURE_BODY_OVERLAP`
- 缩写专名：`JSONL`、`OCC`、`TTC`、`HNP`
- 中文标题保持正常写法，不要套 uppercase（对中文无意义，还会误伤英文混排）

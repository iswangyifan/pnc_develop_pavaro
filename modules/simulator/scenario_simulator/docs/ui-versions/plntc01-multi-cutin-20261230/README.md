# PLNTC-01-002-01 实战搭建与多目标编排反哺（`plntc01-multi-cutin-20261230`）

- **来源用例**：`Planning_FMEA_场景测试用例_1204.xlsx` 工作表「后车无人安全测试集-主功能-V2.2」第 5 行 **`PLNTC-01-002-01`（多目标切入时的 Planning 处理耗时与输出时效）**
- **隔离分支**：`test/antigravity-sandbox-20261215`（零 C++ / proto 改动，不触碰基线工作区与 `18190`）

## 1. 实战搭建中暴露的 6 个平台问题与反哺修复

在用新版控制中心实际搭建 `PLNTC-01-002-01`（5 车同场、60 s 长窗口、0 / 1 / 2 / 4 辆邻道切入对照）时，发现了仅在单车 12 s 场景（`#913`）下看不出来的 6 个真实问题，并全部即时反哺修复：

| # | 实战暴露的问题 | 反哺修复 | 改动文件 |
|---|---|---|---|
| 1 | **`AFTER / TIME / CIRCLE` 触发无法在 UI 中叠加相对自车条件**（底层 C++ `TriggerSceneEngine` 与前端 `virtualSceneLibrary` 原生支持同帧 `AND/OR` 组合，但 `EventInspector` 隐藏了添加入口，且 `AFTER + 1 条相对条件` 时缺少 `AND/OR` 切换器） | 在 `AFTER / TIME / CIRCLE` 模式下新增 `＋ 叠加相对自车条件（AND / OR）` 按钮；当基础条件 + ≥1 条相对条件共存时即显示 `全部满足 AND / 任一满足 OR` 切换器。借此可直接表达「**等前车驶回邻道完成 `AND` 前方净距 ≤ 30 m（提前打断）**」，根治定死时间切空气 | `console/EventInspector.tsx`、`console/event-inspector.css` |
| 2 | **实跑曲线、画布触发钉与顶栏摘要写死只看 `objects[0]`**（在 `PLNTC-01-002-01` 中 `#1` 是 110 m 外匀速前车，切入车是 `#2–#5`，选中 `#2–#5` 时曲线仍死盯 `#1`） | `scene-validity.mjs`（`check_version: 4`）为每个 `object_checks[i]` 独立保存降采样轨迹 `samples`；`RealTrialCharts`、画布 `realTriggerPin` 与顶栏摘要条全面跟随当前选中目标动态切换；`case-manager.mjs` 自动升级旧版 `overlay.json` 缓存 | `console/scene-validity.mjs`、`console/case-manager.mjs`、`console/RealTrialCharts.tsx`、`console/WorkbenchScene.tsx` |
| 3 | **多目标「实跑核对」总览不可点击切换 & 未触发诊断跨目标不切车** | 顶部多目标摘要升级为带颜色圆点的可点击切换胶囊；`jumpToRule(eventIndex, ruleIndex, objectId)` 支持跨目标切车 + 展开事件 + 脉冲高亮未命中条件 | `console/EventInspector.tsx`、`console/WorkbenchTrialContext.tsx`、`console/main.tsx` |
| 4 | **`PLNTC-01-002-01` 核心观测指标（Planning 单帧耗时与发布间隔）需手工解析 `planning.jsonl`** | `scene-validity.mjs` 新增低内存流式扫描 `computePlanningTimingStats(runDir)`，客观统计 `latency_stats.total_time_ms`（均值 / P95 / 最大 / `>100ms` 帧数）、发布间隔（均值 / P95 / 最大 / `>150ms` / 时间戳单调性）与降级/急停帧数，并在「实跑核对」与「运行记录」直接呈现（严守只呈事实、不判 PASS/FAIL 红线） | `console/scene-validity.mjs`、`console/EventInspector.tsx`、`console/Observation.tsx` |
| 5 | **5 车同屏辨识度与 60 s 长场景微交互不足**（对象大纲圆点全同橙色；`CUT_OUT` 默认写死 `+3.4 m` 导致右侧车错切左道；60 s 下 3.5 s 切入短块不显示相对触发徽标） | 对象大纲与检查器标题圆点对齐画布/时间轴 5 色调色板；`CUT_IN/CUT_OUT` 新增按当前车道宽度的 `左邻 / 本道 / 右邻` 快捷按钮且按出生侧自动对称；`SceneTimeline` 窄块（≥26 px）显示紧凑 `⚡` / `⇄` 标识 | `console/ObjectPanel.tsx`、`console/EventInspector.tsx`、`console/SceneTimeline.tsx` |
| 6 | **运行记录页 `buildCompactObjectCheck` 的 `min_gap` 仅取首车**（导致多车切入组显示前车 `101.0 m` 而非切入车最小净距） | 改为聚合全部已观测目标的全局最小 `min_gap` 与最早 `trigger_t` | `console/scene-validity.mjs` |

## 2. `PLNTC-01-002-01` 4 组事件编排方案（`#961`–`#964`）

全部 4 组均采用相同初态与 60 s 独立冷启动环境（3 车道直道宽 `3.75 m`、长 `3000 m`、限速 `80 km/h`；自车空载 `18 t` 带空挂、初速 `60 km/h`、轮扭矩模型 `t`、编队领航 `150 m / 60 km/h`、`Control + Safety + SafetyMonitor` 全开；前方目标车 `#1` 位于 `+110 m` 同向 `60 km/h` 全程伴随）：

- **`#961`（0 辆切入对照）**：仅前方目标车 `#1`。
- **`#962`（1 辆切入）**：`#1` + 左邻车 `#2`（`x=45 m, y=+3.75 m, 50 km/h`，`前方净距 ≤ 30 m AND 相对速度 ≤ -1 m/s` 提前打断切入 → 加速稳速 → 驶回左邻道伴随至 60 s）。
- **`#963`（2 辆切入）**：在 `#962` 基础上新增右邻车 `#3`（`x=62 m, y=-3.75 m, 52 km/h`，**`AFTER(#2 驶回左邻道 完成) AND 前方净距 ≤ 30 m`** 提前打断切入 → 稳速 → 驶回右邻道）。
- **`#964`（4 辆切入）**：全员 5 车从 `t=0` 到 `t=60 s` 全程存活于 `/perception/em/prediction`，`#2 → #3 → #4 → #5` 左右交替无缝接力，全部通过 `AFTER(前车切出完成) AND 前方净距 ≤ 30–32 m` 触发，彻底避免真实 PNC 减速后发生“切空气”。

## 3. 真实 PNC 独立冷启动闭环验证结果（60 s × 4 组）

全部 4 组均在隔离端口 `18298` 经真实 PNC 容器（`harbor.deepway-inc.com/drive/dw_ros_env:v2.9.25`）独立冷启动执行完毕并完成容器清理（以下仅为场景有效性核对与客观时效观测，不构成算法 PASS/FAIL 结论）：

| 组别 | 场景 | Run ID | 切入车数 | 场景有效性 | 实测切入时刻 / 触发净距 | 自车最低速 | Planning 耗时（均值 / P95 / 最大） | `>100ms` 帧 | 发布间隔（均值 / P95 / 最大） | `>150ms` 帧 | 降级 / EStop |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 车对照 | `#961` | `47547bc5` | 0 | `valid=true` (1/1) | — | `59.66 km/h` | `11.50 / 13.69 / 15.70 ms` | `0` | `100.07 / 103.15 / 105.15 ms` | `0` | `0 / 0` |
| 1 车切入 | `#962` | `37095e35` | 1 | `valid=true` (6/6) | `#2`: `2.33 s` / `29.92 m` | `53.08 km/h` | `12.02 / 14.81 / 17.07 ms` | `0` | `100.08 / 103.53 / 106.27 ms` | `0` | `0 / 0` |
| 2 车切入 | `#963` | `6615b9d2` | 2 | `valid=true` (11/11) | `#2`: `2.31 s` / `29.93 m`<br>`#3`: `14.82 s` / `28.08 m` | `53.08 km/h` | `12.45 / 15.04 / 17.25 ms` | `0` | `100.08 / 103.33 / 105.97 ms` | `0` | `0 / 0` |
| 4 车切入 | `#964` | `727f8b32` | 4 | `valid=true` (20/20) | `#2`: `2.30 s` / `29.77 m`<br>`#3`: `14.82 s` / `26.57 m`<br>`#4`: `27.33 s` / `28.69 m`<br>`#5`: `39.83 s` / `27.58 m` | `52.76 km/h` | `13.37 / 16.01 / 18.14 ms` | `0` | `100.08 / 104.00 / 106.10 ms` | `0` | `0 / 0` |

## 4. 实页截图

- `#964` 目标 `#3` 的 `AFTER + RELATIVE (AND)` 复合事件编排、5 色对象大纲与 60 s 时间轴：`01-964-obj3-after-relative.png`
- `#964` 「实跑核对」多目标切换胶囊与 Planning 时效观测卡：`02-964-verify-planning-stats.png`
- 点击 `#4` 胶囊展开「实跑曲线」联动切换为 `目标 #4 纵向净距 Δs(t)` 与四波真实 PNC 减速恢复曲线：`03-964-obj4-charts-overlay.png`
- 运行记录页客观展示 Planning 耗时与发布间隔统计：`04-run-center-plntc01.png`

## 5. 测试验证

- 前端构建：`node modules/simulator/scenario_simulator/console/build.mjs`（68 modules，0 错误）
- 单元测试：9 个测试文件共 **17/17 全部通过**（含新增 `computePlanningTimingStats` 与多目标 `samples` 断言）
- 真实浏览器（Chrome `1520×960`）：`PAGE_ERRORS = 0`；无残留 `pnc-case-*` 容器；基线工作区与 `18190` 未被触碰。

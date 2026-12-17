# 真实道路设置面板、道路限速透传与收掉假「预览道路参照」（2026-12-17）

## 改前问题（修改原因）
1. **左下角「预览道路参照」与真运行脱节**：旧离线预览留下的 `预览道路参照`（对向车道/非机动车道）不生效到真实仿真器，一修改还会把顶栏切到 `仅预览 · 左侧道路参照`，导致画布路面与真实运行不一致。
2. **道路精细参数编辑不便**：顶栏下拉只有 5 个固定直道预设，想改自定义车道数（如 5/6 车道）、自定义车宽（如 3.5 m）或直道长度需绕去第 3 步折叠区；仿真器原生支持的 **道路限速 `max_speed_limit`** 也未在 UI 透出。

## 具体改动
1. 新增 [RoadInspector.tsx](../../console/RoadInspector.tsx)：复用 `.sb-accordion` 折叠卡片样式，在右侧栏提供道路类型切换（同向直道 / 标准环道 / 匝道 OSM）、5 个快捷直道预设、同向车道数量（1–6，自动收敛 `ego_lane`）、车道宽度（2.5–5.0 m）、直道长度（200–10000 m）及 **道路限速 `max_speed_limit_kph`（km/h，含恢复默认）**。
2. [case-manager.mjs](../../console/case-manager.mjs)：新增可选字段 `max_speed_limit_kph`（范围 5–130 km/h，完全向后兼容既有已保存用例），真实透传给 C++ 仿真器 `scenario.lane_source.max_speed_limit`（并写入交付摘要 Markdown）。
3. [VirtualSceneWindow.tsx](../../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow.tsx)、[WorkbenchScene.tsx](../../console/WorkbenchScene.tsx)、[ObjectPanel.tsx](../../console/ObjectPanel.tsx)、[main.tsx](../../console/main.tsx)、[CaseExecution.tsx](../../console/CaseExecution.tsx)：
   - 工作台模式下隐藏旧 `预览道路参照` 并去掉顶栏下拉中的 `仅预览 · 左侧道路参照`（全部 7 个真实道路选项 100% 保留）；
   - 顶栏「运行道路」旁新增「道路设置」按钮、左侧「场景对象」顶部新增可点击 `道路` 行，与「自车」「领航车」「目标 #N」同构切换右侧属性栏；
   - 第 3 步「配置并运行 → 更多环境设置」同步透出 `道路限速 (km/h)`，双向实时联动。
4. [trial.test.mjs](../../console/trial.test.mjs)：补充 `max_speed_limit_kph` 合法/越界校验单测；重编 `web/editor/` 并热更新 `18297` 后端。

## 改前 / 改后对比截图
- 改前（左下角含假「预览道路参照」、顶栏含「仅预览 · 左侧道路参照」）：[`../ego-inspector-20261217/01-ego-inspector-selected.png`](../ego-inspector-20261217/01-ego-inspector-selected.png)
- 改后（点顶栏「道路设置」打开右侧真实道路设置面板，旧假参照已隐藏）：[`01-road-inspector-default.png`](./01-road-inspector-default.png)
- 改后（改为 4 车道 / 3.5 m / 4000 m / 限速 70 km/h → 画布实时变为 4 车道、顶栏与对象行同步）：[`02-road-custom-4lane-70kph.png`](./02-road-custom-4lane-70kph.png)
- 改后（第 3 步「配置并运行」全部字段双向同步为 4 车道 / 3.5 m / 4000 m / 70 km/h）：[`03-road-step3-synced.png`](./03-road-step3-synced.png)

## 验证结果
- 前端构建：Vite 59 模块 629ms 零错误；11/11 控制台单测全过（含新增限速校验）。
- Playwright 真实 Chrome 5 项 E2E 全过（旧假参照已移除、7 真实道路预设全保留、4 车道/3.5m/4000m/70km/h 四端同步、第 3 步字段核验、道路↔自车↔目标无缝切换）。

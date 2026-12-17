# 自车一等对象选中、右侧自车属性栏与速度统一（2026-12-17）

## 改前问题（修改原因）
1. **自车属性入口过深且不对称**：在专业编排第 2 步「编排动作」中，道路与领航车已前置到画布顶栏与左侧对象栏，唯独「自车」在左侧「场景对象」里是只读文本、画布点击无响应，修改自车初速/车道/带挂/质量必须绕去第 3 步「配置并运行 →」抽屉（改前见 [`../storyboard-per-action-20261216/after-case901-per-action.png`](../storyboard-per-action-20261216/after-case901-per-action.png)）。
2. **「预览车速 (m/s)」与「运行初速 (km/h)」割裂**：时间轴工具栏的 `预览车速 (m/s)` 不回写 `environment.ego_speed_mps`，单位与第 3 步抽屉也不一致，极易导致预览和闭环试运行速度对不上。
3. **初速浮点尾数显示**：第 3 步抽屉 `ego_speed_mps * 3.6` 用 `toFixed(4)` 时会出现 `60.0012` 这类尾数。

## 具体改动
1. 新增 [EgoInspector.tsx](../../console/EgoInspector.tsx)：复用 `.sb-accordion` 折叠卡片样式，在右侧栏集中编辑自车 6 项属性（初速 `km/h` 滑块+数字、起始车道快捷按钮、初始里程、带挂/不带挂、整车质量、控制模型），与 `environment` 双向实时绑定。
2. [VirtualSceneWindow.tsx](../../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow.tsx)：仅在 `workspace` 模式新增可选 `inspectorOverride` 插槽，选中自车时切换右侧栏为 `EgoInspector`（保留顶部「添加障碍物」按钮，非工作台模式零改动）。
3. [ObjectPanel.tsx](../../console/ObjectPanel.tsx)、[WorkbenchScene.tsx](../../console/WorkbenchScene.tsx)、[SceneTimeline.tsx](../../console/SceneTimeline.tsx)、[main.tsx](../../console/main.tsx)：
   - 左侧「场景对象 → 自车」、画布顶栏新增的 `自车 · XX km/h · 带挂/无挂` 快捷按钮、画布自车图形、时间轴 `自车 · PNC` 轨道四处均可一键选中自车；新建空白场景自动选中自车。
   - 时间轴速度输入统一为 `自车初速 (km/h)`，与 `environment.ego_speed_mps` 及画布预览单源双向同步，消除独立 `预览车速 (m/s)` 冲突。
4. [CaseExecution.tsx](../../console/CaseExecution.tsx)：第 3 步抽屉原有全部字段 100% 保留并双向同步，修正 `km/h` 显示精度（`toFixed(2)`）。
5. [workbench.css](../../console/workbench.css)：补充 `.ego-toggle`、`.object-ego`、`.ego-inspector` 样式并重编 `web/editor/`。

## 改前 / 改后对比截图
- 改前（左侧自车只读、时间轴为独立 `预览车速 m/s`）：[`../storyboard-per-action-20261216/after-case901-per-action.png`](../storyboard-per-action-20261216/after-case901-per-action.png)
- 改后（选中自车 → 顶栏/左侧/画布/时间轴联动高亮 + 右侧自车属性栏）：[`01-ego-inspector-selected.png`](./01-ego-inspector-selected.png)
- 改后（右侧改为 `75 km/h` + `不带挂` → 顶栏、左侧、画布去挂车、时间轴全部实时同步）：[`02-ego-speed-75-synced.png`](./02-ego-speed-75-synced.png)
- 改后（打开第 3 步「配置并运行」→ 同步为 `75 km/h` + `不带挂`，原有全部字段零丢失）：[`03-case-drawer-all-fields-intact.png`](./03-case-drawer-all-fields-intact.png)

## 验证结果
- 前端生产构建：Vite 58 模块 614ms 零错误；11/11 控制台单测全部通过。
- 隔离控制台 `18297` Playwright 6 项实测全过（左侧点自车、改 75 km/h + 不带挂四端同步、第 3 步抽屉 10+ 字段核验、切回目标 #1、直接点击 SVG 自车图形、时间轴改 80 km/h 反向同步），零控制台报错。

## 回退方式
回退本提交后重编 `web/editor/` 即可；底层 `Environment` 数据协议与已保存用例零改动。

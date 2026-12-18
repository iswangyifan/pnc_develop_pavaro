# 「场景对象」大纲迁至右栏顶部常驻（方案 A，2026-12-18）

## 改前问题（修改原因）
1. **被 13 个 FMEA 模板卡片压在左栏底部**：原 `ObjectPanel` 挂在左侧 `<aside>` 底部（`#scene-object-slot`），每次切换道路/自车/领航/目标或点复制/撤销/看搭建提醒，都必须在左栏滚过一长串模板列表（改前见 [`../ego-inspector-20261217/01-ego-inspector-selected.png`](../ego-inspector-20261217/01-ego-inspector-selected.png)）。
2. **收起「场景库」时一并消失**：左栏属于低频选场景/建模板面板，用户收起左栏腾视野后，「场景对象」跟着不可见。

## 具体改动（方案 A：右栏上大纲 + 下属性）
1. [VirtualSceneWindow.tsx](../../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow.tsx)：在 `workspace` 模式下把右侧 `.virtual-scene-objects` 拆为上下两区：
   - 顶部常驻停靠区 `.scene-outliner-dock`（含 `#scene-outliner-slot` + `＋ 添加障碍物` 按钮），固定不随下方属性滚动消失；
   - 下方独立滚动检视区 `.virtual-scene-inspector-body`（展示当前选中的道路设置 / 自车属性 / 目标属性与行为事件）。
   - 非工作台模式完全保持原样；左侧 `#scene-object-slot` 保留给 `TemplatePanel`（场景库与 13 个模板库）。
2. [ObjectPanel.tsx](../../console/ObjectPanel.tsx)：
   - 改为 `useLayoutEffect` 挂载到 `#scene-outliner-slot`（消除首次挂载顺序风险）；
   - 给「道路 / 自车 / 领航车 / 目标 #N」增加角色色点标识，并新增顶部「收起 / 展开」一键折叠按钮，编辑长动作列表时可释放更多纵向空间。
3. [workbench.css](../../console/workbench.css) 与 [HelpTour.tsx](../../console/HelpTour.tsx)：补齐 `.scene-outliner-dock`、`.virtual-scene-inspector-body` 独立滚动样式及引导文案，重编 `web/editor/`。

## 改前 / 改后对比截图
- 改前（场景对象埋在左栏模板库最底部）：[`../ego-inspector-20261217/01-ego-inspector-selected.png`](../ego-inspector-20261217/01-ego-inspector-selected.png)
- 改后（默认三栏：场景对象常驻右栏顶部、色点清晰、左栏纯留场景库与模板库）：[`01-right-outliner-default.png`](./01-right-outliner-default.png)
- 改后（收起左侧场景库：画布视野大幅扩大，右栏顶部对象大纲仍全程可见且点「自车」下方即刻编辑）：[`02-left-collapsed-ego-selected.png`](./02-left-collapsed-ego-selected.png)
- 改后（一键收起大纲列表，为下方长动作编辑腾出完整右栏高度）：[`03-outliner-collapsed-more-space.png`](./03-outliner-collapsed-more-space.png)

## 验证结果
- 前端构建：Vite 59 模块 755ms 零错误；11/11 控制台单测全部通过。
- Playwright 真实 Chrome 5 项 E2E 全过（大纲迁出左栏、收起左栏大纲仍常驻可点、道路/自车/目标瞬时切换、下方滚动 400px 时大纲严格固定在 `y=184.0`、大纲收起/展开正常），零控制台报错。

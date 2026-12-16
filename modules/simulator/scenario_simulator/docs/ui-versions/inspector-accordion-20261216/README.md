# 右侧属性与行为对称可折叠区 + 旧草稿修订自动淘汰（2026-12-16）

## 对应提交
- `4b5729d2`：`fix(scenario_simulator): 载入已保存完整用例时自动淘汰旧修订本地草稿`
- `d388abe2`：`feat(scenario_simulator): 右侧面板目标属性与行为事件改为对称可折叠区`

## 修改原因（改前问题）
1. **右侧属性与行为面板不对称且过长**：选中车辆时「目标属性」和「行为事件」都没有折叠框，直接上下平铺占满整栏；选中时间轴单段动作时仅「目标属性」有折叠框、「行为事件」不可折叠，操作习惯不一致（见 [`00-before-unfolded.png`](./00-before-unfolded.png)）。
2. **旧本地草稿覆盖服务端已保存完整用例**：当服务端导入或更新了带 `revision > 0` 的已保存完整用例（如 `#913` 含 `60 km/h + 领航车`）时，浏览器 `localStorage` 里遗留的低修订回退草稿（`0 km/h`）仍会优先覆盖，导致预览车速与运行环境错位。

## 具体改动
1. [VirtualSceneWindow.tsx](../../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow.tsx)（仅作用于工作台 `enableTriggers` 模式）：
   - 将右侧栏「目标属性」与「行为事件」统一封装为对称的 `<details className="sb-accordion">` 可折叠卡片，各自附带右侧摘要角标（位置坐标、动作段数或当前段号）；
   - 选中车辆时默认双展开、支持各自独立收起/展开；选中单段动作时默认收起属性、展开行为，同样支持双方自由折叠/展开。
2. [timeline.css](../../console/timeline.css) 与 [HelpTour.tsx](../../console/HelpTour.tsx)：统一折叠卡片边框/标题栏/旋转箭头样式并同步更新引导说明。
3. [CaseExecution.tsx](../../console/CaseExecution.tsx)：载入 `/api/case-packages` 时，若本地缓存草稿修订号低于服务端已保存完整用例修订号，自动淘汰旧草稿并生效已保存用例。

## 改前 / 改后对比截图
- 改前（基线 18190，右侧「目标属性」与「行为事件」无折叠框平铺）：[`00-before-unfolded.png`](./00-before-unfolded.png)
- 改后（整车选中态收起「目标属性」）：[`01-object-props-collapsed.png`](./01-object-props-collapsed.png)
- 改后（双折叠收起态）：[`02-both-collapsed.png`](./02-both-collapsed.png)
- 改后（点击时间轴单段动作：自动收起属性、聚焦展开单段行为）：[`03-clip-focused.png`](./03-clip-focused.png)

## 验证结果
- 10/10 控制台单测通过；Vite 55 模块生产构建零错误。
- Playwright 6 态交互实测全部通过；模拟旧 `0 km/h` 本地草稿刷新 `#913` 后自动恢复 `60.0 km/h + 领航车`。

## 回退方式
回退至 `3f7adbdc`（分别还原 `CaseExecution.tsx`、`VirtualSceneWindow.tsx`、`timeline.css`、`HelpTour.tsx`）后重编 `web/editor/`。

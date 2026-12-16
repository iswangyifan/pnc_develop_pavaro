# 场景执行可信度专项修复（`credibility-fixes-20261216`）

- 对应分支：`test/antigravity-sandbox-20261215`（隔离开发分支）
- 对应 Tag：`pnc-console-credibility-fixes-20261216`
- 协作模式：双 Agent 协作（Antigravity 主 Agent 问题定位与独立验收 + Codex `kimi-k3.1-pro` 定点修复与跨模块测试）

## 1. 修复的 5 项关键问题

- **P1-01（真实事件触发）**：`lead-actions.mjs` 明确区分 `preview` / `runtime` 模式，真实运行由 `case-manager.mjs` 强制监听真实 `state.scene_event`（严禁回退预估时间），收到真实事件后才开始计延时；运行结束仍未触发的动作逐条写入 `events.jsonl`（`lead_action_untriggered`）并在 `scene_check.untriggered_lead_actions` 汇总。
- **P1-02（运行核对计算统一）**：删除 `comparisonData.ts` 旧 `leadGap()`，统一复用 `buildLeadPreview()`、`sampleLeadPreview()`、`storyboardEventTimes()` 与 `buildStoryboard()`，彻底修复 S04/S05 领航核对纵距 `NaN` 与横向恒 `0 m` 问题。
- **P1-03（失效依赖防崩与修复）**：新增 `findInvalidLeadActionDependencies()` 与 `allowUnresolved: true` 宽容预览；删除被领航动作引用的目标后画布与时间轴零崩溃，`ObjectPanel` 给出中文告警，`SceneSetup` 支持失效高亮与一键移除，`validateCase` 在保存/运行入口拦截失效依赖。
- **P1-04（自车后轴纵距同口径）**：新增 `egoRearAxleLongitudinalGap()`，预览、真实运行（从 `effective-config.json` 的 `truck.tractor_config` 读取后轴偏移）与回放核对全部统一采用自车后轴纵距口径，并在 UI 显式标注「自车后轴纵距」。
- **P2-01（模板错参阻断误运行）**：新增 `run-blockers.mjs`，模板参数校验未通过期间同步禁用试运行、保存用例、独立运行、入队、快速运行与快速批跑，并展示明确未生效提示；修正或恢复默认后自动解禁。

## 2. 真实页面截图

- P2-01 模板错参阻断试运行与顶部未生效提示：`01-p2-01-invalid-param-blocked.png`
- P1-03 删除被领航引用的目标后零崩溃与中文搭建提醒：`02-p1-03-missing-dep-no-crash.png`

## 3. 独立验收结果

- **红线核查**：`modules/planning/`、`control/`、`safety/`、`safety_monitor/`、`safety_guardian/` **0 字节修改**。
- **前端构建**：`node modules/simulator/scenario_simulator/console/build.mjs` — 55 模块，零错误。
- **单元测试（7/7 全部通过，含 5 项跨模块联动回归）**：
  - `lead-actions`：真实 `scene_event` 空列表不误触发、延时计算、后轴纵距 50.0 m（不按 47.5 m 误触发）、失效依赖容错、未触发留证。
  - `runComparison`：S04/S05 第 10 秒纵距有限值且横向 `3.75 m`，与编辑器完全一致。
  - `fmea-templates`、`event-editing`、`recording-status`、`trial`、`trigger-preview`（22/22）全部通过。
- **隔离端口 `18294` Chrome 实测**：P2-01 错参阻断与解禁、P1-03 删除目标零崩溃与中文告警均通过，Console Error = 0，Page Error = 0。

## 4. 已知限制

- 隔离 worktree 尚未执行原生 X86 C++ 编译与真实 PNC 闭环运行（含真实 `scene_event` 触发与 ebag 核对），不宣称真机闭环已验收通过。

## 5. 回退方式

```bash
git checkout 2be165c2 -- modules/simulator/scenario_simulator/console modules/simulator/scenario_simulator/web/editor modules/simulator/scenario_simulator/docs/ui-versions
```

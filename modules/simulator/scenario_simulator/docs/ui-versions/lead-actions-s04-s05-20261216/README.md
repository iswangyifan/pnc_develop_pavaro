# 领航车完整行为编排与 S04/S05 FMEA 模板（`lead-actions-s04-s05-20261216`）

- 对应分支：`test/antigravity-sandbox-20261215`（隔离开发分支）
- 对应 Tag：`pnc-console-lead-actions-s04-s05-20261216`
- 协作模式：双 Agent 协作（Antigravity 主 Agent 引擎摸底、架构规划与独立验收；Codex `kimi-k3.1-pro` 开发与自测）

## 1. 修改前存在的问题

- 领航车编排仅支持定时调速（`{ at, speed_kph }`），不支持指定加速度加减速、紧急制动、左右变道/折返取消，也不支持按与自车间距或目标事件后触发。
- 真实 FMEA 首批 26 条用例中占比最高的 `S04`（编队领航换道与间隙变化，4 条）和 `S05`（领航换道叠加侧后车汇入，1 条）尚未模板化。

## 2. 具体修改了哪些功能

- **仿真引擎与控制协议（零修改 Planning/Control/Safety 算法）**：
  - `modules/common/proto/simulator/sim_control.proto`：`SimCommand` 新增可选字段 `accel = 9`（`<= 0` 沿用默认 `2.0 / 3.0 m/s²`）。
  - `world/agent.h`、`world/agent_manager.h/.cc`、`sim_console.cc`：领航车按指定加/减速度上限积分并在到达目标速度时单步吸附，普通 IDM 障碍物行为不变；左右变道与转向灯复用引擎现有 `CHANGE_OBSTACLE_LANE`。
- **统一领航动作与控制网关**：
  - 新增 `console/lead-actions.mjs`、`console/scene-event-times.mjs`，升级 `console/case-manager.mjs` 支持 `speed` / `emergency_brake` / `lane_change` 与 `time` / `ego_gap` / `after_object_event` 触发，100% 兼容旧 `{ at, speed_kph }` 格式。
- **前端编排、画布/时间轴实时预览与 FMEA 模板**：
  - 升级 `SceneSetup.tsx`、`WorkbenchScene.tsx`、`SceneTimeline.tsx`：支持多类型领航动作编排、50 ms 加减速曲线估算与 3.5 s 变道横向平滑过渡（含中途折返）、底部领航行为轨分段展示。
  - 扩充 `fmeaTemplates.ts` 至 **13 个模板**：新增 `platoon_lead_lane_change`（`S04`，含空间充足 / 空间不足后恢复 / 后车快速接近 / 变道取消折返后恢复 4 模式）与 `platoon_lane_change_merge`（`S05`，领航换道 + 侧后车汇入）。

## 3. 收益

- 首批 26 条真实 FMEA 合成闭环用例的场景模板覆盖率由 **11/26（42.3%）** 提升至 **16/26（61.5%）**；
- 全表 78 条仿真用例的严格全匹配覆盖率由 **48/78（61.5%）** 提升至 **55/78（70.5%）**。

## 4. 真实页面截图

- 13 个模板（S04 / S05 置顶带 FMEA 徽标）：`01-template-library-13.png`
- S04 编队领航换道与间隙变化（时间轴领航左变道 + 邻道前后车）：`02-s04-lead-lane-change.png`
- S05 领航换道叠加侧后车汇入（侧后 `-18 m / 3.5 m` 汇入轨迹 + 领航左变道）：`03-s05-lane-change-merge.png`
- 编队领航车与行为编排对话框（支持调速/急刹/左右变道与三种触发方式）：`04-lead-action-dialog.png`

## 5. 独立验收结果

- **红线核查**：`modules/planning/`、`control/`、`safety/`、`safety_monitor/`、`safety_guardian/` 均 **0 字节修改**。
- **前端构建**：`node modules/simulator/scenario_simulator/console/build.mjs` — 54 模块，零错误。
- **单元测试（7/7 全部通过）**：`fmea-templates`（13 模板 / 26 组生成 + S03–S10 专项 + `#913/#914`）、`lead-actions`、`event-editing`、`recording-status`、`runComparison`、`trial`、`trigger-preview`（22/22）。
- **隔离端口 `18290` Chrome 实测**：13 模板、S04（含取消折返模式）、S05、领航行为编排弹窗全部零告警、Console Error = 0、Page Error = 0，无残留进程。

## 6. 已知限制

- 隔离 worktree 尚未编译 X86 原生 C++ 产物，因此 C++ 改动已完成静态代码审核与 proto 校验，但**尚未执行原生 C++ 编译与真实 PNC 闭环运行验证**。

## 7. 回退方式

```bash
git checkout a2fdb291 -- modules/common/proto/simulator/sim_control.proto modules/simulator/scenario_simulator
```

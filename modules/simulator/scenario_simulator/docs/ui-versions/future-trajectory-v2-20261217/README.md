# 未来轨迹可视化升级（方式 2+3 主画布合体 + 方式 4 辅助时空双图）

- **日期**：2026-12-17
- **分支**：`test/antigravity-sandbox-20261215`
- **建议标签**：`pnc-console-future-trajectory-v2-20261217`

## 1. 修改前问题
- 原预览画布仅支持「自车相对视角」：当目标车比自车慢（如 `#913` 自车 `60 km/h`、目标 `#1` `50 km/h` 切入）时，粗橙色轨迹从车尾向左弯向自车，与朝右的车头方向冲突，第一眼易误判为倒车切入。
- 静态画面下难以同时一眼看清“两车各自前进路径、关键事件转折点及对应时刻纵距”，缺少悬停时间同步探针与定量时空曲线。

## 2. 本次具体改动
1. **纯计算层**（`console/future-trajectory.mjs` + `future-trajectory.test.mjs`）：
   - `sampleGroundFuture`：以当前 `timeSec` 自车为局部地面原点，生成自车与目标车均沿真实行驶方向前进的世界系轨迹与航向。
   - `extractTrajectoryMilestones`：从故事板提取未来事件转折点（自动跳过 `dt < 0.35s` 避免遮挡当前车身、自动按加减速达标时刻定位并双层错层），输出节点与对应自车纵距。
   - `sampleSyncSnapshot`：任意时刻 `t` 的双视角同步位姿与阶段读数。
   - `buildSpatioTemporalSeries`：全时段纵向间距 `Δx(t)`、横向位置 `y(t)`、切入窗口与最小纵距采样。
2. **主画布方式 2+3 合体**（`console/WorkbenchScene.tsx`、`console/SceneTimeline.tsx`、`console/workbench.css`、`console/timeline.css`）：
   - 默认启用 **地面前进视角**，支持一键切换 **自车相对视角**（`localStorage` 记忆键 `pnc-preview-traj-view`）。
   - 地面前进视角下渲染自车蓝色/目标车对应色半透明扫描走廊、向右动态流光（支持 `prefers-reduced-motion`）、关键事件节点旗标（点击跳转时刻）与末端同步幽灵框。
   - 时间轴、主画布与时空双图共享 **悬停时间同步光标**：悬停任意时刻，主画布即时点亮两车幽灵框并在路面下方拉出翠绿实时纵距标尺（同时自动柔化静态旗标防止遮挡）。
   - 切回自车相对视角时，慢车轨迹自动改虚线并附带防重叠间距与相对速度提示。
3. **辅助展开区方式 4**（`console/SpatioTemporalPanel.tsx`）：
   - 默认折叠不占高度，点击画布工具条 `时空曲线` 展开，展示 `纵向间距 Δx(t)` 与 `横向位置 y(t)` 规控双图，标注切入窗口、最小间距与车道线，支持悬停联动与点击跳转。

## 3. 验证结果
- **控制台单元测试**：11/11 全通（含新增 `future-trajectory.test.mjs` 6 组专项断言）。
- **生产构建**：`node modules/simulator/scenario_simulator/console/build.mjs` 57 模块零错误（577ms）。
- **Playwright 18297 实测**：无 JS 错误，验证 `#913` 默认 9s/12s 地面视角、点击旗标跳转 `5.05s`、悬停时间轴 `6.7s` 三区联动、点击曲线跳转 `7.94s`、切回自车相对视角及 `#914` 无切入窗口对照。

## 4. 实测截图
- `01-ground-default-9s.png`：`#913` 默认地面前进视角（9s）
- `02-ground-12s-fit.png`：`#913` 12s 适应全程（`5.1s 开始切入 31.0m` / `8.5s 切入完成 21.5m` / `11.3s 加速结束 17.5m`）
- `03-hover-sync-and-spatio.png`：`#913` 悬停 `6.7s` 方式 3 同步高亮 + 方式 4 规控时空双图展开
- `04-ego-relative-enhanced.png`：`#913` 一键切回自车相对视角（慢车虚线 + Δv 提示）
- `05-scene-914-spatio.png`：`#914` 邻道保持对照组 + 时空双图（零切入窗口、`y=3.40m` 水平保持）

## 5. 已知限制与回退方式
- 预览轨迹均为运动学快速估算，不替代真实 PNC 闭环与 ebag 留证。
- 回退方式：`git revert <commit>` 或切回标签 `pnc-console-storyboard-per-action-complete-20261216`。

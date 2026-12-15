# FMEA 高覆盖场景模板校准（`fmea-coverage-align-20261215`）

- 对应分支：`test/antigravity-sandbox-20261215`（隔离开发分支）
- 对应 Tag：`pnc-console-fmea-coverage-align-20261215`
- 协作模式：双 Agent 协作（Antigravity 主 Agent 对账原始 FMEA + 独立验收与微修；Codex `kimi-k3.1-pro` 开发与自测）

## 1. 修改前存在的问题

初版 8 个模板偏通用场景，对照真实 `Planning_FMEA_场景测试用例_1204.xlsx`（首批 26 条合成闭环用例）发现：
- `S03` 缺少「邻道保持（#914）」与「向外驶离」一键对照；
- `S06 / S07 / S08` 施工占道借道、锥桶左右绕行、对称收窄通道（3.4 / 3.0 / 2.8 m 净宽）未形成独立模板；
- `S10` 满载带挂侧后方货车小角度（3°–5°）缓慢驶离与贴近并行未覆盖；
- 数字输入框标签与输入框右侧单位重复显示。

## 2. 具体修改了哪些功能

- 升级 `adjacent_cut_in`（`S03`）：新增 `behavior_mode`（切入 / 邻道保持 / 向外驶离）三态对照，默认 `cut_in` 完整兼容 `#913`。
- 新增 `workzone_borrow`（`S06/S08`）：锥桶阵列占道 + 左可借道 / 右可绕行 / 两侧封堵三模式 + 邻道同向车（0/1/2 辆）+ 编队领航。
- 新增 `workzone_narrow_corridor`（`S07`）：左右对称渐变收窄锥桶通道（支持 3.4 / 3.0 / 2.8 m 净宽）+ 通道出口前车。
- 新增 `trailer_side_interaction`（`S10`）：满载 49 t 带挂基线 + 侧后方 12 m 货运挂车小角度（3°–5°）向外驶离或贴近并行。
- 左侧模板卡片新增 FMEA 编号徽标并将首批高频模板前置；修复数字框单位重复及数量字段误显 `m` 的问题（改为 `个` / 无单位）。

## 3. 收益

无需改动 C++ 引擎，将首批 26 条真实 FMEA 合成闭环用例的纯模板覆盖率由 **6/26（23.1%）** 提升至 **11/26（42.3%）**（额外打通 S03 全量、S06/S07/S08 全部 3 条、S10 全部 2 条）。

## 4. 真实页面截图

- 11 个模板与 FMEA 徽标前置排序：`01-template-library-fmea-tags.png`
- 施工收窄通道（`S07`）左右对称渐变收窄锥桶与出口前车：`02-workzone-narrow-corridor.png`
- 施工占道借道（`S06/S08`）锥桶占道、邻道同向车与领航车：`03-workzone-borrow.png`
- 邻车侧向贴近/驶离（`S10`）49 t 带挂与侧后方货车 4° 向外驶离：`04-trailer-side-interaction.png`

## 5. 独立测试结果

- **前端构建**：`node modules/simulator/scenario_simulator/console/build.mjs` — 53 个模块，零错误。
- **单元测试（6/6 全部通过）**：`fmea-templates.test.mjs`（22 组生成 + S03/S06/S07/S08/S10 专项 + `#913/#914`）、`event-editing`、`recording-status`、`runComparison`、`trial`、`trigger-preview`（22/22）。
- **隔离端口 `18290` Chrome 实测**：11 模板展示、S03 三态切换、S07、S06/S08、S10 全部零告警、Console Error = 0、Page Error = 0。

## 6. 已知限制

- 当前隔离工作区未编译 X86 原生 C++ 产物，涉及真实 PNC 容器的 7 个集成测试本轮未运行，不宣称真实闭环或新录包验收。
- `S04 / S05`（领航车换道与间隙变化，5 条首批用例）将在下一任务 `TASK-02` 中结合领航车行为编排打通。

## 7. 回退方式

```bash
git checkout 0294c1a7 -- modules/simulator/scenario_simulator/console modules/simulator/scenario_simulator/web/editor modules/simulator/scenario_simulator/docs/ui-versions
```

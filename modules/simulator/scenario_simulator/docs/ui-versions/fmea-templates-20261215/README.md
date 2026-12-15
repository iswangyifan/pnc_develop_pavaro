# FMEA 场景模板库（`fmea-templates-20261215`）

- 对应分支：`test/antigravity-sandbox-20261215`（隔离开发分支）
- 对应 Tag：`pnc-console-fmea-templates-20261215`
- 协作模式：双 Agent 协作（Antigravity 主 Agent 规划与独立验收 + Codex `kimi-k3.1-pro` 开发与自测）

## 1. 修改前存在的问题

新建 FMEA 测试场景只能从空白场景或已有场景手工修改底层坐标偏移、事件类型、触发器与依赖链，且道路与编队领航车参数分散在不同弹窗/抽屉中，新测试工程师上手慢、易漏配领航车或坐标越界。

## 2. 为什么要这样修改

在不破坏现有三栏布局和全部高级事件编辑能力的前提下，将高频 FMEA 工况沉淀为参数化场景模板，直接生成标准 `{ scene, environment }` 草稿并回灌现有 `externalLibrary` 与 `CaseExecution` 环境草稿，让测试工程师按业务语义（`km/h`、`m`、`s`）填参即可即时联动查看画布、未来占用、时间轴和搭建提醒。

## 3. 具体修改了哪些功能

- 新增 `console/fmeaTemplates.ts`：定义 8 个基于引擎已验证能力的 FMEA 场景模板（编队跟车、邻车切入、前车急减速、前车切出、静止障碍物、行人横穿、匝道汇入、多车交互）、参数校验与标准草稿生成器。
- 新增 `console/TemplatePanel.tsx` 与 `console/templates.css`：在左侧分层组织「新建场景（空白场景 / 复制当前）」与「模板库（8 个 FMEA 模板 + 统一工程 SVG 图标）」，支持核心业务参数默认展示、高级技术参数折叠、参数修改即时联动、人工改动自动保护退出模板会话。
- 最小化接入 `console/main.tsx`、`console/CaseExecution.tsx`、`console/WorkbenchScene.tsx` 并重新构建 `web/editor/`；零侵入 `safety_guardian` 共享源码与 C++ 引擎。
- 新增专项单元测试 `console/fmea-templates.test.mjs`。

## 4. 修改后带来的收益

- 典型 FMEA 场景（如 `PLNTC-09-011-02` 编队间隙邻车切入）可一键创建，修改 8 个核心业务参数即实时同步更新画布、领航车、未来占用残影、时间轴片段与事件卡片。
- 生成结果为标准场景草稿，无缝衔接高级事件编辑器、独立 PNC 试运行、正式用例运行与 ebag 录制。

## 5. 真实页面截图

- 左侧新建场景入口与 8 个 FMEA 模板库：`01-template-library.png`
- 点击「邻车切入」后画布、领航车、未来占用与时间轴实时联动：`02-adjacent-cut-in-live.png`
- 实时修改切入时机（3.5 s）与切入后速度（70 km/h）并展开高级参数：`03-param-updated-and-advanced.png`

## 6. 测试结果（主 Agent 独立复跑）

- **前端构建**：`node modules/simulator/scenario_simulator/console/build.mjs` — 53 个模块，零错误。
- **单元测试（无需真实 PNC，6/6 文件全部通过）**：
  - `fmea-templates.test.mjs`：16 组模板默认/自定义生成、`#913` 专项零告警、pb.txt 往返与非法参数防御全部通过。
  - `event-editing.test.mjs`、`recording-status.test.mjs`、`runComparison.test.mjs`、`trial.test.mjs`、`trigger-preview.test.mjs`（22/22）全部通过。
- **隔离端口真实浏览器交互验证（`18290` + headless Chrome）**：
  - 验证 8 个模板渲染与可点击、点击「邻车切入」零告警并实时联动画布与时间轴、实时改参生效、展开高级参数、复制当前、空白场景、切换「行人横穿」均通过，Console Error = 0，Page Error = 0。
  - 验证完毕后 `18290` 无残留进程，`18190` 原服务未受影响。

## 7. 已知限制

- 当前隔离工作区未编译 X86 原生 C++ 产物，因此涉及真实 PNC 容器的 7 个集成测试（`runtime`、`batch`、`case-execution`、`case-queue`、`case-queue-lifecycle`、`case-lifecycle`、`case-ebag`）本轮未运行；本版本说明不宣称完成真实闭环或新录包验收。
- 匝道模板绑定固定 OSM 几何，参数校验要求汇入开始点位于 `x=480–500 m`、结束点位于 `x=630–670 m`。

## 8. 回退方式

```bash
git checkout 15c28861 -- modules/simulator/scenario_simulator/console modules/simulator/scenario_simulator/web/editor modules/simulator/scenario_simulator/docs/ui-versions
```

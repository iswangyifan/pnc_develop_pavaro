# 第 3 步「配置并运行」原地微调不跳出 + 默认收窄 520px 与拖拽缩放（2026-12-18）

## 改前问题（修改原因）
1. **核对时点击卡片立即关闭抽屉**：上一版（`bb40fc35`）点击 4 张核对卡的 `去修改 →` 会直接关掉「配置并运行」退回第 2 步，改完再核对又得重新点开「配置并运行」，多处微调时来回跳转繁琐。
2. **抽屉在宽屏下过宽且不可调宽**：原 `.scenario-workbench.case-open` 采用 `46%` 宽度，在 1920px 宽屏下宽达 `883px`，右侧过宽而左侧画布被压缩。

## 具体改动
1. **核对卡片原地展开微调**（[CaseExecution.tsx](../../console/CaseExecution.tsx)、[case-execution.css](../../console/case-execution.css)）：
   - 点击 **道路** / **自车** 卡片：**不关闭第 3 步抽屉**，直接在 4 张核对卡下方原地展开复用组件 `<RoadInspector />` / `<EgoInspector />`，改完实时同步核对卡与左侧画布，可继续核对下一项或直接点「运行当前编辑稿」。
   - 点击 **领航车** 卡片：直接在第 3 步上方打开 `<LeaderSetup />` 弹窗，保存后仍留在第 3 步。
   - 点击 **障碍物** 卡片：先原地展开各目标出生点与动作链摘要供快速核对，仅在用户主动点「返回画布编排动作 →」时才退回第 2 步。
2. **默认收窄至 `520px` + 左缘拖拽缩放**（[main.tsx](../../console/main.tsx)、[workbench.css](../../console/workbench.css)、[case-execution.css](../../console/case-execution.css)）：
   - 默认宽度由 `46%` 调整为 `520px`（1920px 屏下左侧画布扩至 `1400px`）；
   - 抽屉左缘新增 `col-resize` 拖拽手柄，支持 `380px – min(920px, 72vw)` 自由缩放并持久化到 `localStorage`（`pnc-case-drawer-width`），**双击手柄一键恢复默认 `520px`**；窄于 `480px` 时 4 张核对卡通过容器查询自动单列排布。

## 改前 / 改后对比截图
- 改前（宽抽屉 + 点击核对卡跳出）：[`../step3-delivery-slim-20261218/01-step3-slim-delivery.png`](../step3-delivery-slim-20261218/01-step3-slim-delivery.png)
- 改后（1920×1080 下默认 `520px` 紧凑抽屉，左侧 `1400px` 全景画布）：[`01-default-520px-1920.png`](./01-default-520px-1920.png)
- 改后（原地展开「道路设置」微调，不关闭抽屉）：[`02-inline-road-edit.png`](./02-inline-road-edit.png)
- 改后（原地切换「自车属性」微调，左侧画布同步联动）：[`03-inline-ego-edit.png`](./03-inline-ego-edit.png)

## 验证结果
- 前端构建：Vite 59 模块 624ms 零错误；11/11 控制台单测全过。
- Playwright 1920×1080 6 项 E2E 全过：默认宽 `520.0px` → 道路原地改限速 70 → 自车原地改初速 75 → 领航车弹窗叠加打开 → 左缘拖拽至 `680.0px` 并双击复原 `520.0px` → 障碍物原地概览与显式跳转，零控制台报错。

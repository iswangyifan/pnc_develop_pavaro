# 运行记录页布局对齐与 4 态交付卡紧凑化（2026-12-16）

## 对应提交
- 代码提交：`3f7adbdc`（`fix(scenario_simulator): 运行记录页批量队列居中对齐与4态卡片紧凑1x4布局`）

## 修改原因（改前问题）
1. **批量队列历史上下不对齐**：`.run-queue-history` 的 `margin: 0 0 14px` 覆盖了 `.run-center > *` 的 `margin-inline: auto`，导致 1920px 宽屏下批量队列折叠条左偏，与下方主面板左右不齐；展开后内部嵌套 `.queue-history` 还出现双重边框。
2. **4 个交付状态卡片过大**：`.run-delivery-summary` 原为 2×2 大块卡片，纵向占高过高，挤占了下方日志/回放/核对内容的首屏视野（改前样式见 [`../delivery-ux-20261216/04-run-center-four-states.png`](../delivery-ux-20261216/04-run-center-four-states.png)）。

## 具体改动
- [run-center.css](../../console/run-center.css)：
  - 将 `.run-queue-history` 改为 `margin: 0 auto 14px`、圆角统一 `10px`，并提高 `.run-center .run-queue-history .queue-history` 选择器权重去掉展开后的双重边框；
  - 将 `.run-delivery-summary` 由 2×2 大卡片改为紧凑 **1×4 单行横排**（中屏自动 2×2、窄屏 1 列），收紧内边距与字号（`7px 10px`、`12px/11px`），高度收敛至 `68px–99px`。
- 同步重编前端包 `web/editor/`。

## 改前 / 改后对比截图
- 改前（2×2 大卡片状态）：[`../delivery-ux-20261216/04-run-center-four-states.png`](../delivery-ux-20261216/04-run-center-four-states.png)
- 改后（1920px 宽屏折叠态：标题栏 / 批量队列 / 主面板精确同宽左对齐 + 1×4 紧凑状态卡）：[`01-case-runs-collapsed-1920.png`](./01-case-runs-collapsed-1920.png)
- 改后（1920px 宽屏展开态：4 条历史队列无双重边框 + 已完成任务 1×4 紧凑卡片）：[`02-case-runs-queue-expanded-1920.png`](./02-case-runs-queue-expanded-1920.png)

## 验证结果
- 10/10 控制台单测通过；Vite 55 模块生产构建零错误。
- 1920×1080 实测测量：标题栏、批量队列折叠条与主面板同为 `x=300, width=1320, right=1620`。

## 回退方式
`git checkout 584d33e0 -- modules/simulator/scenario_simulator/console/run-center.css` 后执行 `node modules/simulator/scenario_simulator/console/build.mjs`。

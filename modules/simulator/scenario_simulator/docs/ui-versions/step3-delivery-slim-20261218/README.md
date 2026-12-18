# 第 3 步「配置并运行」瘦身重构为纯运行与交付（2026-12-18）

## 改前问题（修改原因）
前两轮已将「道路设置」和「自车属性」前置到第 2 步右侧栏并统一「领航车」入口，但第 3 步 [CaseExecution.tsx](../../console/CaseExecution.tsx) 仍保留了 11 个与第 2 步重复的道路/自车/领航表单项，把真正属于第 3 步的「来源用例 ID」「Control / Safety / Safety Monitor 开关」埋在折叠区里（改前见 [`../road-inspector-20261217/03-road-step3-synced.png`](../road-inspector-20261217/03-road-step3-synced.png)）。

## 具体改动
1. [CaseExecution.tsx](../../console/CaseExecution.tsx) 与 [case-execution.css](../../console/case-execution.css)：
   - **顶部「本次运行的场景核对」4 张只读摘要卡**：汇总展示道路（类型/车道/车宽/长度/限速）、自车（初速/车道/带挂与质量/控制模型）、领航车（纵距/初速/动作数）、障碍物（目标数/动作总段数），点击任意卡片的 `去修改 →` 自动关闭抽屉并跳回第 2 步对应面板。
   - **「运行与交付设置」主区**：去除全部重复的道路/自车/领航输入框，将 **运行时长、来源用例 ID 与参数核对确认、录制 ebag 卡片、`control / safety / safety_monitor` 模块开关及冷启动/算法快照标签** 直接平铺在首屏。
   - **完整保留既有复用能力**：`场景备注与模型说明`、`保存用例快照`、`运行当前编辑稿` 以及 `已保存用例、导入导出与批量运行队列` 全部原样保留。
2. [main.tsx](../../console/main.tsx)：接入 `onJumpToScene` 回调，支持从第 3 步一键跳回 `道路设置`、`自车属性`、`领航车编排弹窗` 与 `目标属性`。
3. 同步重编 `web/editor/`。

## 改前 / 改后对比截图
- 改前（第 3 步与第 2 步重复铺 11 个道路/自车/领航输入框）：[`../road-inspector-20261217/03-road-step3-synced.png`](../road-inspector-20261217/03-road-step3-synced.png)
- 改后（纯运行与交付首屏：4 张可跳转核对卡 + 时长/来源 ID/录包/模块开关一目了然）：[`01-step3-slim-delivery.png`](./01-step3-slim-delivery.png)
- 改后（展开底部「已保存用例、导入导出与批量运行队列」，既有能力 100% 保留）：[`02-step3-saved-and-batch.png`](./02-step3-saved-and-batch.png)

## 验证结果
- 前端构建：Vite 59 模块 890ms 零错误；11/11 控制台单测全过。
- Playwright 真实 Chrome 5 项 E2E 全过（第 3 步零重复表单、4 张核对卡及主配置完整可见、已保存用例与批跑队列完好、点击「道路 / 自车 / 领航车」核对卡分别直达 `RoadInspector` / `EgoInspector` / `LeaderSetup` 弹窗），零控制台报错。

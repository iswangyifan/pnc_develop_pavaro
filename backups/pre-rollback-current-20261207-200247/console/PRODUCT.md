# 合成闭环控制台
<!-- impeccable:product-schema 1 -->

## Platform
web

## Users
PNC 仿真开发与测试工程师。

## Product Purpose
在合成闭环中编辑场景库、运行选定场景、查看车辆与规划状态。

## Capabilities and Constraints
沿用现有 8090 运行控制能力；复用 SG 虚拟场景库编辑器的完整字段和多动作编辑能力。
采用用户指定的 SG 回放页视觉风格。场景编辑预览与真实闭环分开显示。
不修改 SG 场景库与回放行为，不改变 Planning 算法。
支持按当前整库快照在服务端顺序执行 case、自动复位、展示进度与停止；刷新页面不影响任务。
执行完成不代表算法 PASS；本次不含自动评价、逐例录制和服务重启后的任务恢复。

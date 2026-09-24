# Lateral Escape Helpers

本目录提供横向轨迹搜索、道路和车道约束、动力学检查、挂车检查以及轨迹点生成。

这些模块是 `TrajectorySearchTask` 的内部算法，不拥有独立动作选择权，也不生成动作候选。选型与降级见
[设计文档-SafetyGuardian-Active.md](../../../../docs/safety_guardian/设计文档-SafetyGuardian-Active.md) §4。
进退避让状态机见 [设计文档-SafetyGuardian-状态机.md](../../../../docs/safety_guardian/设计文档-SafetyGuardian-状态机.md)。
跟踪控制器在 `tasks/action/control/`。

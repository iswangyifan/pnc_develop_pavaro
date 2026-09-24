# Response Planning

`ResponseActionTask` 包含：

```text
SearchSpaceTask
TrajectorySearchTask
TrajectoryTrackingTask
```

`ActionWorkspace` 只持有 `TrajectorySearchSpace` 和 `SelectedTrajectory`。轨迹生成和约束评价由 `TrajectorySearchTask` 统一完成，不存在独立候选仲裁链。`lateral_escape/` 是 Search 的内部算法；`control/` 是 Tracking 的内部算法（Stanley / 跟踪 Task），不拥有选择权。

横向避让进退见 [设计文档-SafetyGuardian-状态机.md](../../../docs/safety_guardian/设计文档-SafetyGuardian-状态机.md)。

详细设计：[设计文档-SafetyGuardian-Active.md](../../../docs/safety_guardian/设计文档-SafetyGuardian-Active.md)（SearchSpace §3，Search §4，Tracking §5）。

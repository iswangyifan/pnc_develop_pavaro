# Response Planning

`ResponseActionTask` 包含：

```text
SearchSpaceTask
TrajectorySearchTask
TrajectoryTrackingTask
```

`ActionWorkspace` 只持有 `TrajectorySearchSpace` 和 `SelectedTrajectory`。轨迹生成和约束评价由 `TrajectorySearchTask` 统一完成，不存在独立候选仲裁链。`lateral_escape/` 是 Search 的内部算法；`control/` 是 Tracking 的内部算法（Stanley / 跟踪 Task），不拥有选择权。

横向避让进退见 [TrajectorySearchTask状态机.md](../../docs/TrajectorySearchTask状态机.md)。

算法（SEARCH/HOLD/BRAKE 做什么）见 [TrajectorySearchTask算法.md](../../docs/TrajectorySearchTask算法.md)。

`SearchSpaceTask` 只算横向自由 `l`，算法见 [SearchSpaceTask算法.md](../../docs/SearchSpaceTask算法.md)。Tracking 在 `control/`（Stanley / 跟踪 Task），没有单独 Tracking 设计文档。

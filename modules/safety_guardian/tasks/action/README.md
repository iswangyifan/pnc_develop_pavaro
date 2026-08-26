# Response Planning

`ResponseActionTask` 包含：

```text
SearchSpaceTask
TrajectorySearchTask
TrajectoryTrackingTask
```

`ActionWorkspace` 只持有 `TrajectorySearchSpace` 和 `SelectedTrajectory`。轨迹生成和约束评价由 `TrajectorySearchTask` 统一完成，不存在独立候选仲裁链。

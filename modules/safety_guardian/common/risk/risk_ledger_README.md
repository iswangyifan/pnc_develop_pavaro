# common/risk

风险账本与风险证据数据结构。

`RiskLedger` 是纯数据容器，保存本帧各 Risk Detector 产生的
`RiskEvidence`。主风险排序由 `common/risk/risk_ordering` 统一定义，
风险响应由 `SearchSpaceTask` 和 `TrajectorySearchTask` 完成。

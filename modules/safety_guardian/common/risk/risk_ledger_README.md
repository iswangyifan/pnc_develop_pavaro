# common/risk

风险账本与风险证据数据结构。

`RiskEvidence` 合同是 `type` + `details` variant + `SuggestedAction`（禁轴合票，可选偏移/减速只读 primary）。
`RiskLedger` 是纯数据容器，保存本帧各 Risk Detector 产生的证据。
主风险排序由 `common/risk/risk_ordering` 统一定义，
风险响应由 `SearchSpaceTask` 和 `TrajectorySearchTask` 完成。

# common/risk

风险账本与风险证据数据结构。

`RiskEvidence` 合同是 `type` + `details` variant + `SuggestedAction`（禁轴合票，可选偏移/减速只读 primary）。
`RiskLedger` 是纯数据容器，保存本帧各 Risk Detector 产生的证据。
主风险排序由 `common/risk/risk_ordering` 统一定义，
风险响应由 `SearchSpaceTask` 和 `TrajectorySearchTask` 完成。

障碍物已有有效碰撞且 `collision_info.contact_region` 为 `REAR`、
`REAR_LEFT` 或 `REAR_RIGHT` 时，对应风险最高为 WARNING。候选目标排序前
限制等级，观察员确认升级后再次限制，并清除干预建议。判断仅使用已有
碰撞接触区域，不使用目标中心位置或 ROI。该目标不能参与制动选择、侧向
挤压分离制动或旧的前向停车保持；只剩后方碰撞告警时解除旧避让路径，
避免路径失败再次触发制动。同帧其他目标的前向/侧向风险正常处理。

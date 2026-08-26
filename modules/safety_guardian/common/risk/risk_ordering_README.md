# common/risk/risk_ordering

风险度量与排序模块。

这里放“某个 RiskEvidence 应该用哪个数值代表风险强弱”的逻辑。
例如 COLLISION 用 geometry clearance，PLATOON 用 longitudinal gap。

`RiskLedger::HighestSeverityEvidence()`、`SearchSpaceTask` 和轨迹搜索
共用这里的排序语义。

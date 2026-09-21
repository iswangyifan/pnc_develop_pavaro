# common/risk/risk_ordering

风险度量与排序模块。

这里放“某个 RiskEvidence 应该用哪个数值代表风险强弱”的逻辑。
障碍碰撞用 TTC / 纵向距离，侧向接近用横向 TTC / 间隙，规划/动力学用 metric_value。

`RiskLedger::HighestSeverityEvidence()`、`SearchSpaceTask` 和轨迹搜索
共用这里的排序语义：severity → RiskType 优先级 → TTC/间隙 → confidence。

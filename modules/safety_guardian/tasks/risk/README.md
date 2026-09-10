# risk

B 负责人区域：风险识别与语义。

详细设计：[设计文档-SafetyGuardian-Risk.md](../../../docs/safety_guardian/设计文档-SafetyGuardian-Risk.md)

## 可以自由修改

- risk ledger / evidence aggregation data structure
- risk metrics
- risk classifier
- source-specific ordering
- evaluator 内的风险证据生成
- WARNING / IMMINENT / CRITICAL 语义

## 对外产物

- RiskEvidence
- RiskLedger：所有识别到的风险逐条写入，不在 Task 内做“只保留最严重一条”的裁剪
- 静态 OCC / 静态 prediction 障碍物：共用 `QueryStaticPredictionPathCollision`（horizon AABB → 1s coarse envelope → sample refine）
- 风险等级
- 风险排序 metric（供 SearchSpace / 响应选择使用）
- 风险 reason

## 不负责

- 不实现 polygon distance。
- 不决定最终动作输出。
- 不做可视化渲染。

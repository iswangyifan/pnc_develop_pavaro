# tasks/builders/processing

构建阶段的 Prediction obstacle 和 OCC 统一处理。总览见
[设计文档-SafetyGuardian-Context.md](../../../../docs/safety_guardian/设计文档-SafetyGuardian-Context.md)。

## 当前职责

- 保留 Prediction obstacle 和 `/perception/em/occ_polygons` 原始输入。
- 过滤尺寸无效的 Prediction obstacle，写入
  `WorldModel::processed_prediction_obstacles`，并在目标上标记 `is_static`。
- 对有效 Prediction obstacle 做富化：相对运动学、路径 Frenet 投影、TTC/THW、
  `EgoRegionMap` 区域标记（`prediction_obstacle_enrichment`）。
- 过滤点数不足、坐标非法或面积退化的 OCC polygon，写入
  `WorldModel::processed_occ_polygons`，并在 polygon 上标记 `is_static`。
- 为后续 OCC 有效性、目标质量和可信度处理提供统一扩展点。

## 不负责

- 不生成风险等级。
- 不决定制动或避让动作。
- 不处理风险证据聚合。

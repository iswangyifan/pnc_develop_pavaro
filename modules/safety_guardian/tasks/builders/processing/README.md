# tasks/builders/processing

构建阶段的 Prediction obstacle 和 OCC 统一处理。

## 当前职责

- 保留 Prediction obstacle 和 `/perception/em/occ_polygons` 原始输入。
- 过滤尺寸无效的 Prediction obstacle，并按静动态分类。
- 过滤点数不足、坐标非法或面积退化的 OCC polygon。
- 按速度阈值拆分 `WorldModel::static_occ_polygons` 和
  `WorldModel::dynamic_occ_polygons`。
- 为后续 OCC 有效性、目标质量和可信度处理提供统一扩展点。

## 不负责

- 不生成风险等级。
- 不决定制动或避让动作。
- 不处理风险证据聚合。

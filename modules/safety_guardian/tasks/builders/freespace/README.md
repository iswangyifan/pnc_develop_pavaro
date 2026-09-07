# tasks/builders/freespace

构建路径坐标系下的静态可通行空间。总览见
[设计文档-SafetyGuardian-Context.md](../../../../docs/safety_guardian/设计文档-SafetyGuardian-Context.md)。

## 当前职责

- 基于 planning/control-adjusted trajectory 采样 `s`。
- 基于道路边界生成每个采样点的横向道路范围。
- 扣除 `WorldModel::processed_prediction_obstacles`（`is_static`）和
  `WorldModel::processed_occ_polygons`（`is_static`）占用区间。
- 写入 `WorldModel::freespace`，供后续 risk/action/debug 复用。

```text
processed_prediction_obstacles[is_static] -> 扣除静态占用
processed_prediction_obstacles[!is_static] -> 不扣除
processed_occ_polygons[is_static] -> 扣除静态占用
processed_occ_polygons[!is_static] -> 不扣除
```

## 不负责

- 不生成风险等级。
- 不选择制动或避让动作。
- 不处理动态 prediction obstacle 的时序风险。
- 不扣除动态 OCC polygon；动态 OCC 交给碰撞风险或动作模块按时间处理。

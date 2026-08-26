# tasks/builders/freespace

构建路径坐标系下的静态可通行空间。

## 当前职责

- 基于 planning/control-adjusted trajectory 采样 `s`。
- 基于道路边界生成每个采样点的横向道路范围。
- 扣除 `WorldModel::static_prediction_obstacles` 和静态 OCC polygon 占用区间。
- 写入 `WorldModel::freespace`，供后续 risk/action/debug 复用。

`FreeSpaceTask` 优先使用 WorldModel 中已经分类好的 prediction obstacle：

```text
static_prediction_obstacles -> 扣除静态占用
dynamic_prediction_obstacles -> 不扣除
```

如果历史 debug/replay 数据还没有分类字段，任务会回退到旧逻辑：先看 prediction `is_static`，再按静态速度阈值判断。

## 不负责

- 不生成风险等级。
- 不选择制动或避让动作。
- 不处理动态 prediction obstacle 的时序风险。
- 不扣除 dynamic OCC polygon；动态 OCC 交给碰撞风险或动作模块按时间处理。

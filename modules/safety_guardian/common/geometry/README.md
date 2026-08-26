# geometry

A 负责人区域：几何与时空占用。

## 当前代码

- `geometry2d.h`：二维点、polygon、box、扫掠包络和距离计算。
- `collision_query_engine.h/.cc`：统一碰撞/clearance 查询引擎。

## 可以自由修改

- polygon / box / swept area 几何计算
- ego swept polygon
- object polygon builder
- collision query engine
- broad phase / precise distance
- swept polygon cache

## 对外产物

- CollisionQueryResult
- CollisionQueryPairResult
- CollisionQueryShapeResult
- 查询耗时和计数

## 不负责

- 不定义 WARNING / IMMINENT / CRITICAL。
- 不决定刹车、避让或报警。
- 不写前端展示逻辑。

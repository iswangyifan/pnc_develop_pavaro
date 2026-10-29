# common/debug

D 负责人区域：可视化、回放与场景闭环。

## 当前代码

- `debug_frame.h`：可视化和回放使用的 debug frame 契约。
- `debug_frame_builder.h/.cc`：从 Frame 和 GuardianOutput 构建 debug frame。
- `debug_frame_jsonl_writer.h/.cc`：将 debug frame 序列化为 JSONL。仅 x86 logsim / 离线 replay 写盘（完整 debug frame，含 `trajectory_tracking_control`）。控制中间量 ARM/x86 都用 `AINFO SG_CONTROL` 写相同内容；车上禁止写 JSONL，见 `PRINCIPLES.md`。
- `*_debug.h`：各任务/模块的 debug 数据结构。

## 可以自由修改

- debug frame builder
- debug jsonl writer
- web visualizer
- scenario report
- scenario eval
- performance analysis tools

## 对外产物

- DebugFrame
- debug jsonl
- scenario report
- visualizer UI
- regression summary

## 当前关键 debug 字段

DebugFrame 应尽量记录算法真实使用的中间量，而不是让前端重新推断业务语义。

WorldModel / obstacle 相关字段：

- `prediction_obstacles[].tracking_times`：上游目标跟踪次数，缺失按 0 接入；普通感知车辆/行人/骑行者必须严格大于 `risk.min_obstacle_tracking_times_for_upgrade`（默认 2）才允许 IMMINENT/CRITICAL。门控在观察员升级后执行，次数不足时最高 WARNING 并清除控制建议；OCC、护栏及独立编队领航车沿用原豁免。SG 重复处理同一份输入不增加次数。次数回退会清除该目标的强制 Frenet 请求。prediction 转入 OCC 时保留次数；原生 OCC 未提供次数时为 0。JSONL 和可视化仅使用次数。

- `prediction_obstacles[].fitted_heading` / `has_fitted_direction`：历史位置全点回归的运动方向与有效性；`direction_source` 记录实际采用的方向来源。`vx/vy` 的速率始终取 `hypot(native_vx, native_vy)`；`history_speed_mps` 使用同一当前自车系下首尾位置差的模除以对应时间差，用于历史方向/路径的最小速度门和动静态确认。Frenet/XY 碰撞预测和历史跳变修正均使用原始速率。
- `prediction_obstacles[].classification`：processing 后的分类。常见值为 `static`、`dynamic`；多边形压到牵引车/挂车车身（区域互斥后只剩 `ego_body_area`）为 `filtered_ego_body`；仅雷达或 fusion 未置位且 `is_debug!=1` 被 policy 丢掉为 `filtered_radar_only`；仅在 `HNP_CONTROL`（`hnp_work_status==3`）下 `message_source` 为 1/2（领航车）丢掉为 `filtered_lead_message_source`（非 CONTROL 时仍进 processed）；尺寸无效（长或宽非有限数，或 ≤ 0.001 m），或 `fusion_state` 正好为 8（仅 OCC）/10（OCC|radar）且仅保留在 raw 输入中的目标为 `invalid_geometry`。
- `prediction_obstacles[].classification_reason`：为什么被判成该分类，例如 prediction `is_static` 标志、速度阈值、或车身重叠导致其它区域标志被抑制。
- `prediction_obstacles[].history_motion_state`：每个目标的记忆状态 `unknown/static/moving`（历史或原逻辑静止均可确认）；持续的不确定观测保持已确认状态，连续可靠运动才能退出静止。`history_motion_state_source` 为最后确认来源 `history/legacy/unknown`，`history_dimensions_stable` 为尺寸质量门；最终静止取 `history_is_static OR legacy_is_static`。`history_timestamp_sec/history_span_sec` 是预测消息采样时间和窗口跨度；`history_motion_valid/history_speed_mps/history_displacement_m/history_fit_residual_m` 用于核查整段历史回归与静止证据。
- `prediction_obstacles[].used_by_freespace`：是否被 `FreeSpaceTask` 当作静态占用扣除。
- `prediction_obstacles[].used_by_lateral_escape`：是否进入横向避让障碍物集合。
- `prediction_obstacles[].tangential_accel_mps2`：native速率两状态滤波计算的有符号切向加速度，无效时为null。只记录这一计算结果，不记录滤波内部诊断。计算说明见 [Native速率两状态Kalman](../../docs/native_speed_acceleration_kalman.md)。
- `prediction_obstacles[].req_decel_mps2`：自车所需减速度，含增益、未经命令能力限幅；每帧对processed目标调用与前向风险相同的计算，不等待evidence。自车状态无效、对向目标、净间距无效/负值或结果非正/非有限时为null；没有processed目标时也不填。障碍物加速度无效可按0参与计算，不单独阻止req计算。详情在碰撞TTC附近显示一行“自车所需减速度”，null显示“-”；数值存在不表示已经通过全部风险触发和权限门控。
- `prediction_obstacles[].has_acceleration` / `ax` / `ay`：新切向加速度与旧滤波法向加速度重建的向量；有效性由新估计决定。邻道 / 大 `|l|` 只删除法向分量，保留切向减速。常减速轨迹和纵向风险仅使用新切向估计。
- `prediction_obstacles[].accel_x_rel` / `accel_y_rel`：由最终加速度向量减去自车加速度并转到自车系得到。
- `world_model.*_count`：WorldModel 派生结果统计，包括 prediction 静态/动态数量、OCC 静态/动态数量、freespace 消费的静态障碍物数量、lateral escape 消费的障碍物数量。

可视化约定：

- prediction obstacle 默认按分类上色：静态为青色、动态为橙色、未分类为紫色。
- 如果 obstacle 触发风险，风险颜色优先覆盖分类颜色。
- 暂停时显示 `static/dynamic + id` 标签。
- 鼠标悬停显示分类、原因、轨迹数量、是否进入 freespace 和 lateral escape。

## 不负责

- 不改变风险判定规则。
- 不改变动作仲裁规则。
- 不发明和算法不一致的展示语义。

# SafetyGuardian 三条自车轨迹输出修改说明

## 目标

每个 SafetyGuardian debug frame 独立输出以下三条轨迹，并在 Web 可视化中提供各自的显示开关：

1. `planning_trajectory`：Planning 原始轨迹。
2. `yaw_rate_predicted_trajectory`：按当前自车运动状态、纵向速度/加速度和（舵角校验清洗后的）横摆角速度外推的轨迹。
3. `ego_lane_centerline_trajectory`：当前自车所在车道的中心线，从自车当前位置的投影点开始，按当前纵向速度和加速度预测 8 秒对应的距离输出，最大仍限制为 150 米；为各点补充速度和加速度，横摆预测时域内的点同时补充相对时间。

这三条轨迹写入 debug JSONL / Web，不新增 DDS topic。`ego_predicted_trajectory` 的选型规则不变。例外：`yaw_rate_predicted_trajectory` 同时挂在 `EgoModel` 上，由 `PredictionObstacleCollisionTask` / `OccCollisionTask` 在短时窗（conf 默认 **2.5 s**）内与主预测合并，保留更早 TTC——不仅是可视化。车道中心线仍只做对照展示。详见 [ego_predicted_trajectory_briefing.md](./ego_predicted_trajectory_briefing.md)。

横摆值无效时的转角回退位于共用的车辆运动轨迹构造器中，因此人工驾驶等使用车辆运动预测作为安全轨迹的帧，也会采用相同的转角回退。

## 数据来源与处理

### Planning 轨迹

沿用 `PrimaryDriverModel` 每帧接收的 Planning 轨迹，写入 debug frame 顶层的 `planning_trajectory`。点包含位置、航向、累计距离、速度、加速度和相对时间。

### 横摆角速度预测轨迹

`PrimaryDriverModelTask::Execute` 每帧生成单独的运动预测结果：

- 纵向速度和加速度沿用 `EgoLongitudinalMotionEstimator` 的估计；估计无效或尚未初始化时，诊断轨迹使用当前自车状态速度，并将加速度置零。
- **横摆角速度先可选限幅、再 EMA**。定位 `angular_velocity.z` → `EgoYawRateSanitizer`（查表 Δω 与/或自行车稳态带宽；现网两开关都开，取交集，空则回退查表）→ `EgoYawRateEstimator`（`yaw_rate_filter_time_constant_sec=0.5`；≤0 直通）。舵角**不写入**预测用横摆。低速（< **1.0 m/s**）或两路都关则原始直通后再滤波。急打转向和画龙的运动学 κ 用限幅结果（EMA 之前）；驶出道路的运动半径用 EMA，且清洗无效或被夹紧时不用这条半径。定位横摆缺失时仍可回退：方向盘有效则按 `yaw_rate = v * tan(steer_angle / steering_ratio) / wheel_base`；否则用零。
- 位置通过运动预测构造器积分得到。每个采样点输出 `x/y/theta/s/v/a/relative_time`，其中坐标系为自车坐标系，与 SafetyGuardian 读取的 Planning `path_point` 坐标一致。
- **横摆 κ 外形使能** `ego_predicted_trajectory.yaw_rate_kappa_blend_enable`（0/false=关，1/true=开）：
  - **关**：全程恒定 ω₀（滤波横摆，或转角稳态，或 0）。
  - **开**：前 `yaw_rate_kappa_blend_hold_sec`（conf **0.4 s**）冻结 ω₀；之后用 `yaw_rate_blend_time_sec`（**0.8 s**）smoothstep 爬到权重上限 `yaw_rate_kappa_blend_max_weight`（**0.60**），再混到 `v·κ`。κ 源优先编队 `lead_history_path`，否则 **EM 自车车道中心线**（`pts_center`/`curve_center`）；无可用 κ → ω₀。**不用方向盘转角速度**。
  - JSON：`ego.yaw_rate_rollout_mode_effective`（0/1），`ego.yaw_rate_kappa_blend_source`（`none` / `lead_history` / `ego_lane_centerline`）。
- 当前安全轨迹已经来自车身运动预测、运动估计有效、且 κ 外形使能关闭时，可复用该帧结果；其他情况下单独构造运动采样。自动驾驶使用规划轨迹时，轻量构造会跳过碰撞多边形和粗包络计算。

JSON 字段为 `yaw_rate_predicted_trajectory`。`source` 分别标记为 `VEHICLE_MOTION_YAW_RATE`、`VEHICLE_MOTION_STEERING_ANGLE` 或 `VEHICLE_MOTION_ZERO_YAW_RATE`，便于识别本帧实际采用的横摆输入。采样点附带牵引车 occupancy box；挂车几何有效且配置启用时同时附带挂车 occupancy box。Web 图层提供独立 occupancy box 子开关，默认开启，颜色跟随横摆预测轨迹。

### 当前车道中心线轨迹

- 每帧独立使用 EM lane 在自车坐标系下的中心线判断当前车道：将自车原点投影到各条中心线，要求投影点位于自车附近（纵向偏差不超过 2 米、距离不超过该车道半宽、中心线航向与车头夹角不超过 1.3 弧度），选择距离最近的有效车道。车道宽度缺失时按 3.75 米处理。`lane_id` 来自选中的 EM `LaneInfo`，不读取 Planning 的 `lane_id`，不受自动/人工驾驶状态限制。
- 几何优先取 EM lane 的 `pts_center`；没有足够离散点时，按 1 米间隔采样 `curve_center`。
- 中心线原始点在自车坐标系。将自车原点投影到中心线，按当前车速、加速度和 8 秒预测时长计算中心线输出距离，并保留 150 米硬上限。减速预测在速度降至零时停止累计位移；若预测终点落在中心线两个采样点之间，则插值补出终点，并按投影点起算的中心线弧长重新设置 s。保留与 Planning 和横摆预测相同的自车坐标系。
- 对预测范围内的中心线点，用其 s 在横摆角速度预测采样中查找相邻 path_s，线性插值 `relative_time/v/a`。
- 超出横摆预测时域的点，从预测末端的 `v/a` 按恒加速度运动学延拓，计算对应速度和加速度；`relative_time` 保持为空，避免把时域外估算误标成预测时间。若减速度模型预测车辆会在该点前停车，远端点的 `v/a` 置为 0。
- `horizon_sec` 与横摆预测时域一致，表示中心线点的时间字段有效范围。
- 8 秒中心线几何长度使用 SafetyGuardian 的纵向运动估计（无效时回退到自车状态速度/加速度），并沿用加速度死区；该时长与 Planning 默认的 8 秒轨迹时域对齐。150 米仅作为最大输出距离保护。
- EM lane 数据过期、自车定位无效、没有车道中心线覆盖自车当前位置、几何点不足时，输出 `valid=false` 和空点集。Planning 消息缺失或过期不影响本轨迹构建。

JSON 字段为 `ego_lane_centerline_trajectory`，包含匹配的 `lane_id`，坐标系为 `EGO_VEHICLE`。横摆轨迹的 JSON 坐标系标记也修正为 `EGO_VEHICLE`：其构造器实际使用 `ego.loc_x/loc_y/loc_heading`，之前标为 `WORLD` 与点值不符。SafetyGuardian 读取的 Planning `path_point` 原始点值直接进入轨迹，没有世界坐标变换；三条轨迹点均使用 `x/y/theta/s/v/a/relative_time` 字段。中心线在 4 秒预测时域外的 `relative_time` 为 `null`，速度和加速度继续按当前运动估计延拓。Web 展示时统一按自车坐标处理。

## 回放验证

在 x86 容器中编译 `safety_guardian_component` 成功。随后用 `./logsim.sh -b <上述 ebag> -guardian --clean-extra` 完整回放；临时设 `looping : false`，播放器报告 `Playback is complete` 后正常退出。

第一轮停用 Planning 模块，并在回放配置中过滤 `/pnc/planning`，专门验证人工驾驶及缺失 Planning 输入的情况：

- 1201 帧 debug frame 中，`planning_trajectory` 全为空；`yaw_rate_predicted_trajectory` 与 `ego_lane_centerline_trajectory` 各有 1200 帧有效。
- `HNP_REJECT` 292 帧、`HNP_READY` 170 帧均输出有效中心线，说明中心线构建不依赖自动驾驶控制状态。
- 有效中心线覆盖 EM lane_id 17、23、24、25，共 91299 个点。末端最大 `s=150.0 m`，首点从自车原点到中心线的最大距离为 1.789 米；全部点的 `x/y/theta/s/v/a` 均为有限值。`relative_time` 仅在横摆预测时域内输出，最大 3.999111 秒。
- 横摆和中心线轨迹均标记 `coordinate_frame=EGO_VEHICLE`。SafetyGuardian 的 `_ERROR` 日志为空。

第二轮仍只运行 SafetyGuardian，但允许回放 bag 内的 `/pnc/planning`：1201 帧中，三条轨迹同帧有效 1200 帧；其中 `HNP_REJECT` 状态的中心线有效 291 帧。Planning 点到自车原点的最近距离最大 0.391 米，横摆轨迹首点位于原点，中心线首点到原点最大 1.789 米，三者使用同一局部坐标基准。中心线末端最大 `s=150.0 m`，全部有效点的 `x/y/theta/s/v/a` 均为有限值，SafetyGuardian 的 `_ERROR` 日志为空。最后一次完整 JSONL 位于 `output/acu-linux-x86_64/debug/pnc/log/safety_guardian_logsim_debug_frame.jsonl`。

回放中非 `HNP_CONTROL` 状态会抑制 SafetyGuardian 控制输出。因此这里验证的是轨迹构建和 JSONL 逐帧输出，不代表碰撞风险处置或控制动作已通过验证。

## 输出结构与查看方式

每个 `safety_guardian.debug_frame.v2` JSONL 记录现包含：

- `planning_trajectory`
- `yaw_rate_predicted_trajectory.points`
- `ego_lane_centerline_trajectory.points`

每个新增对象还提供 valid/source/coordinate_frame/sample_dt_sec/horizon_sec 元信息。旧版 JSONL 没有新增字段时仍可读取。原有全量 `lane_lines` 调试图层继续保留；新字段只表示当前自车车道的中心线轨迹。

Web 可视化的 Derived Analysis 区新增两个默认开启的独立图层：

- yaw rate + speed prediction：深红虚线、白色描边，位于绿色安全预测轨迹之上。
- ego lane centerline trajectory：深橙实线、深色描边，位于绿色安全预测轨迹之上。

两条诊断轨迹在图例中分别标示；路径重合时，深红虚线与深橙实线仍可区分。

## 本轮优化验证

- x86 容器中 `safety_guardian_component` 与 `safety_guardian_unit_test` 目标编译成功；新增用例覆盖无效滤波横摆值时转角计算、转角无效时零横摆，以及定位横摆字段为非有限值时诊断轨迹继续输出并标记转角来源。
- `safety_guardian_unit_test` 全套仍有 10 项与本轮用例无关的已有失败；新增用例均未出现在失败列表中。
- Web 的 Vite 生产资源构建成功。`tsc -b` 仍有 8 条位于其他分析页面/工具文件的类型错误，本轮修改的 `PixiWorldView.tsx` 不在错误列表中。
- 最终版本再次完整回放指定 ebag：1201 帧中三条轨迹同帧有效 1200 帧，中心线末端最大 `s=150.0 m`，SafetyGuardian `_ERROR` 日志为空。有效帧的横摆输入来源均为 `VEHICLE_MOTION_YAW_RATE`，该 bag 没有触发有效转角回退；转角分支由上述合成无效横摆值用例验证。

上述回放统计来自固定 150 米中心线截断逻辑，不能作为本次按 8 秒预测位移截断后的验证结果；新逻辑仍需重新回放核对中心线终点距离、停止/减速时的有效性及 150 米上限。

Planning 轨迹仍由既有的 `/pnc/planning` 图层显示。

## 涉及文件

- `modules/safety_guardian/tasks/builders/primary_driver_model_task.cc`：运动预测、独立车道选择、中心线投影和纵向属性插值。
- `modules/safety_guardian/common/ego/ego_model.h`：保存两条独立诊断轨迹。
- `modules/safety_guardian/common/ego/ego_predicted_trajectory_builder.h/.cc`：支持只构造运动采样、跳过诊断轨迹不需要的车身多边形和粗包络。
- `modules/safety_guardian/common/debug/debug_frame.h`：debug frame 字段定义。
- `modules/safety_guardian/common/debug/debug_frame_builder.cc`：逐帧拷贝轨迹采样。
- `modules/safety_guardian/common/debug/debug_frame_jsonl_writer.cc`：输出 JSONL 字段与点的加速度。
- `modules/safety_guardian/tools/visualizer/web/src/data/`：JSON 类型、坐标变换和旧日志默认值。
- `modules/safety_guardian/tools/visualizer/web/src/App.tsx`、`scene/PixiWorldView.tsx`：图层开关和轨迹绘制。

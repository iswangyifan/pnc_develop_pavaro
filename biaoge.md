# 侧向挤压

| 项 | A dwell | B signal | C soft TTC | D-WARN gap | D-IMM gap | E 侧碰 | F fit |
|---|---|---|---|---|---|---|---|
| severity | WARNING | WARNING | WARNING | WARNING | IMMINENT | IMMINENT | IMMINENT |
| 横穿/纵拉否决 | | | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s | 去横穿航向 (45°, 135°)<br>去纵向间隙张开 > 0.5 m/s |
| 区域 | 高危带 | 高危带 | 宽侧带 | 高危带 | 高危带 | 宽侧带 | 宽侧 或 高危 |
| 纵向 | 目标后杠 < 自车前杠；<br>尖端不累计 | 目标后杠 < 自车前杠；<br>尖端不累计 | | | 默认：目标前端 > 牵引车后杠；<br>`InferPathLaneChangeSide≠none` 时：> 自车最后端（含挂） | 同 D-IMM | 同 D-IMM |
| 净空口径 | CurrentOverlapGap<br>（切片 ContourGap） | CurrentOverlapGap<br>（切片 ContourGap） | | CurrentOverlapGap<br>（切片 ContourGap） | CurrentOverlapGap<br>（切片 ContourGap） | SideGapM | SideGapM |
| 间隙 | ContourGap ∈ [0, presence_max_gap_m=1.5] | ContourGap ∈ [0, presence_max_gap_m=1.5] | | ContourGap ∈ [0, warning_gap_m=0.7]；<br>可含同宽前向走廊 high_risk_front_extend_m（现网 7 m） | 只比车身 ContourGap ∈ [0, 0.50]；不含前向走廊 | SideGapM < warning_gap_m=0.7 | SideGapM < 1.5 |
| TTC | | | ttc_lat ≤ 3.0<br>（(gap−0.1)/v_close；Frenet SL_l_dot）；<br>静止目标横向速度按 0 | | | 侧碰 L/FL/RL 或 R/FR/RR；<br>碰撞 TTC < 上限：基线 0.8；未过前杠 min(0.6,0.8)；已过前杠且航向弱内收 min(0.5,0.8)；侵入 front_driving 可放到 2.0（只放宽） | 侧碰；碰撞 TTC < 2.0 |
| 横向运动 | | | 逼近 ≥ 0.35 | 远离 ≤ 1.0 | 不要求（Grade）；HitGap 要求远离 ≤ 1.0 | | 拟合 l_dot 朝自车 ≥ 0.7（须 FRENET 拟合有效） |
| 内收角 | | | ≥ 4°（车体+速度）；对向另有左右窗；已在 WARN 占用带则免 | | | | |
| Cut-out | | | | | 纵重叠 + 自车更快 ≥2.0 + 目标横移 ≤0.4 → IMM 占用上限改 0.30 | ContourGap 确认收到 0.30 | 不直接改 fit |
| Cut-out 判定 | | | | | 三条件同时：① 纵重叠 ego_front > obs_rear 且 obs_front > ego_front；② v_ego − v_obs ≥ 2.0 m/s；③ \|v_lat_obs\| ≤ 0.4 m/s | | |
| Cut-out 效果 | | | | | IMM 占用上限 0.50→0.30（只比车身 ContourGap） | 侧碰 IMM 额外要求车身 ContourGap ∈[0, 0.30]；SideGapM / 碰撞 TTC 不变 | 不改 fit 门槛 |
| 连续帧 | 2 | 2 | 2 | 2 | 2 | 2 | fit 专用 3<br>可旁路普通 2 |
| 其它 | | | | | | | fit_closing_enabled（现网 true） |
| gate | hr_dwell | signal_hr | ttc_lat | warning_gap | imminent_gap | imminent_coll / intruding_coll | fit_closing |

# 侧向 VRU

| 项 | IMM-A 侧碰 | IMM-B 间隙 | WARN |
|---|---|---|---|
| 区域 | 高危带 | 高危带 | 高危带 |
| 接触 | 要：该目标有侧碰，接触区为 L/R/FL/FR/RL/RR | 不要求 | 不要求 |
| 间隙 | 不要求 | VruSideGapM ≤ 0.50 m<br>\|SL_l\| − 半车宽 − 目标宽/2；<br>在 ego_body_area 记 0； | 不要求 |
| TTC | 碰撞 TTC ≤ 1.0 s | 不要求 | 不要求 |
| 纵向远离 | 整体越过车头或落后车尾，<br>且间隙张开 > 2.0 m/s → 压回 WARN | 同左 | 不要求 |
| HMI / 账本 | side_vru_warn + 命中侧灯；<br>SIDE_VRU；禁该侧；IMM 可开盒 | 同左 | 同左 |
| gate 标签 | coll | imminent_gap | high_risk<br>纵向远离压回时 lon_depart |

# HNP / 编队跟随门禁

底盘 `VehicleBodyInfo.hnp_work_status`，枚举与 `pnc::HNPStatus::Status` 相同：0 OFF、1 REJECT、2 READY、3 CONTROL、4 MRM_1、5 MRM_2、6 MRM_3、7 FAILURE。

`IsHnpControl`：字段存在且等于 3。`IsHnpStatusReady`：不是 0 / 1 / 2 / 7，即 3 以及 4 / 5 / 6。字段缺失两者都为假。

| 位置 | 判据 | 成立 | 不成立 | 现网 |
|---|---|---|---|---|
| 运行门禁 `require_hnp_ready_to_run` | `IsHnpStatusReady` | 报警和控制都发 | 流水线照跑；压报警和控制，原因 `hnp_not_ready` | true |
| 制动力不足 | `IsHnpControl` | 可评 tracking / ebs_fault / mass_diff | 不评，`skip=non_hnp_control`；清累计与 hold | 开 |
| 画龙 Type A | `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 可报 Type A | Clear heading/lat/corner 振荡器，Type A 不报（非 3 或宽限内）；Type B 幅值仍可报；Type C 随 corner Clear | 开 |
| 轨迹合理性 A 输入 | 平台 `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 宽限后连续缺帧才报 | 不评，`skip_non_hnp_control` / `skip_hnp_control_grace`，缺帧计数清零 | 开 |
| 轨迹合理性 B 几何 | `HnpControlGraceGate`：`IsHnpControl` + `input_hnp_control_grace_sec`（3 s） | 有规划行为才查空轨迹 / 点数 / 非有限 / 时间与 s 单调 | 不评，`skip_non_hnp_control` / `skip_hnp_control_grace` | 开 |
| 轨迹合理性 C 跟车一致性 | 不看 HNP。`ipts_function_mode == 2`（编队跟随），且 follow id 有效、有领航参考线、规划点数 ≥ 2 | 比规划轨迹相对领航参考线的横向偏差 | `gate_skip` | 开；跟 HNP 无关 |
| 主动自车轨迹 | 底盘新鲜且 `hnp_work_status == 3`，并且可用规划点 ≥ 2 | 主动轨迹走规划路径 | 走车体运动外推（横摆角速度） | 开 |
| 横摆曲率混合 | 不看 HNP。规划消息在且 `ipts_function_mode == 2`，领航历史点 ≥ 2 | κ 用领航历史 | 否则用本车道中心线；都没有则 `none` | 开；跟 HNP 无关 |
| 预测处理 | `IsHnpControl` 且 `message_source` 为 1 或 2 | 领航目标不进 processed，留给编队通道 | 1 / 2 当社会障碍物进碰撞 | 开 |
| 预测转 OCC | `IsHnpControl` 且 `message_source` 为 1 或 2，且 `fusion_state` 为 8 或 10 | 领航目标不进 OCC 多边形 | 1 / 2 仍可进 OCC | 开 |
| 短跟踪升级封顶 | `IsHnpControl` 时 `message_source != 0` 也豁免；`is_platoon_lead` 始终豁免 | 短跟踪不把证据压回 WARNING | 社会目标跟踪次数不够则压回 WARNING | 开 |
| 压线 | 不看 HNP。底盘 `ipts_function_mode_req == 2`（TRAJ_FOLLOW） | `skip_crosslane_in_follow_mode` 为真则跳过压线 | 照常查压线 | 跳过开关 true |
| 出路沿·编队贴边 | 不看 HNP。`ipts_function_mode == 2`，车道几何通道胜出，规划有风险且同侧，跟踪误差可信，领航有效且在前，车速 ≤ 5 m/s，车头距 ≤ 20 m | 严重度封在 WARNING，ELKA 不能升级；HMI 仍报 | 不封顶 | `road_departure_leader_untrust_platoon_enabled = true` |
| 编队安全 | 不看 HNP。`require_follow_ipts_mode` 为真时还要 follow id，且 `ipts` 为 2（编队跟随）或 3（车辆跟随） | 才建领航目标并做编队安全 | 直接返回 | 该开关 false，现网不拿 IPTS 当入口 |
| 跟踪测试 | `tracking_test_use_planning_path` 且 `IsHnpStatusReady` | 跟踪任务跟着规划曲线算 | 不计算、不输出，原因 `hnp not ready` | 测试开关 false，量产不走 |

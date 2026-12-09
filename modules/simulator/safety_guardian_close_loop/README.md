# Safety Guardian hybrid 闭环交接

## 人工不接管的对照仿真

可选参数 `--close-at 'YYYY-MM-DD HH:MM:SS'` 使用包内**北京时间**指定切入点。
示例：`--mode hybrid --close-at '2026-08-07 10:17:24'`。
此前回放实车并预热实时规划/控制，到点使用当帧定位 reset 动力学；SG 若先请求干预，
仍可提前切入。留空保持原来的 SG 触发模式。旧包定位无 `utc_time_sec` 时使用
`common_header.timestamp_sec`，不能使用墙钟或从跳播点重新累计的时间。

指定切入会启用 `--hold-hnp`，仅支持单次播放。模拟底盘清除录制的人工 override、
踏板输入和本车人工紧急制动，保留故障位与 MRM 状态；不修改 PNC/SG 风险等级或
安全干预策略。该能力只用于离线仿真。

运行日志目录中的 `safety_close_activation.json` 记录**实际动力学切入**及原因，
`safety_close_handoff.json` 记录动力学首帧**采用实时 PNC 指令**的时间，网关发布时间另记运行日志。
`safety_close_guardian_applied.json` 记录动力学首次采用 SG 仲裁指令，不等同于 SG 的请求快照。
Workbench 将记录与调试日志按同一个运行 ID 校验归档。错过指定点超过 0.3 秒、时钟回拨、
或实时 PNC 未及时交接时不出 PASS。指定切入记录丢失时不退回使用后续 SG 请求。

碰撞评测对此前已确认、相邻帧出现且位置与尺寸连续的目标保留几何检查，不因其后来被 SG 标记为
`filtered_radar_only` / `filtered_ego_body` 而漏掉实际相交；虚拟目标、无效尺寸及
从未确认的纯雷达目标仍不参与。可视化区分指定切入与 SG 干预。

结果只代表当前算法、车辆模型与录制交通参与者轨迹下的反事实表现，不等同于原版
实车必然结果。没有目标不是安全裕量证明，预测 TTC 也不是已经发生碰撞的证据。

## 原有 SG 触发模式

启动仍使用 `script/safety_guardian_close_logsim.sh --mode hybrid -b <ebag>`。
planning/control 随 DAG 提前启动，但安全介入前 Guardian 检查的是回放数据。
planning/control 的代码、配置和原有发布/订阅 topic 保持不变。

仿真网关选择以下三路输入，Guardian 和仿真控制仲裁器订阅选中后的 topic：

| 数据 | 回放来源 | 实时来源 | 选中后输出 |
| --- | --- | --- | --- |
| 规划轨迹 | `/safety_replay/pnc/planning` | `/pnc/planning` | `/safety_close/selected/pnc/planning` |
| 参考线 | `/safety_replay/pnc/ref_lines` | `/pnc/ref_lines` | `/safety_close/selected/pnc/ref_lines` |
| 控制 | `/safety_replay/pnc/control` | `/pnc/control` | `/safety_close/selected/pnc/control` |

回放轨迹和参考线沿用原来的坐标转换。三路回放消息不再发布到实时 PNC topic，
因此预热不会让回放和实时消息交替覆盖同一个输入。普通运行不设置
`SAFETY_CLOSE_MODE`，订阅仍使用原 topic；`full` 模式也保持原 topic。

领航车位置、预测轨迹及速度使用消息自带的 `local_localize_state` 作为源坐标系，
再转到闭环自车坐标系。此定位对应感知采集时刻，不能用发布时的最新回放定位替代，
否则感知延迟叠加自车转向会扭曲领航车历史和参考线。报文定位缺失、不完整或非有限时，
沿用最新回放定位回退。

首次安全介入仍立即触发动力学模型 reset。网关在实时输入就绪时统一切换三路来源，
并立即发布缓存的实时参考线、规划和控制，之后只转发实时消息。就绪要求：

- 规划至少两个点，位置、航向、速度和相对时间有限。
- 参考线至少两个有限坐标点；介入前回放含有效领航线时，实时也必须有有效领航线。
- 控制消息包含加速度、转角，无控制错误，且加速度、减速度、转角、转角速度有限。
- 三路时间戳有效，消息年龄不超过 0.3 s，超前不超过 0.1 s，三路时间差不超过 0.2 s。

如果介入早于预热完成，Guardian 控制照常介入；网关继续转发经过坐标转换的回放
PNC 输入，实时数据补齐后自动完成交接，不固定等待某个时长。完成交接后不会因
参考线再次丢失而退回回放，后续真实输入缺失仍由原来的健康检查与风险处理负责。

日志中的 `hybrid handoff pending` 表示尚在等待，
`hybrid handed off all PNC inputs` 表示交接已完成。应从目标片段之前开始回放，
为规划输入及领航线历史建立留出时间。

纵向仲裁在 Guardian 制动有效且消息新鲜时，取主 Control 加速度、主 Control
有效减速度和 Guardian 减速度中的最小值（带符号值越小，制动越强）。例如
Control 为 -4、Guardian 为 -2.25 时仍执行 -4；Guardian 为 -5 时执行 -5。
Guardian 未请求制动时沿用主 Control。横向仍按原逻辑仲裁。

纵向执行器每 10 ms 定时更新，仲裁命令先限幅至 [-8, 3] m/s²，再按
`tau * da/dt = a_cmd - a` 一阶响应，默认时间常数 tau=0.13 s，使阶跃响应
在 0.3 s 内达到变化量的 90.05%（约 0.39 s 达到 95%）。采用实际仿真
步长的精确指数更新，并对响应加速度积分得到速度。制动增强、制动释放和正向
加速均经过该模型；P 挡及低速停车锁定仍立即生效。转角保持直接响应。

`--longitudinal-tau 0.13` 可指定时间常数，`--longitudinal-tau 0` 用于瞬时响应
对照，也可设置环境变量 `SAFETY_CLOSE_LONGITUDINAL_TAU_SEC`。该参数是时间
常数，达到 90% 的时间约为其 2.303 倍；响应从命令变化后立即开始。
闭环日志 `Safety actuator response` 包含仿真时间、步长、时间常数、目标和实际
加速度及车速，可直接用于响应分析。

交接测试（容器内，使用现有构建缓存）：

```bash
cmake --build /workspace/build/pavaro_alog/build --target hybrid_pnc_handoff_unit_test -- -j5
/workspace/build/pavaro_alog/build/modules/simulator/safety_guardian_close_loop/hybrid_pnc_handoff_unit_test
```

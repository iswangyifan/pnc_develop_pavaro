# Safety Guardian hybrid 闭环交接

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

交接测试（容器内，使用现有构建缓存）：

```bash
cmake --build /workspace/build/pavaro_alog/build --target hybrid_pnc_handoff_unit_test -- -j5
/workspace/build/pavaro_alog/build/modules/simulator/safety_guardian_close_loop/hybrid_pnc_handoff_unit_test
```

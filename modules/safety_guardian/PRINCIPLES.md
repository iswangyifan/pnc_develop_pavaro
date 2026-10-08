# Safety Guardian 原则

本文档记录 Safety Guardian 的硬性原则。实现与后续改动必须遵守。

可视化侧原则见 `tools/visualizer/PRINCIPLES.md`。

## 1. 车上不能写 JSONL

**原则**：车端（ARM / J6M 量产编译）禁止写入任何 JSONL 文件。

### 运行时日志

- ARM 和 x86 **都**用 `AINFO` 写相同的控制中间量（`SG_CONTROL` 一行）。
- x86 **额外**把同一份调试信息写进完整 `debug_frame` JSONL（`trajectory_tracking_control` 与其它字段对齐）。
- 禁止单独的 `control_debug_jsonl_` / `safety_guardian_control.jsonl`。

### 为什么

- 车端存储、I/O 带宽和日志策略不允许逐帧 JSONL 落盘。
- JSONL 不是跨模块接口；量产在线诊断走 `SafetyGuardian.debug` proto 与 glog。
- 完整证据链只在 x86 logsim / 离线 replay 中通过 JSONL 观察，便于和 OCC、轨迹等对齐。

### 实现要求

- `SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL` **仅**在 `CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64"` 时定义。
- JSONL **文件**相关代码必须包在该宏内：jsonl writer include、路径、`std::ofstream`、open、write、flush。
- ARM 交叉编译不得打开、写入 JSONL 文件。
- 车上需要的调试字段用 `AINFO`（与 x86 相同内容）；需要进协议的字段扩 `safety_guardian_msgs` / `SafetyGuardian.debug`。

### 允许的 JSONL

- x86 logsim 在线写出 `safety_guardian_logsim_debug_frame.jsonl`
- `tools/offline_replay` 显式 `--debug_jsonl`
- 单测构造 JSONL 字符串做契约校验

## 2. 虚拟场景不进真实感知 topic

**原则**：虚拟障碍只发 `/pnc/safety/virtual_scene/prediction`，禁止发到 `/perception/em/prediction`、`/perception/em/occ_polygons`。不生成、不发布虚拟 OCC。默认 `virtual_scene.enabled = false`。开了之后叠进 SG world model，与真实障碍一起进 `PredictionObstacleProcessTask`，不替换真感知。进 ProcessTask 之后运动学处理与真实障碍相同（历史拟合、卡尔曼、速度开关、本车道判定）；`is_virtual` 只作来源标记。触发条件由 `virtual_scene.trigger` 在 `safety_guardian.conf` 设置（`HAZARD_RISING` / `ON_TIME`）。`ON_TIME` 用 `virtual_scene.on_time_delay_sec` 指定 Safety Guardian 启动后再过几秒开始。不按 case 写在场景库 pb.txt。`virtual_scene.offset.enabled` 可同时打开：按 `virtual_scene.roi_offset` 自车系关注框复制输入 prediction 障碍物并只平移 y，原障碍物不动，复制体同样只进虚拟 topic。`VirtualSceneMotion.frame` 默认 `VEHICLE`：spawn / `MOVE_TO` 写触发时刻自车系，并随触发时速滑移（相对运动）。`frame=WORLD`：仍用触发时刻自车系写 spawn/target，触发后一次转到世界系再绝对积分，自车之后刹停或转弯不再带动障碍。同一 object 的 action 建议用同一 `frame`。

### 反例（禁止）

- 为画控制曲线再开一个 `safety_guardian_control.jsonl`。
- 把 JSONL 文件写入从 `#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL` 里拿出来，导致 ARM 也写盘。

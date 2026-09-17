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

### 反例（禁止）

- 为画控制曲线再开一个 `safety_guardian_control.jsonl`。
- 把 JSONL 文件写入从 `#ifdef SAFETY_GUARDIAN_ENABLE_DEBUG_JSONL` 里拿出来，导致 ARM 也写盘。

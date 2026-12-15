# PNC (pavaro) AGENTS.md

工程根：`asw/swcs/algorithm/pnc/`（宿主机，仓库根 `x86_platoon_pavaro` 下）。docker 容器内挂载到 `/workspace`，容器名 `x86_dev_pnc_container`，宿主机可用 `docker exec x86_dev_pnc_container ...` 执行。

## 快速参考（AI agent 先读这里）
- **PNC 合成闭环控制中心双 Agent 协作规范（必读）**：在 `modules/simulator/scenario_simulator/` 开展开发、设计、验收工作前，必须先读 `modules/simulator/scenario_simulator/docs/DUAL_AGENT_COLLABORATION.md`（Antigravity 主 Agent + Codex `kimi-k3.1-pro` 执行 Agent；强制隔离于 `/home/deepway/devops/code-worktrees/pnc_develop_pavaro-antigravity` / 分支 `test/antigravity-sandbox-20261215`，严禁触碰原工作区 `/home/deepway/devops/code/pnc_develop_pavaro` 与 `feature/trigger-p2b`）。
- **问题排查 / 回归**：用户给了 PingCode 问题号（`L4-xxxxx`）、bag，问"车为什么这样 / 分析一下 / 解决一下"，或要"回归测试 / 发版前回归"时，按下一节「问题排查与回归」用 `skills/` 下的流程和工具，不要从头摸索。
- **相对路径基准**：本文所有相对路径均相对工程根 `asw/swcs/algorithm/pnc/`（= 容器内 `/workspace`）。
- **容器**：`x86_dev_pnc_container`。宿主机跑一次性命令：`docker exec -u developer x86_dev_pnc_container bash -lc '<cmd>'`（需 root 权限用 `-u root`）。**编译 / 仿真必须在容器内跑**。
- **进容器**：`bash dev_into_x86.sh`（x86）/ `./dev_into_cross.sh`（arm，交叉编译）。
- **日常增量编译**：`./build.sh -q -a -t Debug`（**切勿用 `-qm` 单模块**，会清 `output/`，见「编译」节）。
- **跑仿真**：`./logsim.sh -b <ebag> -p`（`-p`=planning `-c`=control `-safe`=safety+monitor `-d`=rviz debug）。排查问题用 `skills/pnc-issue-resolver/scripts/runsim.py`（封装 `logsim_web.sh --no-nginx`，到 bag 时刻自动停、拼好日志）。
- **看日志**：`output/acu-linux-x86_64/debug/pnc/log/`，前缀 `pnc`（planning → `pnc.planning.log`）。
- **当前版本**：见 `version.json` 的 `version` 字段 → 产物后缀 `lib*.so.<version>`。

## 问题排查与回归（AI agent 必读）

`skills/` 下是全组共用的排查流程和工具（总览见 `skills/README.md`），规划、控制、安全的问题都适用：

| 场景 | 读 |
|---|---|
| 分析或解决一个实车问题（问题号、bag、"为什么这样"） | `skills/pnc-issue-resolver/SKILL.md`；细节手册 `references/troubleshooting.md`（含现象 → 根因表），模块归属 `references/owners.md` |
| 场景库回归、把排查过的问题加进场景库 | `skills/pnc-scenario-lib/SKILL.md` |
| 取 PingCode 问题详情、下载 bag | `skills/pingcode-bag-download/SKILL.md` |
| 其他 PingCode 操作（评论、指派、改字段、流转） | `skills/pingcode-skill/SKILL.md` |
| 读 ebag 数据 | `skills/ebag-reader/SKILL.md` |

硬规则（细节在各 SKILL.md）：
- "看一下 / 分析一下"只分析、不改代码；"解决 / 处理 / 走全流程"才改，**改代码前先把方案发给用户确认**。
- 只改用户负责的模块（`owners.md`）；根因在别的模块或上游（定位、感知、预测、EM）时，只出能直接转给负责人的结论。
- 新建分支提交，不推送；在宿主机提交，不在容器里提交。
- PingCode 账号和 cookie 是个人凭据，不要输出、不要提交（已被 `.gitignore` 忽略）。
- 场景库回归缺 bag 时，先问用户要不要从 PingCode 数据地址下载。
- 排查完补现象表（`troubleshooting.md` §6）；典型问题问过用户后加进场景库（`skills/pnc-scenario-lib/cases/<问题号>.json`），一起提交，供全组复用。

## 项目架构总览
`pavaro` 是基于 **Apollo-style DAG** 框架的规控二进制。运行时 `dag/test_planning.dag` 装载各 `module/*.module`，每个 module 指向一个组件 `.so`，组件在框架线程池（executor group `pnc`）中调度。四个算法组件 + 一个调试工具 + 公共库：

| 组件 | 命名空间 | 入口类（文件） | 作用 / 产出 |
|---|---|---|---|
| planning | `deepway::planning` | `Planning`（`planning.cc`） | 行为决策 + 轨迹规划 → `ADCTrajectory` |
| control | `deepway::control` | `Control`（`control.cc`） | 横纵向控制 → `ControlCommand` |
| safety | `deepway::safety` | `Safety`（`safety.cc`） | 独立纵/横向安全（AEB/AES/ELK/LOCP）→ `SafetyOutput` |
| safety_monitor | `deepway::safety` | `SafetyMonitor`（`safety_monitor.cc`） | 只读监控规划轨迹/车身风险 |
| simulator/debug_tool | — | — | 回放 / 可视化 / 仿真（见「仿真回放」） |
| common | `pnc::` / `deepway::*` | — | proto、数学库、卡车模型、滤波、IDM、OCC 等 |

各组件的 `interface/` 里有 Node（planning、control 在 `interface/ros`；safety、safety_monitor 在 `interface/pavaro`），继承 Apollo `apollo::os::computing::Component<>`，用 FastDDS/RTPS 订阅/发布 proto。`LocalView`（各模块 `common/local_view.h`）把所有订阅输入聚合成一个结构体，字段级 `shared_mutex` 保护（回调线程写、主处理线程读）。topic 契约见 `docs/PNC_订阅Topic清单.md` / `docs/PNC_发布Topic清单.md`。

### Planning 分层：Pattern → Scenario → Stage → Task
理解 planning 的核心。四层每层都是「**配置驱动 + 工厂注册 + 状态机**」：

```
Planning::Process (每帧 ~10Hz = FLAGS_planning_loop_rate)
 ├─ CheckInput            校验 LocalView 各输入就绪/超时（丢帧→ Alarm + fallback）
 ├─ TruckStateProvider    更新牵引车+挂车运动状态（truck_state/）
 ├─ TrajectoryStitcher    轨迹拼接 / 判断 replan
 ├─ LeadVehicle / PlatoonInstruction / PatternFsm   编队状态更新
 ├─ ReferenceLineProvider 由 routing + em_lanes 生成参考线（pnc_map/，异步线程）
 ├─ Frame::Init           构建 ReferenceLineInfo 列表、障碍物、决策上下文
 ├─ Plan()  PatternManager → Pattern::Process
 │    └─ Pattern(=ScenarioManager 子类) 场景状态机 → Scenario::Process
 │         └─ Scenario 的 Stage 状态机 → Stage::Process
 │              └─ Stage 按 stage_config 顺序跑 Task 流水线(ProcessTaskOnReferenceLine)
 └─ FillPlanningPb        回填 ADCTrajectory（决策/车身信号/编队状态/estop）
                          任一步失败 → GenerateFallbackTrajectory（沿用上帧 / estop）
```

- **Pattern（顶层驾驶模式，`patterns/`）**：`autonomy`(L4 自动驾驶) / `l2_plus`(L2+) / `platoon`(编队)。`Pattern` 继承 `ScenarioManager`，本身是「在若干 scenario 间切换」的状态机；`PatternManager` 依据 `PatternFsm`（由 `platoon_state`/`lead_vehicles` 驱动）选当前 pattern。
- **Scenario（工况，`scenarios/`）**：`lane_follow` `ramp` `emergency_stop` `emergency_pull_over` `vehicle_follow` `adaptive_cruise` `integrated_cruise` `interactive` `platoon` `platoon_toll_gate`。由 `ScenarioFactory` 创建；切换逻辑写在各 Pattern 的 `Process`（如 `autonomy_pattern.cc` 的 `switch(scenario_type)`，默认 `LANE_FOLLOW`）。
- **Stage（阶段，各 scenario 目录 `stage_*.cc`）**：如 `emergency_pull_over` = standby/approach/slow_down/lane_change。`Stage::Process` 调 `ProcessTaskOnReferenceLine` 顺序执行 `task_list_`，返回 `NEXT/FINISHED` 触发阶段跳转。
- **Task（`tasks/`）**：`TaskFactory` 注册，`stage_config.pb.txt` 里 `task_type` 列表决定某 stage 跑哪些、什么顺序；分 **deciders**（决策）与 **optimizers**（优化）。

### Planning 任务流水线（以 lane_follow 为例，Apollo 路径-速度解耦）
`LATERAL_SHIFT_DECIDER → LANE_BORROW_DECIDER → PATH_BOUND_DECIDER → PATH_OPTIMIZER → PATH_DECIDER → ST_GRAPH_DECIDER → SPEED_DECIDER → SPEED_OPTIMIZER`

**Deciders（`tasks/deciders/`）**
- `lateral_shift_decider`：横向偏移决策（借道/避让微调）。
- `lane_borrow_decider`：借道决策。
- `path_bound_decider`：生成 SL 路径边界（含后处理，`docs/planning/PathBoundDecider后处理设计文档`）。
- `path_decider`：对路径障碍物做 nudge/stop/ignore 决策。
- `st_graph_decider`：ST 图构建 —— `st_boundary_mapper`（障碍物投影 ST）+ `speed_limit_decider`（限速）。
- `speed_decider`：ST 图动态规划（`gridded_path_time_graph` + `dp_st_cost` + `kinematics_model` + `feasible_region`）。
- `eudm`：**EUDM/EPSILON 式交互式行为决策**（`dcp_tree` 语义动作树 + `forward_simulation` 前向仿真 + `key_vehicles` 关键车辆 + `safe_checker` 安全校验 + `controller`/`applicable`/`sorce`）；用于 `interactive`/`integrated_cruise`。

**Optimizers（`tasks/optimizers/`）**
- `path_optimizer`：QP 路径优化，多模型可选 —— `truck_model_optimizer`(_osqp) / `mass_point_model_optimizer`。
- `speed_optimizer`：分段 jerk 速度优化 —— `piecewise_jerk_osqp` / `piecewise_jerk_phralm`。
- `trajectory_optimizer`：轨迹级优化。
- `multi_candi_traj_optimizer`：多候选轨迹**联合时空优化 —— ADMM-iLQR**（`admm_ilqr_solver` + `bicycle_model` + `cost_function` + `constraint_projection`），局部控制器 IDM + PurePursuit，`trajectory_evaluator` 选优。

### 编队 platooning（一等公民）
`platoon/`：`lead_vehicle`(前车/头车) `follow_vehicle`(跟随车) `target_vehicle`(目标车) `platoon_instruction`(头车指令：变道/灯光/雨刮/鸣笛/EPB/急停)。输入含 `platoon_state`、`v2v_localization`(V2V 定位)、`lead_vehicles`。`PatternFsm`(`patterns/pattern_fsm.*`) 管编队/自动模式切换；场景 `platoon`（`platoon_follow`/`platoon_autonomous_follow` stage）与 `platoon_toll_gate`（收费站 creep/stop）。`FillVehicleSignal`/`FillIptsFunctionMode` 把编队指令翻译成车身信号与功能模式。

### pnc_map（轻地图 / 参考线）
`planning/pnc_map/`：`reference_line_provider`(异步线程生成参考线) + `topology_cognition`(拓扑认知) + `data_pool`。参考线来自 **routing + em_lanes（感知车道线）**，非重型高精地图。

## Control（`modules/control/`）
`Control::Proc`：`pre_processor_.Proc`(轨迹/坐标预处理) → `VehicleMotionControl`(`scenario_manager_` 选场景 → `Scenario::Process` 跑控制 task) → `post_processor_.Proc`(后处理/限幅/滤波) → `diagnosis_.Proc`(`control_diagnosis` 告警)。`DependencyInjector` 贯穿共享状态。
控制 Task（`tasks/`，`TaskFactory` 注册）：`MPC_OPTIMIZER` / `MPC_SL_OPTIMIZER`（模型预测控制，设计见 `docs/control/06、08、12`）、`LAT_CONTROLLER` / `LON_CONTROLLER`、`WHEEL_TORQUE_OPTIMIZER`(轮扭矩)、`STEER_ANGLE_OPTIMIZER`(转角)、`MASS_IDENTIFICATION`(整车质量在线辨识，Kalman)。辅助：`leadlag_controller`、`kalman_filter`、`trajectory_generator`(五次多项式 `quintic_polynomials_planner`)。设计文档全套在 `docs/control/`。

## Safety（`modules/safety/`，独立安全层）
与规划解耦的独立安全冗余，输出 `pnc::SafetyOutput`(RiskLevel)：
- `lon_safety`：纵向安全（AEB 式），带 inhibit 条件位域（车速/挡位/EBS/门/安全带/横摆/转角/转向灯…）。
- `locp_controller`：横向防碰撞/保持（`locp_state_machine`/`locp_lane_manager`/`ltcp_manager`/`cascade_pid`/`trajectory_planner`）。`eaes_controller`：自动紧急转向 AES（`eaes/MotionPlanner`/`ObjectsExtract`/`PID_SteerAng_Control`）。`elk_controller`：紧急车道保持。`lat_safety`：横向安全。
- `safety_arbitrator`：仲裁各安全控制器输出（纵/横向控制权、风险等级）。
- 注：`safety.h` 当前实际启用 `lon_safety_`+`locp_`+`eaes_`+`safety_arbitrator_`，`lat_safety`/`elk` 已注释（以代码为准）。

## Safety_monitor（`modules/safety_monitor/`）
只读监控，检查规划轨迹与车身状态并报风险：`CheckPlanningTrajectory`、`CheckOccPlanningTrajectory`、`CheckPlanningPlannerSway`(画龙)、`CheckPlanningPlannerCrosslane`(压线)、`CheckInsufficientBrakingCapacity`、`CheckSlipperyRoadCondition`、`CheckVehicleRolloverCondition`(侧翻)、`CheckVehicleDriftingCondition`(漂移)。多为「连续 N 帧计数 → 触发」的时序判据。

## Common（`modules/common/`）
- `truck_state/`(`truck_model` 牵引车+挂车运动学、`truck_state_provider` 单例) + `truck_config/`(`truck_config_provider` 单例，车型参数) —— 本平台是**半挂卡车**。

## 代码风格与约定
- **血统**：整体 **Apollo 血统**（DAG/Component、Scenario-Stage-Task、AINFO 日志、gflags、proto 配置），在其上做卡车 + 编队定制。
- **文件头**：每个源文件顶部 `Copyright 2023 The DeepWay Authors. All Rights Reserved.` 版权块。
- **命名空间**：算法类在 `deepway::planning` / `deepway::control` / `deepway::safety`；proto/公共类型多在 `pnc::`。
- **Google C++ Style**：2 空格缩进；类型/函数 `PascalCase`、局部变量 `snake_case`、成员变量后缀下划线（`frame_`、`internal_`、`config_`）；头文件 `#ifndef MODULE_PATH_FILE_H_` guard；`.h`/`.cc` 成对，单测 `*_test.cc`。
- **生命周期**：`Init(config)` + `Process()`/`Proc()`。工厂 + 注册表（`TaskFactory`/`ScenarioFactory`）；**配置驱动**（`.pb.txt` 文本 proto 决定 pattern/scenario/stage/task 的组合与开关 `enabled`）。
- **单例**：`XXX::Instance()`（`LeadVehicle`、`PatternFsm`、`PlatoonInstruction`、`Alarm`、`AlarmReporter`、`TruckStateProvider`、`TruckConfigProvider`）。
- **日志**：Apollo/glog 宏 `AINFO/AWARN/AERROR/ADEBUG` + `VLOG`；分模块 logger 与级别见「日志」节（`.module` + `planning.conf` glog flags）。
- **参数**：gflags `FLAGS_xxx`，定义在各模块 `*_gflags.cc`（`planning_gflags`/`control_gflags`/`safety_gflags`/`global_gflags`），启动值在 `conf/.../*.conf`。
- **共享状态**：输入聚合走 `LocalView`(字段级 `shared_mutex`)；跨帧/跨 task 状态走 `PlanningInternal`(planning) / `DependencyInjector`(control)。
- **错误处理**：`Alarm`/`ErrorType` 累积错误码；planning 任一环节失败即 `GenerateFallbackTrajectory`（沿用上帧或 estop），不抛异常。

## 编译
- X86 全量：`./build.sh -a`
- X86 增量（日常改动，推荐）：`./build.sh -q -a -t Debug`
- arm：`./build.sh -J -a`（并行 `-J -a -j`，指定核数 `-J -a -j8`）
- 拉依赖：`./download_deps.sh`（x86）/ `./download_deps.sh -J`（aarch64/J6M）
- `pnc_build_x86.sh`：把 `version.json` 的 `skip_thirdparty:"true"` 改 `"false"` 再跑 `./build.sh -qpa`，正常退出保留修改、异常退出还原。
- **坑：勿用 `./build.sh -qm <mod>` 单模块编译**。传模块名（如 `planning`）时脚本走 `build_single_module_direct` 的 Strategy 2，用 `cmake ... /workspace/modules` 重配已有缓存（缓存 `CMAKE_HOME_DIRECTORY=/workspace`，全量构建 `pnc.sh` 以 `${PROJECT_ROOT_DIR}` 配置），触发 CMake 源目录不匹配而失败；**失败后 `check_result` 收到非 0 返回会 `rm -rf output/` 再退出——这才是 `output/` 被清空的真正原因（不是 `init_build_env`）**。只编单目标改用：
  ```bash
  cd /workspace/build/pavaro_alog/build
  cmake --build . --target <target> -- -j5
  # 再手动 cp build/pavaro_alog/build/modules/<mod>/lib*.so.<ver> -> output/acu-linux-x86_64/debug/pnc/lib/
  ```
- 构建缓存：`/workspace/build/pavaro_alog/build`（`build` → `build_acu-linux-x86_64` 软链）。CMake 目标名（`cmake --build . --target help` 可列全）：`pnc_common`/`pnc_proto`/`planning_component`/`control_component`/`safety_component`/`safety_monitor_component`/`planning_debug_tool_component`。

## 仿真回放
- 启动：`./logsim.sh -b <ebag> -p`；`logsim_web.sh` 参数相同，另有 `--slave`（从板角色）、`--loop false`、`--no-nginx`（排查时固定加）
- 参数：`-b <ebag>` `-s <秒(jump_from_start)>` `-p`(planning) `-c`(control) `-safe`(safety+safety_monitor) `-d`(rviz planning debug) `--clean-extra`
- `logsim.sh` 行为：
  - 启动清空 `output/.../pnc/log/*`。
  - `-b`：sed 改 `conf/pnc/simulator/simulator_play_ebag.config` 的 `ebag_name`（已验证生效）。
  - `-p/-c/-safe`：取消 `dag/test_planning.dag` 对应 `module` 行注释 + 取消 `simulator_play_ebag.config` 对应 `filter_topics` 注释。只取消注释、不重新注释；正常退出保留修改删 `.bak`，异常退出（pavaro 非 0 退出）从 `.bak` 还原全部配置并 `pkill pavaro_bridge/rviz2`。因此"没加 -p 但 DAG 里模块仍未注释"是上次遗留的正常现象。
  - 另起终端跑 `pavaro_bridge`+`rviz2`（需 gnome-terminal/terminator）；退出时 `clean_stale_shm` 清 `/dev/shm/fastrtps_*`、`/dev/shm/pavaro_inter*`。Ctrl+C 由 trap 处理。

## 日志
- 位置：`output/acu-linux-x86_64/debug/pnc/log/`，前缀 `pnc`。单进程多 logger 分文件：`pnc.log` `pnc.planning.log` `pnc.control.log` `pnc.safety.log` `pnc.safety_monitor.log` `pnc.DEBUG_TOOL.log` `pnc.PlayEbag.log`，各配对 `.log_ERROR`。由 `dag/test_planning.dag` 的 `log { dir:"./log" prefix:"pnc" }` 配置（`./log` 基于 `PAVARO_HOME_DIR` 解析）。
- 级别：
  - 全局：`dag/test_planning.dag` → `log { level:INFO console:false size:10 number:300 }`
  - planning logger：`module/planning.module` → `log{name:"pnc" level:INFO filesink:true}`、`log{name:"planning" level:INFO filesink:true}`（`filesink:true`=写文件，`console:false`=不进终端）
  - planning glog flags：`conf/pnc/planning/planning.conf` → `--minloglevel=3`(0=INFO 1=WARNING 2=ERROR 3=FATAL，越小越多)、`--v=4`(VLOG 调试，越大越多)、`--alsologtostderr=0`、`--stderrthreshold=3`
  - `logsim.sh` 不改 `planning.conf`/`planning.module`，直接编辑即生效。

## 产出目录
```
output/acu-linux-x86_64/debug/pnc/   # acu-linux-x86_64=平台, debug=构建类型(release 用 .../release/pnc)
├── lib/     # 各模块 .so
├── module/  # .module 描述(DAG 引用, 指向 .so)
├── bin/     # pavaro 等
├── conf/ dag/ proto/ message/
```
模块 → 产物（`modules/` → `lib/` → `module/*.module`）：

| modules/ | lib/ | .module |
|---|---|---|
| planning | libplanning_component.so | planning.module |
| control | libcontrol_component.so | control.module |
| safety | libsafety_component.so | safety.module |
| safety_monitor | libsafety_monitor_component.so | safety_monitor.module |
| common | libpnc_common.so + libpnc_proto.so | 无(被各组件链接) |
| simulator | libplanning_debug_tool_component.so | debug_tool.module |
| configs | 无 | 装到 conf/ |
| devops | 无 | 构建/CI 脚本（git 子模块，见「产出目录」下） |
| build-special | 无 | 特殊构建输入（proto 等），不产 .so |

- `libplay_ebag.so`/`libsim_time.so`/`librecord_ebag.so`/`libslice_ebag.so`（pnc_play_ebag.module 用）是预编译框架依赖，从 `thirdparty/dependency` 拷入 `lib/`，非源码所编。
- 关系链：`test_planning.dag` → `module/*.module` → `library:"libXXX_component.so"` → `lib/` 加载 → `bin/pavaro` 挂载运行。
- `output/lib/*.so` 是真实文件拷贝（非软链），版本后缀取 `version.json` 的 version（即 `libXXX.so.<version>`，`.so`/`.so.0.1` 软链指向它）。pavaro `LD_LIBRARY_PATH` 由 `setup.bash` 设为 `output/.../pnc/lib:.../pnc/lib/demo`。交叉编译产出在 `output/j6m-linux-aarch64/...`。

## 排查经验
- **重复 topic/ rviz 闪烁**：两类根因分开查。
  - ①残留发布者：`pgrep -x pavaro`（**别用 `pgrep -f pavaro`**，会把自己的命令行也算进去）看有无残留进程，`pkill -9 pavaro`；FastDDS 共享内存残留由 `clean_stale_shm` 清 `/dev/shm/fastrtps_*`、`/dev/shm/pavaro_inter*`。
  - ②bag 与 live 模块**双发布**：某 topic 同时被①bag 回放录制值 + ②启用的 live 模块实时产出，且该 topic **没登记进 `filter_topics`** → rviz 在两份数据间跳变 → 闪烁。排查=`bag内容 ∩ live发布 ∩ 未过滤` 求交集：`strings <ebag> | grep -oE '/(pnc|debug_tool)[\w/]*' | sort -u` 得 bag topic；`grep -rhoE '"/(pnc|debug_tool)[\w/]*"' modules/simulator/debug_tool` 得 live 发布 topic；两者交集里凡不在 `filter_topics` 的即嫌疑。修法=把这些 topic 补进 `simulator_play_ebag.config` 的 `filter_topics`（源 `modules/configs/...` + output 副本都改；改 output 立即生效、改源保证重编不回退）。已知易漏：`/pnc/debug_marker`、`/pnc/control/predicted_trajectory_topic`。注意 `-b` 单跑不会重新注释 DAG，上次 `-p/-c` 启用的模块仍在 live 发布。
- **RVIZ 弹出即退 = pavaro 崩溃**：看 `output/.../pnc/log/pnc_*.log_ERROR` 搜 `receive signal:`（11=SIGSEGV）。注意异常退出后 `ebag_name` 会被还原成旧值，不代表 `-b` 没生效。`ulimit -c` 默认 0 无 core，需定位先 `ulimit -c unlimited`。

## Git 归档约定（2026-12-10 起）

- 归档远程：`github` = git@github.com:iswangyifan/pnc_develop_pavaro.git（SSH 已认证）。公司 GitLab `origin` 不自动推。
- **每轮开发完成并验证后（单测/预览测试/端到端按改动面跑），立即 commit + push 到 github 当前工作分支**，不等里程碑。提交信息描述实际变化与验证结果，不加 AI 署名。
- 工作分支：`feature/trigger-p2b`（自归档点 `archive/trigger-p2a-20261209` = 631f3c45 起）。里程碑打 tag（如 `archive-p2a-20261209`）并推 tag。
- 暂存只加本轮改动路径，不 `git add -A`；排除 build/、dependency/、thirdparty/、outputs 下 runtime/_software/二进制、>100MB telemetry（inputs/planning.jsonl）、*.so。backups/ 源码备份与 truth.jsonl 留证随轮提交。
- 回溯：`git diff github/<branch> -- <路径>` 看改动；`git checkout github/<branch> -- <路径>` 单文件回滚。

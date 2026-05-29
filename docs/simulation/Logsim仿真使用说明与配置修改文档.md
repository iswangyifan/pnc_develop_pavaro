# Logsim 仿真使用说明与配置修改文档

## 目录

1. [概述](#1-概述)
2. [前置条件](#2-前置条件)
3. [脚本整体流程](#3-脚本整体流程)
4. [命令行参数详解](#4-命令行参数详解)
5. [涉及的配置文件详解](#5-涉及的配置文件详解)
6. [模块架构说明](#6-模块架构说明)
7. [使用示例](#7-使用示例)
8. [配置修改指南](#8-配置修改指南)
9. [故障排查](#9-故障排查)

---

## 1. 概述

`logsim.sh` 是 PnC（Planning & Control）系统的**数据回放仿真**启动脚本，位于：
```
asw/swcs/algorithm/pnc/logsim.sh
```

该脚本的核心功能是：基于历史录制的 ebag 数据包，重放传感器及车辆状态数据，驱动 planning、control、safety 等算法模块在离线环境下运行，配合 rviz2 可视化工具，实现对算法的回放验证与调试。

### 关键特性

- **自动配置管理**：脚本会在运行前自动修改相关配置文件，退出时自动还原（异常退出时也会通过 `trap` 和退出码检测还原）
- **备份与还原机制**：每次修改配置前都会创建 `.bak` 备份文件，确保原始配置不丢失
- **多终端协同**：自动启动 pavaro_bridge（ROS2 桥接）和 rviz2（可视化）的额外终端
- **进程清理**：退出时自动清理 data_recorder、pavaro_bridge、rviz2 等子进程

---

## 2. 前置条件

### 2.1 编译环境

执行 logsim 仿真前需要完成编译和第三方库安装：

```bash
# 进入 pnc 目录
cd asw/swcs/algorithm/pnc

# 执行 x86 编译
./pnc_build_x86.sh
```

编译成功后，`output/acu-linux-x86_64/pnc/bin/` 下会出现 `pavaro` 及相关可执行文件。

### 2.2 目录结构要求

脚本期望的目录结构（编译产物）：

```
output/acu-linux-x86_64/
├── debug/
│   └── pnc/
│       ├── bin/
│       │   └── pavaro                    # 主程序
│       ├── conf/
│       │   └── pnc/
│       │       └── simulator/
│       │           ├── simulator_play_ebag.config   # 回放配置
│       │           └── simulator.conf               # 模拟器参数
│       ├── dag/
│       │   └── test_planning.dag         # DAG 模块编排
│       └── message/
│           └── message_buffer.config     # 消息缓冲区配置
└── pnc/
    ├── setup.bash                        # 环境配置脚本
    └── log/                              # 日志输出目录
```

### 2.3 依赖的外部资源

| 资源 | 说明 | 路径 |
|------|------|------|
| `whitelist.xml` | FastRTPS 网络白名单配置 | `/workspace/whitelist.xml` (容器内) |
| `debug_tool_new/setup.bash` | debug_tool 的 ROS2 环境 | `/workspace/debug_tool_new/setup.bash` |
| `config.rviz` | rviz2 显示配置文件 | `/workspace/config.rviz` |
| `pavaro-ros2-bridge` | ROS2 桥接节点 | 通过 `ros2 run` 启动 |
| `gnome-terminal` 或 `terminator` | 终端模拟器 | 系统级依赖 |

### 2.4 ebag 数据准备

如果有多段 ebag 数据需要合并：

```bash
./merge_ebag.sh -b bag/<数据目录>/
```

---

## 3. 脚本整体流程

`logsim.sh` 的执行分为以下几个阶段：

### 阶段一：日志清理
```bash
rm -rf output/acu-linux-x86_64/pnc/log/*
```
清除上一次运行的日志文件。

### 阶段二：环境初始化
```bash
source output/acu-linux-x86_64/pnc/setup.bash
```
加载编译产物的环境变量，使 `pavaro` 等可执行文件及动态库路径可用。

### 阶段三：配置修改（按参数）

根据命令行参数，对以下配置文件进行针对性修改：

| 参数 | 修改的配置 | 修改内容 |
|------|-----------|---------|
| （默认） | `message_buffer.config` | 注释 `allow_addrs`，添加 `history : 1` |
| `-b` | `simulator_play_ebag.config` | 设置 `ebag_name` 字段 |
| `-s` | `simulator_play_ebag.config` | 设置 `jump_from_start` 字段 |
| `-p` | `test_planning.dag` + `simulator_play_ebag.config` | 启用 planning 模块，取消 planning 话题过滤 |
| `-c` | `test_planning.dag` + `simulator_play_ebag.config` | 启用 control 模块，取消 control 话题过滤 |
| `-safe` | `test_planning.dag` + `simulator_play_ebag.config` | 启用 safety 模块，取消 safety 话题过滤 |
| `-d` | `simulator.conf` | 启用 planning debug 可视化 |

每次修改前，脚本会自动备份原文件（`.bak` 后缀）。

### 阶段四：启动辅助进程

1. 检测系统中可用的终端模拟器（`gnome-terminal` 或 `terminator`）
2. 在新终端中启动 `pavaro_bridge`（ROS2 桥接）和 `rviz2`（可视化）

启动的临时脚本内容：
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/whitelist.xml
export ROS_HOME=~/.ros
source /workspace/debug_tool_new/setup.bash
ros2 run pavaro-ros2-bridge pavaro_bridge &
rviz2 -d /workspace/config.rviz &
```

### 阶段五：启动主程序
```bash
./output/acu-linux-x86_64/debug/pnc/bin/pavaro -c dag/test_planning.dag
```

### 阶段六：退出处理

- **Ctrl+C (SIGINT)**：触发 `trap` 处理器，等待 pavaro 自然退出后还原所有配置
- **异常退出（exit code ≠ 0）**：自动还原所有被修改的配置文件
- **正常退出（exit code = 0）**：保留修改，仅删除备份文件
- 退出时清理残留的 `data_recorder`、`pavaro_bridge`、`rviz2` 进程

---

## 4. 命令行参数详解

| 参数 | 说明 | 示例 |
|------|------|------|
| `-b <路径>` | 指定 ebag 数据文件路径（绝对路径或相对路径） | `-b bag/a.ebag` |
| `-s <秒数>` | 从指定秒数开始回放（正整数） | `-s 30` |
| `-p` | 启用 **Planning（规划）** 模块 | `-p` |
| `-c` | 启用 **Control（控制）** 模块 | `-c` |
| `-safe` | 启用 **Safety（安全）** 模块（含 safety_monitor） | `-safe` |
| `-d` | 启用 **Planning 调试可视化**（rviz planning debug） | `-d` |
| `--clean-extra` | 退出时自动清理额外的终端进程（rviz2、bridge） | `--clean-extra` |

参数可以组合使用，例如：
```bash
# 同时启用 planning 和 control，并指定 ebag 文件
./logsim.sh -b bag/a.ebag -p -c
```

---

## 5. 涉及的配置文件详解

### 5.1 simulator_play_ebag.config

**路径**：`output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator_play_ebag.config`

**源码**：`modules/configs/simulator/simulator_play_ebag.config`

**用途**：控制 ebag 数据回放行为，包括数据源、播放速度、起始位置、话题过滤等。

```protobuf
player {
    ebag_name : "/workspace/a.ebag"     # ebag 文件路径（由 -b 参数修改）
    sim_conf {
        enable : true                   # 仿真配置开关
        interval : 10                   # 仿真间隔（ms）
    }
    looping : true                      # 是否循环播放
    jump_from_start : 0                 # 从第几秒开始播放（由 -s 参数修改）
    play_speed : 1.0                    # 播放速度倍率
    filter_topics : [                   # 需要过滤（不播放）的话题列表
        "Frequency/Slave0",
        "Frequency/Master0",
        "Latency/Slave0",
        "Latency/Master",
        "/SERVICE/SetParameter_REQ",
        "/SERVICE/SetParameter_RES",
        "/SERVICE/GetParameter_REQ",
        "/SERVICE/GetParameter_RES",
        "/debug_tool/chassis_overlay",
        "/debug_tool/control_overlay",
        "/debug_tool/perception/viz/object",
        "/debug_tool/planning_overlay",
        "/debug_tool/prediction/viz/traj",
        "/debug_tool/safety_control_overlay",
        "/debug_tool/safety_monitor_overlay",
        "/debug_tool/viz/ego_model",
        "/debug_tool/viz/ego_planning_loop_model",
        "/debug_tool/viz/em_lanes",
        "/debug_tool/viz/lead_vehicle_model",
        "/debug_tool/viz/origin_planning_debug",
        "/debug_tool/viz/planning_debug",
        "/debug_tool/viz/routing",
        "/debug_tool/viz/routing_array",
        "/debug_tool/viz/vld",
        # "/pnc/planning",               # 由 -p 参数取消注释
        # "/pnc/ref_lines",              # 由 -p 参数取消注释
        # "/pnc/control",                # 由 -c 参数取消注释
        # "/pnc/control_debug",          # 由 -c 参数取消注释
        # "/pnc/safety_control",         # 由 -safe 参数取消注释
        # "/pnc/safety_monitor",         # 由 -safe 参数取消注释
        ""
    ]
    terminal_enable : true               # 终端交互开关（空格暂停/继续）
    max_cache_size : 200000000           # 最大缓存大小（字节）
    max_msg_size : 2000                  # 最大消息大小
    max_waite_time : 2                   # 最大等待时间（秒）
}
```

**关键配置项说明**：

| 字段 | 类型 | 说明 |
|------|------|------|
| `ebag_name` | string | ebag 数据源路径，由 `-b` 参数动态修改 |
| `looping` | bool | 播放完毕后是否循环 |
| `jump_from_start` | int | 跳过开头的秒数，由 `-s` 参数动态修改 |
| `play_speed` | float | 播放倍速，1.0 为正常速度 |
| `filter_topics` | list | 过滤的话题列表，算法模块启用时需要取消对应话题的注释 |
| `terminal_enable` | bool | 是否启用终端交互（空格暂停/继续） |
| `max_cache_size` | int | 缓存上限（字节），约 200MB |

### 5.2 test_planning.dag

**路径**：`output/acu-linux-x86_64/debug/pnc/dag/test_planning.dag`

**源码**：`dag/test_planning.dag`

**用途**：定义仿真运行时的**模块编排**（DAG = Directed Acyclic Graph），决定哪些模块被加载。

```protobuf
modules {
    module : "module/base/health_master.module"    # 健康管理主节点
    module : "module/planning.module"               # 规划模块
    module : "module/control.module"                # 控制模块
    module : "module/safety.module"                 # 安全模块
    module : "module/safety_monitor.module"         # 安全监控模块
    module : "module/debug_tool.module"             # 调试工具模块
    module : "module/base/sim_time.module"          # 仿真时间模块
    module : "module/pnc_play_ebag.module"          # ebag 回放模块
}

messages {
    message : "message/message_buffer.config"       # 消息缓冲区配置
}

executor {
    thread_pool_size : 30                           # 默认线程池大小
}

executor {
    group_name : "pnc"                              # PNC 线程组
    thread_pool_size : 12
    nice : -1
}

executor {
    group_name : "pnc"                              # PNC 线程组（第二组）
    thread_pool_size : 10
    nice : -1
}

time_type : TIMESTAMP_US                            # 时间类型：微秒时间戳

topology {
    enable_remote : true                            # 启用远程拓扑发现
}

broker {
    inter_type : COMM_RTPS                          # 内部通信：RTPS
    remote_type : COMM_RTPS                         # 远程通信：RTPS
}

log {
    dir : "./log"                                   # 日志目录
    prefix : "pnc"                                  # 日志前缀
    level : INFO                                    # 日志级别
    console : false                                 # 是否输出到控制台
    size : 10                                       # 单日志文件大小（MB）
    number : 300                                    # 最大日志文件数
}
```

**DAG 模块说明**：

| 模块 | 对应源码 | 功能 |
|------|---------|------|
| `health_master.module` | 健康管理主节点 | 监控各模块健康状态 |
| `planning.module` | `libplanning_component.so` | 路径规划（PlanningNode） |
| `control.module` | `libcontrol_component.so` | 车辆控制（ControlNode） |
| `safety.module` | `libsafety_component.so` | 安全校验（SafetyNode） |
| `safety_monitor.module` | `libsafety_monitor_component.so` | 安全监控（SafetyMonitorNode） |
| `debug_tool.module` | `libplanning_debug_tool_component.so` | 调试工具/可视化 |
| `sim_time.module` | 仿真时间模块 | 管理仿真时钟 |
| `pnc_play_ebag.module` | `libplay_ebag.so` | ebag 回放引擎（PlayEbag） |

### 5.3 message_buffer.config

**路径**：`output/acu-linux-x86_64/debug/pnc/message/message_buffer.config`

**注意**：该文件为**编译生成**，源码仓库中不直接存在。

**脚本修改内容**：

1. **注释 `allow_addrs`**：禁用地址白名单限制（允许接收所有来源的消息）
   ```
   #allow_addrs : "172.16.4.20"   # 注释掉此限制
   ```
2. **添加 `history : 1`**：设置消息历史记录深度为 1（只保留最新一条）

### 5.4 simulator.conf

**路径**：`output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator.conf`

**源码**：`modules/configs/simulator/simulator.conf`

**用途**：模拟器的运行时参数（命令行参数形式）。

**当前内容**：
```
--alsologtostderr=1
--colorlogtostderr=1
--minloglevel=0
--use_utm_coordinate=false
```

**脚本修改**（`-d` 参数）：将 `--enable_rviz_planning_debug=false` 改为 `--enable_rviz_planning_debug=true`，启用 planning 的 rviz 调试可视化。

> **注意**：当前源码中的 `simulator.conf` 不包含 `--enable_rviz_planning_debug` 配置项，该配置可能在编译生成版本中由构建系统注入。如果编译产物中也没有此项，`-d` 参数会跳过修改并给出警告。

### 5.5 关联的系统级配置

#### whitelist.xml（FastRTPS 网络配置）

**路径**：`/workspace/whitelist.xml`（容器内），源码位于 `asw/swcs/algorithm/pnc/whitelist.xml`

```xml
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>CustomUdpTransport</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList>
          <address>127.0.0.1</address>      <!-- 本地回环 -->
          <address>172.17.0.1</address>      <!-- Docker 网桥 -->
        </interfaceWhiteList>
      </transport_descriptor>
    </transport_descriptors>
  </profiles>
</dds>
```

用于限制 DDS/FastRTPS 通信的网卡接口范围，确保消息只在本地和 Docker 网络内传输。

#### config.rviz（rviz2 可视化配置）

**路径**：`/workspace/config.rviz`（容器内），源码位于 `asw/swcs/algorithm/pnc/config.rviz`

定义了 rviz2 的可视化面板布局和显示内容，包括：
- EgoModel（自车模型）
- Prediction（预测轨迹）
- Perception（感知目标）
- Destination（目标点）
- Planning Refline（规划参考线）
- Chassis Text（底盘信息叠加）
- SimulationPanel（仿真控制面板）
- SafetyControl/SafetyMonitor（安全模块显示）

---

## 6. 模块架构说明

### 6.1 运行时模块关系

```
┌──────────────────────────────────────────────────────────┐
│                    pavaro 主进程                          │
│                                                          │
│  ┌──────────────┐  ┌──────────────┐  ┌───────────────┐  │
│  │ pnc_play_ebag│  │ health_master│  │  sim_time     │  │
│  │ (ebag回放)   │  │ (健康管理)   │  │  (仿真时钟)   │  │
│  └──────┬───────┘  └──────────────┘  └───────────────┘  │
│         │ 发布原始话题                                     │
│         ▼                                                │
│  ┌──────────┐  ┌──────────┐  ┌──────────────────────┐   │
│  │ planning │  │ control  │  │ safety + safety_monitor│  │
│  │ (规划)   │──▶ (控制)   │  │ (安全校验)            │   │
│  └──────────┘  └──────────┘  └──────────────────────┘   │
│         │                                                │
│         ▼                                                │
│  ┌──────────────┐                                        │
│  │ debug_tool   │  (调试可视化数据生成)                   │
│  └──────────────┘                                        │
└──────────────────────────────────────────────────────────┘
         │                          │
         │ DDS/RTPS                 │ DDS/RTPS
         ▼                          ▼
┌─────────────────┐    ┌─────────────────────────────┐
│ pavaro_bridge   │    │         rviz2               │
│ (ROS2桥接)      │    │  (可视化显示)               │
│ 转换DDS→ROS2    │    │  显示规划/控制/安全结果     │
└─────────────────┘    └─────────────────────────────┘
```

### 6.2 各模块详细介绍

#### Planning 模块（planning.module）

- **库文件**：`libplanning_component.so`
- **节点类**：`PlanningNode`
- **调度组**：`pnc`（线程优先级 nice=-1）
- **配置目录**：`conf/pnc/`
- **功能**：路径规划、速度规划、行为决策

#### Control 模块（control.module）

- **库文件**：`libcontrol_component.so`
- **节点类**：`ControlNode`
- **调度组**：`pnc`
- **配置目录**：`conf/pnc/`
- **功能**：轨迹跟踪控制、MPC 优化

#### Safety 模块（safety.module + safety_monitor.module）

- **safety**：`SafetyNode`（安全校验），调度组 `safety`
- **safety_monitor**：`SafetyMonitorNode`（安全监控），调度组 `safety`
- **功能**：安全边界检查、紧急状态监控

#### Debug Tool 模块（debug_tool.module）

- **库文件**：`libplanning_debug_tool_component.so`
- **节点类**：`DebugTool`
- **调度组**：`debug_tool`
- **功能**：生成 rviz2 可视化所需的 Marker 数据

#### ebag 回放模块（pnc_play_ebag.module）

- **库文件**：`libplay_ebag.so`
- **节点类**：`PlayEbag`
- **功能**：读取 ebag 文件，按时间戳重放话题数据

---

## 7. 使用示例

### 7.1 基础回放（仅查看数据）

```bash
./logsim.sh -b bag/a.ebag
```
仅回放 ebag 数据，不启动任何算法模块。rviz2 中显示的是 ebag 中记录的原始 debug 数据。

### 7.2 指定起始时间回放

```bash
./logsim.sh -b bag/a.ebag -s 30
```
从 ebag 的第 30 秒开始回放。

### 7.3 规划仿真

```bash
./logsim.sh -b bag/a.ebag -p
```
启动 planning 模块，使用 ebag 中的感知/定位数据作为输入，运行规划算法，在 rviz2 中对比原始规划结果与算法实时计算结果。

### 7.4 控制仿真

```bash
./logsim.sh -b bag/a.ebag -c
```
启动 control 模块，使用 ebag 中的规划轨迹作为输入，运行控制算法。

### 7.5 安全仿真

```bash
./logsim.sh -b bag/a.ebag -safe
```
启动 safety 和 safety_monitor 模块。

### 7.6 规划 + 控制联合仿真

```bash
./logsim.sh -b bag/a.ebag -p -c
```
同时启动 planning 和 control 模块，形成完整的 PnC 链路。

### 7.7 启用 Planning 调试可视化

```bash
./logsim.sh -b bag/a.ebag -p -d
```
在规划仿真的基础上，额外启用 rviz planning debug 可视化。

### 7.8 全功能仿真

```bash
./logsim.sh -b bag/a.ebag -p -c -safe -d -s 10
```
从第 10 秒开始，启动 planning + control + safety 全部模块，并启用 debug 可视化。

### 7.9 播包交互操作

在 pavaro 运行过程中，可以使用以下键盘快捷键：

| 按键 | 功能 |
|------|------|
| 空格 | 暂停/继续播放 |
| ↑ | 加快播放速度 |
| ↓ | 减慢播放速度 |
| →（暂停状态下） | 逐帧前进 |

### 7.10 查看话题列表

在另一个终端中：

```bash
./cli_logsim.sh
```
该脚本加载环境并启动 CLI 通信模块，可用 `ros2 topic list` 查看当前活跃话题。

---

## 8. 配置修改指南

### 8.1 修改播放速度

编辑 `simulator_play_ebag.config`：

```diff
player {
-    play_speed : 1.0
+    play_speed : 2.0     # 2倍速播放
}
```

### 8.2 关闭循环播放

```diff
player {
-    looping : true
+    looping : false       # 播完即停止
}
```

### 8.3 调整日志级别

编辑 `test_planning.dag`：

```diff
log {
-    level : INFO
+    level : DEBUG          # 更详细的日志
+    console : true         # 同时输出到终端
}
```

### 8.4 调整线程池大小

```diff
executor {
-    thread_pool_size : 30
+    thread_pool_size : 50
}
```

### 8.5 修改仿真间隔

编辑 `simulator_play_ebag.config`：

```diff
sim_conf {
-    interval : 10
+    interval : 20          # 降低仿真频率（ms）
}
```

### 8.6 调整消息缓存

```diff
player {
-    max_cache_size : 200000000
+    max_cache_size : 500000000   # 增大缓存到 500MB
}
```

### 8.7 在 filter_topics 中添加/移除过滤话题

如果需要回放时不播放某些话题（减少带宽和计算量），将其添加到 `filter_topics`；如果需要播放某个话题，将其注释掉或从列表中移除。

```diff
filter_topics : [
    "Frequency/Slave0",
+   "/some/unwanted/topic",        # 新增需要过滤的话题
-   # "/pnc/planning",              # 取消注释以启用 planning 话题
    ""
]
```

### 8.8 配置持久化修改 vs 临时修改

- **持久化修改**：直接编辑源码配置文件（`modules/configs/`、`dag/` 等），然后重新编译
- **临时修改**：利用 `logsim.sh` 的命令行参数，脚本会自动修改并退出时还原
- **手动持久化**：直接编辑 `output/` 下的编译产物，但下次编译会被覆盖

### 8.9 修改 simulator.conf

在 `modules/configs/simulator/simulator.conf` 中添加或修改参数：

```diff
--alsologtostderr=1
--colorlogtostderr=1
--minloglevel=0
--use_utm_coordinate=false
+--enable_rviz_planning_debug=true     # 默认启用 planning debug
```

---

## 9. 故障排查

### 9.1 常见问题

| 问题 | 可能原因 | 解决方案 |
|------|---------|---------|
| `pavaro` 找不到 | 未编译或环境未加载 | 执行 `./pnc_build_x86.sh` 编译，确认 `output/` 下存在 `pavaro` |
| rviz2 无法启动 | 未安装 rviz2 或 ROS2 环境未配置 | 确认容器内 `source debug_tool_new/setup.bash` 可正常执行 |
| 终端模拟器不存在 | 系统未安装 gnome-terminal/terminator | 手动在新终端中启动 bridge 和 rviz2 |
| `ebag_name` 替换失败 | 配置文件格式与预期不同 | 检查 `simulator_play_ebag.config` 中 `ebag_name` 字段的格式 |
| 配置文件修改后未生效 | 修改了源码而非编译产物 | 确保修改的是 `output/` 下的文件，或修改源码后重新编译 |
| 进程残留 | 异常退出未清理 | 手动执行：`pkill -f pavaro; pkill -f pavaro_bridge; pkill -f rviz2` |

### 9.2 手动还原配置

如果脚本异常中断导致配置未还原：

```bash
# 检查并手动还原备份文件
for f in output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator_play_ebag.config.bak \
         output/acu-linux-x86_64/debug/pnc/dag/test_planning.dag.bak \
         output/acu-linux-x86_64/debug/pnc/message/message_buffer.config.bak \
         output/acu-linux-x86_64/debug/pnc/conf/pnc/simulator/simulator.conf.bak; do
    if [ -f "$f" ]; then
        cp "$f" "${f%.bak}"
        rm -f "$f"
        echo "已还原: ${f%.bak}"
    fi
done
```

### 9.3 日志分析

仿真运行日志位于：
```
output/acu-linux-x86_64/pnc/log/
```

每个模块有独立的日志文件，命名格式为 `<prefix>_<pid>_<timestamp>.log`，可通过日志排查算法运行错误。

### 9.4 检查话题通信

```bash
# 加载环境后检查话题
./cli_logsim.sh
# 在 cli_logsim 终端中：
ros2 topic list        # 列出所有话题
ros2 topic echo /pnc/planning   # 查看特定话题内容
```
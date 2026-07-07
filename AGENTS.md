# PNC (pavaro) AGENTS.md

工程根：`asw/swcs/algorithm/pnc/`（宿主机，仓库根 `x86_platoon_pavaro` 下）。docker 容器内挂载到 `/workspace`，容器名 `x86_dev_pnc_container`，宿主机可用 `docker exec x86_dev_pnc_container ...` 执行。

## 快速参考（AI agent 先读这里）
- **相对路径基准**：本文所有相对路径均相对工程根 `asw/swcs/algorithm/pnc/`（= 容器内 `/workspace`）。
- **容器**：`x86_dev_pnc_container`。宿主机跑一次性命令：`docker exec -u developer x86_dev_pnc_container bash -lc '<cmd>'`（需 root 权限用 `-u root`）。**编译 / 仿真必须在容器内跑**。
- **进容器**：`bash dev_into_x86.sh`（x86）/ `./dev_into_cross.sh`（arm，交叉编译）。
- **日常增量编译**：`./build.sh -q -a -t Debug`（**切勿用 `-qm` 单模块**，会清 `output/`，见「编译」节）。
- **跑仿真**：`./logsim.sh -b <ebag> -p`（`-p`=planning `-c`=control `-safe`=safety+monitor `-d`=rviz debug）。
- **看日志**：`output/acu-linux-x86_64/debug/pnc/log/`，前缀 `pnc`（planning → `pnc.planning.log`）。
- **当前版本**：`version.json` = `0.1.12` → 产物后缀 `lib*.so.0.1.12`。

## 进入 docker
- X86：`bash dev_into_x86.sh`（在 pnc/ 目录）
- arm：`./dev_into_cross.sh`

## 编译
- X86 全量：`./build.sh -pa`
- X86 增量（日常改动，推荐）：`./build.sh -q -a -t Debug`
- arm：`./build.sh -Jpa`（并行 `-Jpa -j`，指定核数 `-Jpa -j8`）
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
- 启动：`./logsim.sh -b <ebag> -p`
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
- `output/lib/*.so` 是真实文件拷贝（非软链），版本后缀取 `version.json` 的 version（当前 `0.1.12`，即 `libXXX.so.0.1.12`，`.so`/`.so.0.1` 软链指向它）。pavaro `LD_LIBRARY_PATH` 由 `setup.bash` 设为 `output/.../pnc/lib:.../pnc/lib/demo`。交叉编译产出在 `output/j6m-linux-aarch64/...`。

## 排查经验
- **重复 topic/ rviz 闪烁**：两类根因分开查。
  - ①残留发布者：`pgrep -x pavaro`（**别用 `pgrep -f pavaro`**，会把自己的命令行也算进去）看有无残留进程，`pkill -9 pavaro`；FastDDS 共享内存残留由 `clean_stale_shm` 清 `/dev/shm/fastrtps_*`、`/dev/shm/pavaro_inter*`。
  - ②bag 与 live 模块**双发布**：某 topic 同时被①bag 回放录制值 + ②启用的 live 模块实时产出，且该 topic **没登记进 `filter_topics`** → rviz 在两份数据间跳变 → 闪烁。排查=`bag内容 ∩ live发布 ∩ 未过滤` 求交集：`strings <ebag> | grep -oE '/(pnc|debug_tool)[\w/]*' | sort -u` 得 bag topic；`grep -rhoE '"/(pnc|debug_tool)[\w/]*"' modules/simulator/debug_tool` 得 live 发布 topic；两者交集里凡不在 `filter_topics` 的即嫌疑。修法=把这些 topic 补进 `simulator_play_ebag.config` 的 `filter_topics`（源 `modules/configs/...` + output 副本都改；改 output 立即生效、改源保证重编不回退）。已知易漏：`/pnc/debug_marker`、`/pnc/control/predicted_trajectory_topic`。注意 `-b` 单跑不会重新注释 DAG，上次 `-p/-c` 启用的模块仍在 live 发布。
- **RVIZ 弹出即退 = pavaro 崩溃**：看 `output/.../pnc/log/pnc_*.log_ERROR` 搜 `receive signal:`（11=SIGSEGV）。注意异常退出后 `ebag_name` 会被还原成旧值，不代表 `-b` 没生效。`ulimit -c` 默认 0 无 core，需定位先 `ulimit -c unlimited`。

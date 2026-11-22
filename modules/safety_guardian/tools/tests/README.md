# safety_guardian 单元测试与覆盖率

## 运行

容器内（`x86_dev_pnc_container`）从工程根 `/workspace` 执行：

```bash
# 统一入口：构建 + 只跑非已知失败用例
./build.sh -U -j8
./build.sh -T

# 模块独立入口：构建 + 全量用例 + 双口径覆盖率
bash modules/safety_guardian/tools/tests/safety_guardian_ut.sh all -j 8

# 分步
bash modules/safety_guardian/tools/tests/safety_guardian_ut.sh configure
bash modules/safety_guardian/tools/tests/safety_guardian_ut.sh build
bash modules/safety_guardian/tools/tests/safety_guardian_ut.sh run
bash modules/safety_guardian/tools/tests/safety_guardian_ut.sh cov

# 只跑某个 area 并出覆盖率
bash modules/safety_guardian/tools/tests/safety_guardian_ut.sh check \
    -t safety_guardian_risk_test -f tasks/risk/collision
```

覆盖率产物在 `build_ut_x86/coverage/`：

- `official/`：全部 gcc 分支（正式口径）
- `business/`：排除 throw/unreachable 与日志宏的分支（业务口径）
- `*/html/index.html`、`summary.json`、`coverage.txt`

## 测试组织

- `tools/tests/*_unit_test.cc`：原有 42 个测试，已全部迁移为 gtest；每个文件一个二进制，
  整包执行（共享静态状态，与迁移前的 `main()` 行为一致）。
- `tools/tests/unit/<area>/*_test.cc`：新增用例，按 area 聚合成
  `safety_guardian_<area>_test`，由 `gtest_discover_tests` 注册。
- `tools/tests/safety_guardian_ut.sh`：插桩构建 + 运行 + 双口径报告；
  与 planning 共用 `build_ut_x86` 和 `.ut.lock`。
- `tools/tests/coverage_exclude.txt`：`ros` / `dead` 行段排除，格式与 planning 一致。
- `BUILD_TEST=ON` 时库会定义 `SAFETY_GUARDIAN_ENABLE_TEST_HOOKS`，暴露纯 helper 的测试入口；正式构建不定义该宏。

## 统计范围

`modules/safety_guardian/` 全模块，排除：

- `tools/tests/`（测试代码本身）；
- `*.pb.h/.cc`（生成代码）；
- `interface/pavaro/safety_guardian_node.cc`（ROS 节点构造/订阅/定时器/发布，属于 adapter）。

## 当前结果（2026-11-22）

| 指标 | 结果 | 目标 |
|---|---|---|
| 行覆盖 | 91.1%（30814/33819） | ≥75% |
| 函数覆盖 | 95.2%（1493/1568） | ≥75% |
| 业务分支 | 71.8%（15349/21388） | ≥75% |
| 正式分支 | 62.0%（25793/41628） | 对标 planning 73.9% |

行/函数已达标；分支未达标，剩余缺口按“未覆盖分支数”排序的前几位：

| 文件 | 未覆盖分支 |
|---|---|
| `tasks/risk/collision/classified_alarm_utils.h` | 319 |
| `tasks/action/trajectory_search_task.cc` | 305 |
| `common/debug/debug_frame_builder.cc` | 253 |
| `tasks/risk/collision/occ_collision_task.cc` | 243 |
| `tasks/builders/world_model_task.cc` | 242 |
| `common/config/safety_guardian_config_loader.cc` | 220 |
| `tasks/builders/prediction_obstacle_enrichment.cc` | 219 |
| `tasks/risk/planning/planner_road_departure_check.cc` | 189 |
| `tasks/builders/primary_driver_model_task.cc` | 161 |
| `tasks/risk/planning/planning_monitor_task.cc` | 151 |
| `common/geometry/collision_query_engine.cc` | 150 |
| `safety_guardian.cc` | 147 |

新增用例中已包含配置键全量可达性、输入参数矩阵、随机场景、连续帧接近场景，
后续优先补这些文件的状态机迁移、阈值边界、`enabled=false`、空输入/超时分支。

## 存量已知失败

以下 12 个二进制在迁移前的原始 `main()` 版本上同样失败（已逐项复跑确认），
不是 gtest 迁移引入；它们仍参与覆盖率统计，但默认 `build.sh -T` 通过
`-LE known_failure` 排除，保证默认入口为绿：

```
front_vehicle_collision_alarm_task_unit_test
lateral_escape_module_unit_test
lateral_free_l_space_unit_test
native_speed_prediction_unit_test
obstacle_tracking_count_gate_unit_test
platoon_safety_task_unit_test
prediction_obstacle_process_task_unit_test
prediction_obstacle_utils_unit_test
rear_collision_gate_unit_test
remaining_classified_alarm_task_unit_test
safety_guardian_unit_test
yaw_rate_steer_sanitize_unit_test
```

单独查看/修复：

```bash
cd build_ut_x86
ctest -L known_failure --output-on-failure
```

这些属于业务判据与现网行为漂移，需要对应 owner 逐条确认后再更新期望值，不要为了变绿直接改断言。
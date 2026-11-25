# planning 单元测试

gtest，覆盖率用 gcov + gcovr 8.3（编译参数与 devops `g2c` 一致）。目标：行、函数 ≥ 80%，分支 ≥ 75%。

## 目录

| 路径 | 内容 |
|---|---|
| `support/` | 共享库 `planning_test_support`：环境、回放、快照、指标 |
| `unit/<领域>/**/*_test.cc` | 每个领域目录自动生成一个 `planning_<领域>_test`，新加目录或文件**不用改 CMake** |
| `replay/*_test.cc` | 整链回放用例，合成一个 `planning_replay_test` |
| `data/replay/*.rec.gz` | 回放数据（`tools/extract_frames.py` 从 ebag 切出） |
| `planning_ut.sh` | 本地入口 |

`test/` 不计入覆盖率分母，也不编进 `planning_component`。

## 本地运行（容器内）

```bash
cd /workspace
bash modules/planning/test/planning_ut.sh all              # 全部：配置+编译+运行+报告
# 单个领域迭代：只编译、只跑这个二进制，报告限定在被测目录
bash modules/planning/test/planning_ut.sh check -t planning_mcto_test \
    -f tasks/optimizers/multi_candi_traj_optimizer
bash modules/planning/test/planning_ut.sh run -R PathDecider   # 按用例名过滤
```

- 插桩构建在 `build_ut_x86/`，与日常 `build/`、`output/` 互不影响。
- 每次调用全程持有 `build_ut_x86/.ut.lock`，多个进程同时调用会排队（run 会清 .gcda，不排队会互相清掉数据）。
- 新加 `unit/<领域>/` 目录或 `support/*.cc` 后，先跑一次 `configure`。
- 每个 TEST 由 ctest 单独起进程，单例状态不会串到别的用例。
- 正式 CI：`./build.sh -U` 编译，`./build.sh -T` 运行（`scripts/build/pnc_tests.sh` 只跑 `planning` 标签）。

## 三种写法

1. **纯函数 / 小类**：直接构造输入、断言输出。参照 `unit/mcto/constraint/collision_polygon_test.cc`，用 `Box2d::IsOverlap` 做参照的随机化测试是好范例。
2. **单个 task**：`PlanningReplayRunner` 回放若干帧预热单例（LeadVehicle、PatternFsm 等），再用 `FrameSnapshot` 拿当帧 LocalView 建 Frame，单独跑被测 task。Build 前可以改 LocalView，比如加障碍物、改 HNP 状态，构造想测的分支。参照 `unit/path_decider/path_decider_test.cc`。
3. **整链回放**：`PlanningReplayRunner::Run` 每 100 ms 调一次 `Planning::Process`，断言每帧输出。参照 `replay/lane_change_replay_test.cc`。

常用接口：`PlanningTestEnv::DefaultTaskConfig`（取 planning.pb.txt 里的 task 配置）、`SetSimTime`、`TrajectoryMetrics`。

## 断言原则

- 断言**设计上应有的行为**：以代码为准（逻辑和注释），参考场景库 `cases.json` 的 `check` 字段；`docs/` 下的设计文档有些已不维护，和代码不一致时以代码为准。不要跑一遍把当前输出抄成期望值。
- 每个分支至少一对正反用例（"该加的加了"和"不该加的没加"）。
- 浮点用 `EXPECT_NEAR`，优化器结果只断言可行性和容差，不比精确值。
- 回放断言用区间和统计量（最小值、最大值、坏帧数），留出开环时序抖动的余量。
- 发现疑似 bug：不改产品代码，在报告里写清楚输入、期望、实际。测试用 `DISABLED_` 前缀保留，并注明原因。

## 规范

- 命名空间 `deepway::planning::test`；文件名 `<被测文件>_test.cc`；用例名 `被测对象_场景_期望`。
- 辅助函数放进 fixture 类做 static 成员，不放匿名命名空间。
- 注释用英文、1–3 行。
- 不 `#define private public`。需要测私有逻辑时，优先通过公共入口构造输入。
- 单个用例运行时间不超过 30 s。回放数据只覆盖要测的状态切换前后，每份 ≤ 2 MB。

## 新增回放数据

```bash
python3 modules/planning/test/tools/extract_frames.py <bag.ebag> \
    --start <bag 内秒数或 HH:MM:SS> --duration 15 \
    -o modules/planning/test/data/replay/l4_xxxxx_<主题>.rec.gz
```

- 只导 planning 订阅的话题，每个话题带上起点前最后一条消息作为初始状态。
- 定位、底盘、控制按 10 Hz 抽稀。
- `/pnc/control`、`/pnc/safety_guardian` 只保留 planning 读的字段。需要用户目录下的 python protobuf，所以不加 `-I`。
- 起点至少比要测的时刻早 8 s，让领航车历史和 EUDM 状态建立起来。

## 覆盖率口径

每次 `cov` 出两份报告：

| 口径 | 目录 | 分支怎么算 |
|---|---|---|
| 正式 | `official/` | gcc 全部分支，与 devops 正式口径一致 |
| 业务 | `business/` | 只算有 `if/for/while/switch/case/?:/&&/\|\|` 的行；排除日志宏行、throw 分支、unreachable 分支 |

- 行和函数两种口径相同。
- 内联进来的 Eigen/STL 分支挂在普通语句行上，业务口径不统计。全量基线里分支数从 10.1 万降到 2.7 万。
- 目标：行 ≥ 80%、函数 ≥ 80%（两种口径一样），**业务口径分支 ≥ 75%**。正式口径照常报告，供参考。
- 找缺口看 `business/coverage.txt`（未覆盖行号）和 `business/html/`。
- 业务口径另外剔除 `coverage_exclude.txt` 里登记的代码，只有两类：没有调用点的死代码；PlanningNode 的 ROS 构造、Init、订阅、Run 和发布。每条都要写明依据；难测的代码不能剔除。

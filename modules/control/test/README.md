# control 单元测试

gtest，覆盖率用 gcov + gcovr 8.3（编译参数与 devops `g2c` 一致）。目标：行、函数 ≥ 80%，分支 ≥ 75%。

## 目录

| 路径 | 内容 |
|---|---|
| `support/` | 共享库 `control_test_support`：环境初始化、配置加载、仿真时钟 |
| `unit/<领域>/**/*_test.cc` | 每个领域目录自动生成一个 `control_<领域>_test`，新加目录或文件**不用改 CMake** |
| `data/` | 测试数据（proto 配置、场景文件等） |
| `coverage_exclude.txt` | 业务覆盖率剔除清单（ros / dead 两类） |
| `tools/` | 覆盖率后处理脚本 |
| `control_ut.sh` | 本地入口 |

`test/` 不计入覆盖率分母，也不编进 `control_component`。

## 本地运行（容器内）

所有命令在 Docker 容器 `x86_dev_pnc_container` 内、工程根目录 `/workspace` 下执行。

### 步骤总览

| 步骤 | 作用 |
|---|---|
| `configure` | CMake 配置 `build_ut_x86/`，开启 `BUILD_TEST=ON` + gcov 插桩 |
| `build` | 编译测试目标（首次自动 configure） |
| `run` | 清 `.gcda` 后跑 ctest |
| `cov` | gcovr 出覆盖率报告（正式口径 + 业务口径） |
| `all` | **默认**。configure → build → run → cov，一键全流程 |
| `check` | **单域迭代**：build → run → cov，适合开发时快速循环 |

### 选项

| 选项 | 说明 | 默认值 |
|---|---|---|
| `-t <target>` | 指定编译/运行的测试二进制名 | `control_tests`（全部） |
| `-L <label>` | ctest 按 label 过滤 | 同 `-t` 值；`all` 时为 `control` |
| `-R <regex>` | ctest 按用例名正则过滤 | 不过滤 |
| `-f <dir>` | 覆盖率只统计 `modules/control/<dir>` 下的源码（可重复） | 整个 `modules/control/` |
| `-j N` | 编译/测试/覆盖率并发数 | `8` |
| `--no-cov` | 不插桩覆盖率（编译更快，不出报告） | 插桩 |

### 测试二进制名对照

CMakeLists.txt 按 `unit/<领域>/` 目录自动生成二进制名，新加目录后跑一次 `configure` 即可：

| 源码目录 | 二进制名 | `-t` 参数 |
|---|---|---|
| `unit/tasks/` | `control_tasks_test` | `-t control_tasks_test` |
| `unit/common/` | `control_common_test` | `-t control_common_test` |
| `unit/interface/` | `control_interface_test` | `-t control_interface_test` |

### 使用示例

**首次全量运行（配置 + 编译 + 运行 + 报告）：**
```bash
bash modules/control/test/control_ut.sh all
```

**日常迭代——只跑 tasks 并看 tasks 目录的覆盖率：**
```bash
bash modules/control/test/control_ut.sh check -t control_tasks_test -f tasks
```

**只跑 steer_angle_optimizer 相关用例：**
```bash
bash modules/control/test/control_ut.sh check -t control_tasks_test \
    -f tasks -R SteerAngleOptimizer
```

**只跑 common 测试：**
```bash
bash modules/control/test/control_ut.sh check -t control_common_test -f common
```

**只编译不运行（排查编译错误）：**
```bash
bash modules/control/test/control_ut.sh build -t control_tasks_test
```

**已有 .gcda 数据，只重新出报告：**
```bash
bash modules/control/test/control_ut.sh cov -f tasks
```

**不插桩覆盖率，快速编译运行（适合调试阶段）：**
```bash
bash modules/control/test/control_ut.sh build --no-cov -t control_tasks_test
bash modules/control/test/control_ut.sh run -R SteerAngleOptimizer
```

**多 filter 同时看多个目录：**
```bash
bash modules/control/test/control_ut.sh cov -f tasks -f common
```

### 产出文件

```
build_ut_x86/                          # 独立构建目录，不影响日常 build/output
├── configure.log                      # cmake 配置日志（失败时查看）
├── build.log                          # 编译日志（失败时查看）
├── .ut.lock                           # 并发锁
├── modules/control/test/
│   ├── control_tasks_test             # 测试二进制
│   ├── control_common_test
│   └── control_interface_test
└── coverage[_<target>]/               # 覆盖率报告
    ├── official/
    │   ├── html/index.html            # 正式口径 HTML 报告（浏览器打开）
    │   ├── coverage.txt               # 未覆盖行号明细
    │   └── summary.json               # 汇总数据
    └── business/
        ├── html/index.html            # 业务口径 HTML 报告（剔除 ros/dead）
        ├── coverage.txt               # 未覆盖行号明细
        └── summary.json
```

### 注意事项

- 插桩构建在 `build_ut_x86/`，与日常 `build/`、`output/` **互不影响**。
- 每次调用全程持有 `build_ut_x86/.ut.lock`，多个进程同时调用会排队（`run` 会清 `.gcda`，不排队会互相清掉数据）。
- 新加 `unit/<领域>/` 目录或修改 `support/*.cc` 后，先跑一次 `configure`。
- 每个 TEST 由 ctest 单独起进程，单例状态（如 `TruckStateProvider`）不会串用例。
- `check` 必须指定 `-t <目标名>`，不能对全部目标使用。
- 正式 CI：`./build.sh -U` 编译，`./build.sh -T` 运行。

## 写法

1. **纯函数 / 小类**：直接构造输入、断言输出。参照 `unit/common/leadlag_controller_test.cc`。
2. **控制 task**：构造 `DependencyInjector` + `LocalView`，调 `Init()` + `Execute()`，断言输出。参照 `unit/tasks/steer_angle_optimizer_test.cc`。
3. **多帧时序**：同一 optimizer 对象连续调 `Execute()`，改 `LocalView` 字段模拟状态切换。

常用接口：`ControlTestEnv::InitFlags`（加载 gflags + 配置路径）、`ControlTestEnv::SetSimTime`（驱动仿真时钟）、`ControlTestEnv::DefaultTaskConfig`（取默认 task 配置）。

## 断言原则

- 断言**设计上应有的行为**：以代码为准（逻辑和注释）；不要跑一遍把当前输出抄成期望值。
- 每个分支至少一对正反用例（"该触发的触发了"和"不该触发的没触发"）。
- 浮点用 `EXPECT_NEAR`，控制输出只断言合理区间，不比精确值。
- 发现疑似 bug：不改产品代码，在报告里写清楚输入、期望、实际。测试用 `DISABLED_` 前缀保留，并注明原因。

## 规范

- 命名空间 `deepway::control::test`；文件名 `<被测文件>_test.cc`；用例名 `被测对象_场景_期望`。
- 辅助函数放进 fixture 类做 static 成员，不放匿名命名空间。
- 注释用英文、1–3 行。
- 不 `#define private public`。需要测私有逻辑时，优先通过公共入口构造输入。
- 单个用例运行时间不超过 30 s。

## 覆盖率口径

每次 `cov` 出两份报告：

| 口径 | 目录 | 分支怎么算 |
|---|---|---|
| 正式 | `official/` | gcc 全部分支，与 devops 正式口径一致 |
| 业务 | `business/` | 只算有 `if/for/while/switch/case/?:/&&/\|\|` 的行；排除日志宏行、throw 分支、unreachable 分支 |

- 行和函数两种口径相同。
- 内联进来的 Eigen/STL 分支挂在普通语句行上，业务口径不统计。
- 目标：行 ≥ 80%、函数 ≥ 80%（两种口径一样），**业务口径分支 ≥ 75%**。正式口径照常报告，供参考。
- 找缺口看 `business/coverage.txt`（未覆盖行号）和 `business/html/`。
- 业务口径另外剔除 `coverage_exclude.txt` 里登记的代码，只有两类：没有调用点的死代码；ControlNode 的 ROS 构造、Init、订阅、Run 和发布。每条都要写明依据；难测的代码不能剔除。

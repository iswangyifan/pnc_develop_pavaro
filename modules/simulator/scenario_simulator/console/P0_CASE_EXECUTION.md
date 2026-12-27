# 完整用例独立执行与留证 P0

## 操作流程

1. 在场景库中编辑目标；无新增目标的基线允许保留空目标 case。
2. 打开「完整用例 / 留证」，填写真实环境与运行配置。
3. 「保存完整用例」保存目标库快照、来源用例、参数确认状态、环境与备注。也可导出 JSON，之后导入或载入已保存用例；载入不自动覆盖磁盘目标场景库。
4. 点击「独立运行并留证」，后台新建私有 IPC/网络的进程环境，不复位或停止原来的运行实例。
5. 后台校验原生 protobuf、冻结软件与配置，启动后核对实际初速、挂接、领航状态及领航初速。与请求不一致则阻断正式运行。
6. 点击记录中的「查看独立监控/结束快照」；独立监控只读，停止任务在用例面板操作。
7. 执行结束后先停止记录并 flush/close，再停止归属进程、校验 JSONL、写汇总，最后发布终态。
8. 打开「全部运行记录」，重新查看配置、证据和落盘世界真值回放；不依赖浏览器内存缓存。

「快速运行」「快速批跑」保留原行为，使用当前环境，不应用完整用例环境、不做本流程的独立留证；二者在页面明确标注。

## ebag 录制

- 用例配置中的「录制 ebag」控制 `environment.record_ebag`。新建用例默认勾选；旧用例/旧导入文件缺少该字段时维持不录制，需勾选并保存后用于批量队列。
- 复用安装包中的原生 `record_ebag` 组件，在本轮隔离进程内记录本地 Topic，不采集其他运行实例。JSONL 记录与现有回放保留。
- 包括初始化、正式运行与收尾阶段，包时长不等于用例配置时长；实际 Topic 以录包内容为准，不能视为全车所有 Topic。
- 正常结束、主动停止、服务恢复均先停止归属进程，等待原生录制器关闭后才登记文件大小及 SHA256。运行中不提供未封包文件下载。
- 录包目录为本轮 `recording/ebag/`，运行记录提供「下载 ebag」。软件快照记录录包组件及配置哈希。
- 录制组件缺失会阻断启动；未生成包或进程被强杀会标记录包失败，不将其声明为录制成功。原有历史任务不会补生成 ebag。
- 隔离工作台回归：`SIM_CASE_TEST_URL=http://127.0.0.1:<隔离端口> node console/case-ebag.test.mjs`；读取产物必须使用工作区 `compare/ebag_tool/` 现有工具。

## 完整用例批量队列

在「完整用例 / 留证」面板勾选已保存用例（按勾选顺序），点击「创建批量队列」。队列与快速批跑本质不同：

- 每例使用**保存时冻结的环境与目标快照**，逐例独立冷启动进程、独立留证目录；入队时从磁盘读取已保存用例，后续编辑不影响已建队列。
- 同一时刻只有一个独立运行进程；队列执行期间拒绝新的单例运行与第二个队列，单例运行期间也拒绝建队列。
- 单例失败不中断队列，逐例记录终态；某例归属进程清理失败时队列立即阻断（`incomplete`），剩余例跳过，须先在该运行记录重试清理。
- 「停止队列」停止当前例并跳过剩余例；队列终态 `stopped`。
- 队列状态与逐例结果落盘 `outputs/pnc_case_runs/queues/<队列UUID>/queue.json`；运行记录带 `queue_id` 可回溯。
- 网关异常退出后重启：队列标 `interrupted`，执行中一例随运行记录标 `interrupted` 并清理归属进程，未跑例标 `skipped`；不自动续跑、不伪称完成。正常退出同理标 `stopped`。
- 队列「执行完成」只表示全部例执行完毕，逐例算法结果仍是 `not_evaluated`。
- 运行记录页「批量队列」区可展开历史队列，逐例跳转到对应运行留证/回放。

队列接口：`POST /api/case-queues`（正文 `{"package_ids":[...]}`，1–50 个已保存用例 ID，可重复）、
`GET /api/case-queues`、`GET /api/case-queues/<id>`、`POST /api/case-queues/<id>/stop`。
来源用例参数未确认（`parameters_confirmed=false`）的已保存用例禁止入队。

## 当前支持范围

| 配置 | P0 支持与边界 |
|---|---|
| 道路 | 同向多车道直道或标准环道；车道数、宽度、自车起始车道与里程。复杂路口、坡度等不接受为本版字段 |
| 自车 | 真实初速、是否带挂、数值整车质量；几何沿用当前车型配置，不能假称可自定义任意车型 |
| 领航 | 显式开启/关闭、初始间距、初速、编队目标速度；不是普通虚拟目标冒充领航 |
| 控制模型 | p 理想轨迹跟随、k 运动学、t 轮扭矩模型；p/k 不用于验证载荷和制动效能，t 的物理质量与控制器估计质量分开 |
| 算法 | 当前已安装规划参数与软件快照，可选择 Control/Safety/SafetyMonitor 是否启动。k/t 必须启用 Control |
| 初始化 | 仅新进程冷启动；含暂停积分的正常输入预热，预热也留证。研究第一有效输入样本、历史承接或内部计数的用例需后续专用支持 |
| 时长 | 独立的仿真运行时长，不依赖目标动作结束；当前 1–600 s。直道长度需足以覆盖运行范围 |
| 基线 | 允许空目标；模板普通目标与随机交通流被显式清除，只运行用例目标与所配领航 |
| 非法/未支持参数 | 直接拒绝，不自动换成其他模式。来源用例参数未确认时不能作为正式复现运行 |

预览与完整用例同步车速及初始局部车道参照；真实尺寸、挂车和弯道地图以独立运行初态/地图为准。
本版不把场景搭建等同于 FMEA 覆盖，不自动作碰撞、规控或安全验收 PASS/FAIL。

## 持久结果

默认目录是仓库 `outputs/pnc_case_runs/<运行UUID>/`。

| 文件 | 内容 |
|---|---|
| case.json | 完整请求快照，包括场景 protobuf 文本和环境配置 |
| effective-config.json | 原生 protobuf 工具生成的实际场景/车型配置 |
| software.json | 镜像 ID、实际软件文件清单与 SHA-256、DAG/配置指纹 |
| loaded-software.json | 原进程映射中的 Pavaro/Planning 等软件与本轮冻结文件匹配的证明 |
| initial-state.json | 未开始积分时的真实自车/挂车/领航初态 |
| last-state.json / map.json | 结束快照和本轮真实地图 |
| events.jsonl | 准备、正式运行开始、结束或恢复事件及时间 |
| recording/inputs.jsonl | 仿真器实际发布的必要输入，包含 topic、接收时刻及原消息 JSON |
| recording/planning.jsonl / control.jsonl | 原始规划与控制输出 |
| recording/safety.jsonl / safety_monitor.jsonl | 对应模块启用时的原始输出，不用低频摘要代替 |
| recording/truth.jsonl | 10Hz 世界真值快照。结束后可重新加载并联动曲线、画面和属性 |
| runtime/conf、module、message、dag | 该轮配置文件快照 |
| runtime/bin、lib、proto | 内容寻址只读缓存的硬链接，后续安装目录变化不会改掉历史软件 |
| runtime/log | 本轮原进程日志 |
| summary.json / run.json | 状态、正式窗口记录计数、文件校验、清理结果等事实 |
| diagnostic.log | 失败诊断；不在主操作流展示整段底层命令 |

软件缓存位于同一结果目录的 `_software/`，重复版本去重。不要在运行/准备期间编译或安装同一套软件；检测到变化会拒绝启动。

独立运行从 x86 构建树 `modules/simulator/scenario_simulator/` 取模拟器组件和 `scene_case_setup`。
同一构建树的 `modules/common/proto/` 有 `libpnc_proto.so*` 时，快照也使用这套协议库，保证两个入口能读取新增的触发字段。
独立提供原生工具目录且缺少同树协议库时，仍使用安装包中的协议库，需保证版本匹配。协议变更后请一起构建
`pnc_proto`、`scenario_simulator_component` 和 `scene_case_setup`。
Planning、Control、Safety、SafetyMonitor 和 common 仍取自安装目录 `output/.../pnc`。
快照不覆盖安装目录，也不更新已运行的原仿真实例。核对实际版本请查看该轮 `software.json` 和 `loaded-software.json`。
同一结果目录只允许一个控制器，锁归属不匹配不会覆盖或接管。

## 状态与完整性

- preparing：校验、快照与冷启动；running：真实执行与采集；finalizing：停止记录、清理与校验。
- completed：按配置结束且本版数据检查通过；算法结果仍是 `not_evaluated`。
- stopped：用户停止；interrupted：服务非正常中断；failed：配置/启动/运行失败；incomplete：必要数据或清理未完成。
- 数据检查包括记录器关闭状态、正式窗口内必要流有数据、JSONL 逐条可解析及文件哈希；不是全周期时效、闭环精度或安全评测。
- Docker 清理异常不会标记成功；保留活动任务和错误，阻断新运行，提供归属进程的清理重试。
- 服务正常退出会停止其任务；异常退出后重新启动会标中断、保留证据并清理归属容器，不伪装执行完成。

## 构建、启动和验证

前端在仓库根执行：

```bash
node modules/simulator/scenario_simulator/console/build.mjs
```

C++ 使用当前仓库的开发容器及既有构建环境：构建 `scenario_simulator_component`，
配置工具目标可在已有构建树中执行 `make -C modules/simulator/scenario_simulator scene_case_setup -j5`。
不使用会清空 output 的单模块构建脚本。

```bash
node modules/simulator/scenario_simulator/console/serve.mjs
```

可配置 `SIM_CONSOLE_PORT`、`SIM_CONSOLE_UPSTREAM`、`SIM_CASE_RESULTS`、`SIM_CASE_BASE`、
`SIM_CASE_DEV_CONTAINER`、`SIM_CASE_IMAGE`。镜像必须已在本地，使用不可变镜像 ID；本版不自动下载镜像。
结果/基准路径位于仓库中，以映射到独立容器的 `/workspace`。

原生集成测试必须使用隔离结果目录和工作台：

```bash
SIM_CASE_TEST_URL=http://127.0.0.1:18590 \
  node modules/simulator/scenario_simulator/console/case-execution.test.mjs

SIM_CASE_LIFECYCLE_RESULTS="$PWD/tmp/p0-case-validation/results" \
  node modules/simulator/scenario_simulator/console/case-lifecycle.test.mjs

SIM_CASE_TEST_URL=http://127.0.0.1:18590 \
  node modules/simulator/scenario_simulator/console/case-queue.test.mjs

SIM_CASE_QUEUE_LIFECYCLE_RESULTS="$PWD/tmp/queue-lifecycle-results" \
  node modules/simulator/scenario_simulator/console/case-queue-lifecycle.test.mjs
```

队列测试同样要求隔离目录无其他控制器；队列集成测试验证顺序独立执行、每例环境快照、
单活进程互斥、停止跳过剩余、非法/未确认拒绝；队列生命周期测试验证强制中断与正常退出恢复。

生命周期测试自行启动控制器；运行前不要有另一个控制器占用其结果目录。
已实测空基线、不同初速、带挂/领航、t+Control+Safety+Monitor、关闭后计数与文件一致、非法配置、并发/修订冲突、停止清理、服务强制中断恢复、正常退出及实际 Chrome 导入导出。
严格类型检查存在共享场景库原有错误，不宣称全仓类型检查通过。

## 录制空间保护

常驻交互控制台启动前应 `unset SIM_CASE_RECORD_DIR`，不能沿用独立用例的录制环境。
独立用例仍由 CaseManager 设置专属录制目录。JSONL 六类数据合计默认上限为 10 GiB，
所在文件系统可用空间下限为 5 GiB；可用空间在初始化及写入时每秒检查一次。
可在控制器启动环境设置 `SIM_CASE_RECORD_MAX_BYTES`、
`SIM_CASE_RECORD_MIN_FREE_BYTES` 覆盖这两个值（正整数，单位字节；不接受 0 禁用保护）。
这两个限制只保护 JSONL，不替代可选 ebag 及其他日志的容量管理。

达到容量上限、空间不足或写入失败时，录制器关闭全部句柄，保留已录数据和首个错误。
状态中的 `bytes_written` 为成功写入的 JSONL 字节数，`complete` 仅在正常完成关闭后为真。
CaseManager 在运行中检查录制状态，保护触发后清理所属用例进程，结果标为 `incomplete`，
不能将部分留证标为完整完成。恢复空间后需发起新运行，不自动删除旧证据或恢复追加。

独立录制器回归使用 `tools/run_recorder_test.cc`，仅替换时钟与链接层磁盘空间查询，
不实际耗尽磁盘；在开发容器中以 C++17、protobuf、pthread 编译，并加
`-Wl,--wrap=statvfs`。管理端状态回归：
`node --test modules/simulator/scenario_simulator/console/recording-status.test.mjs`。

## 试点状态

[PLNTC-09-011-02 参数清单](./PLNTC-09-011-02_PENDING.md) 保留原表已给条件和待确认项。
本次验证使用明确标注的平台功能样例，没有将其作为该 FMEA 用例的正式复现结果。

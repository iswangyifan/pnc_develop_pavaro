# 合成闭环场景编辑与运行控制台

## 使用

正常合成仿真启动后打开 `http://127.0.0.1:8090/`，或直接进入
`http://127.0.0.1:8090/?panel=virtual-scene`。

- **运行监控**：保留原有障碍物、车流、编队、OCC、暂停、重置和车辆状态操作；采用 SG 浅色风格。
- **场景库编辑**：直接复用 SG `VirtualSceneWindow`，支持大类、case、多目标、感知属性、多段动作、坐标系、预览、pb.txt 展开/保存/重载。
- **运行当前场景**：将当前编辑稿交给合成仿真器中的 `VirtualSceneEngine`，无需先保存或重启。自动回到运行监控。
- **停止场景库目标**：只停止本次场景库生成的目标，不清除原普通目标、交通流或领航车。
- **暂停 / 重置**：暂停冻结场景动作；重置恢复自车及原场景，并使选定的场景库 case 重新触发。

编辑器的自车速度和路面参照仅用于预览，不改运行中的自车和真实道路。
运行采用仿真器当时的自车位姿与速度。运行不会自动保存编辑稿；需持久保留时点「保存 pb.txt」。

场景库独立保存到运行目录的 `conf/pnc/simulator/virtual_scene_library.pb.txt`，不覆盖 SG 的调试库。
保存前校验、自动备份原文件为 `.bak.<时间戳>`，再原子替换。
无效/重复 ID、非有限数值、未收齐/超过 1 MiB 的请求不会覆盖原文件。
运行时目标 ID 增加 1000000，与普通仿真目标区分。

## 实现与边界

- 编辑器直接导入 [SG 原组件](../../../safety_guardian/tools/visualizer/web/src/analysis/VirtualSceneWindow.tsx)，仅增加可选的选中场景/加载状态回调，原 SG 入口行为不变。
- [运行端](../sim_virtual_scene.cc)在仿真器内复用原虚拟场景引擎，不依赖浏览器计时或轮询下发目标动作。
- 引擎输出经原转换器合并到仿真器的同一个 `/perception/em/prediction` 发布者，保留感知属性、动作及预测轨迹；同步填充 EmObstacles 与 safety 槽位。
- 虚拟场景引擎本身不执行 `kind: OCC`，运行请求会明确拒绝；OCC 使用运行监控原有多边形工具。
- 不是离线回放分析器，不新增 SG 接管评测或批量回归管理。

## 构建与安装

在仓库根执行：

```bash
node modules/simulator/scenario_simulator/console/build.mjs
```

复用已安装的 SG 前端依赖，构建产物在 [web/editor](../web/editor/)，不新增一套 React 依赖。
SG 前端依赖未安装时，先在其原目录按已有锁文件安装依赖。

C++ 在当前工作区对应的开发容器内编译 `scenario_simulator_component`；
按仓库构建环境设置运行，不使用会清空 output 的单模块构建选项。
安装时需同时更新组件 `.so`、控制台 [web](../web/) 和初始场景库。
首次场景库使用 [示例库](./virtual_scene_library.pb.txt)，后续安装不要覆盖用户已编辑的库。

## 验证记录（2026-12-07）

本次使用独立 bridge 网络与 private IPC 的容器运行真实 Planning + perfect 自车闭环，
在 `http://127.0.0.1:18090/` 提供独立实例；原有 SG 任务未停止。
该验证未启用 Control 和 Safety 模块，不作为这两个模块的端到端验收。

已实际验证：

- 浏览器编辑 case、添加目标/动作、保存并读取落盘内容、点击运行后切回真实运行画面。
- 场景目标进入真实 Planning 决策，而不只是显示在画布上。
- 暂停、重置重触发、停止、保存重载及失败保留。
- 无效 case、OCC、不合法/重复 ID、NaN，以及断连截断/超限请求拒绝。
- 场景库加载失败时禁止运行内置默认示例。
- 桌面和窄屏编辑器视觉检查、原 SG 场景库测试、前端构建和 C++ 编译链接。

可重复的隔离实例接口回归（会暂时改写测试库并重置仿真，完成后恢复库内容）：

```bash
SYNTHETIC_CONSOLE_TEST_URL=http://127.0.0.1:18090 \
  node modules/simulator/scenario_simulator/console/runtime.test.mjs
```

SG 全量 TypeScript 检查仍有未修改文件的报错，因此不宣称全仓类型检查通过。

## 本次备份

仓库 `backups/synthetic-console-before-20261207/` 中保留改动前源码、SG 原组件，
以及原 output/dependency 的组件和静态页面。恢复时同时还原源码/组件/页面，
另行保留之后新建的场景库，不要用示例库覆盖用户场景。

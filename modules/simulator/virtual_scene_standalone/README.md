# virtual_scene_standalone — 虚拟场景独立组件

把 Safety Guardian 的 `virtual_scene` 引擎从 SG 闭环里解耦出来，独立运行：自己订阅自车
定位/底盘，加载虚拟场景库(pb.txt)，按触发器逐帧生成虚拟 prediction 目标并发布到
`/pnc/safety/virtual_scene/prediction`。**不依赖 SG 守护逻辑/世界模型，SG 节点零改动。**

## 复用的现有源（不搬移）
- `modules/safety_guardian/virtual_scene/virtual_scene_engine.cc/.h`（引擎，仅依赖 geometry/math/coordinate + proto）
- `modules/safety_guardian/virtual_scene/virtual_scene_publish.cc/.h`（prediction 转换发布）
- 场景库格式：`modules/common/proto/safety_guardian/virtual_scene.proto`（VirtualSceneLibrary）

## 组件
- `virtual_scene_component.cc`：订阅 `/localization/output` + `/data_interface/chassis/chassis_info`，
  10Hz `engine.Tick(ego)` → `FillVirtualPredictionMsg` → 发布。
- 配置（env 可覆盖）：
  - `VIRTUAL_SCENE_LIBRARY`（默认 `<config>/virtual_scene_standalone/virtual_scene_library.pb.txt`）
  - `VIRTUAL_SCENE_SCENARIO_ID`（默认 1）
  - `VIRTUAL_SCENE_DELAY_SEC`（ON_TIME 触发延迟，默认 2.0）
- 触发器固定 ON_TIME（仿真）；HAZARD_RISING 为实车双闪，独立仿真不用。

## 构建
```bash
# 容器内
./build.sh -q -a -t Debug          # 全量（含本模块，已 add_subdirectory）
# 或单目标（需已配置构建env）
cmake --build build/pavaro_alog/build --target virtual_scene_standalone_component
cmake --build build/pavaro_alog/build --target virtual_scene_engine_test   # 引擎级验证
```
注意：build.sh 的安装逻辑会装 `.so` + `.module`，但 **conf/ 与 dag/ 目录需手动拷贝**到 output 运行根：
```bash
R=output/acu-linux-x86_64/debug/pnc
mkdir -p $R/conf/pnc/virtual_scene_standalone
cp conf/virtual_scene_library.pb.txt $R/conf/pnc/virtual_scene_standalone/
cp dag/virtual_scene_runtime_test.dag $R/dag/
```

## 一键启动（推荐）
仓库根 `./vs.sh`（容器内）：自动装 conf/dag + 清残留 + 起 pavaro。
```bash
./vs.sh              # 合成仿真提供自车状态 + 独立组件（验证/演示）
./vs.sh -d           # 仅独立组件（自车状态需外部回放喂入）
./vs.sh -s 2 -t 3    # 激活场景2、触发延迟3s
```

## 运行验证（手动）
```bash
R=output/acu-linux-x86_64/debug/pnc
cd $R && source setup.bash
./bin/pavaro -c dag/virtual_scene_runtime_test.dag   # scenario_simulator 提供自车状态 + 本组件
```
组件日志在 `log/pavaro.log`（`<pnc>` 类目），grep `virtual_scene_standalone seq=`。

## 验证结果（2026-12-07）
1. **引擎级** `virtual_scene_engine_test`：加载示例库→ON_TIME→随自车 Tick→`PASS: spawns obstacles independently`（id=1 pos=(30,3.5)）。
2. **组件编译链接**：`libvirtual_scene_standalone_component.so` 独立编译链接成功，无 SG 依赖。
3. **组件运行时**：pavaro 加载实例成功、Init ok；`has_loc=true has_chassis=true loc_valid=true`，
   ON_TIME 延迟后 `running=true obstacles=1`，发布虚拟 CUT_IN 目标；全程 DAG 无 SG（0 处 safety_guardian）。
   目标按动作时长（CUT_IN duration_sec=3）执行后退出，为引擎设计行为（StepAgents 按 ActionEndSec 回收）。

## 边界与后续
- 当前只**发布**虚拟目标到独立 topic（供查看）；**合并进 Planning 的 `/perception/em/prediction`** 为后续增量（merge 接线）。
- 可视化编辑 UI（VirtualSceneWindow）独立为后续增量。
- 示例库仅 1 辆 CUT_IN；0/1/2/4 组多场景、字段级故障为后续。

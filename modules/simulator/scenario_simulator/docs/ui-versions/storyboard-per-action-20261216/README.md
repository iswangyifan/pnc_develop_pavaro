# 故事板无触发动作按动作拆条（2026-12-16）

## 改前问题
无段级触发器的多动作目标，时间轴把整条动作线合并显示为 1 个 run 条（条名取首动作、时长为各段之和），
第 2/3 段事件卡显示"t 待定 / 预计时刻待定"，且无法逐段拖动改时长/重排。
复现用例：case_901（巡航 5s + 切入 3.4s + 加速 11.6s，无触发器）显示"1 个目标 · 1 段 / 巡航 20s"。

## 为什么改
`buildTriggerSchedules` 的 segment 是**触发状态区间**（wait/run/coast/absent），无触发时中途无状态跳变，
单 run 区间是完备的仿真描述；故事板（p2b-r1）复用这些区间做显示条，把仿真粒度泄漏到了 UI。
引擎与预览求值器对"无触发多动作顺序拼接"语义一直正确（C++ T1–T21 全过 + TS 数值抽查 7/7），
缺的只是显示层按动作拆条的映射。`lead-actions.mjs` 此前已为事件时刻打过同因补丁，佐证该缺口。

## 具体改了什么
1. `virtualSceneLibrary.ts buildStoryboard`：run 区间若为"无段级触发的整链合并段"（segIndex=0 且
   全部动作无 trigger 且动作数>1），按动作 duration 展开为逐动作 clip（index/start/end/motion/trigger），
   依赖箭头与 spawnT 逻辑随 clip 逐条挂载；有段级触发/单动作/非 run 区间行为不变。
2. `lead-actions.mjs storyboardEventTimes`：删除合并段内本地展开补丁（buildStoryboard 已保证逐动作 clip，
   补丁条件不再成立），事件时刻改由 clip 直接提供，数值不变。
3. `trigger-preview.test.mjs` 新增检查 23：无触发三动作拆三条（start 0/5.48/8.48、end 28.48、index/motion 序）、
   无依赖；对象级触发+无段级触发拆两条且 enter 依赖挂首条。
4. 重编前端包 `web/editor`（vite build），隔离控制台 18297 生效。

**不改**：触发调度器 `buildTriggerSchedules`、位姿求值（TS/C++）、引擎 C++、场景库数据。

## 收益
无触发多动作用例时间轴逐段可见、事件卡时刻解析（t≈0/5/8.4s）、逐段拖动改时长/重排可用；
与带触发用例的显示粒度统一。

## 测试结果（本轮实际执行）
- 单测：trigger-preview 23 项全过（含新增 23）、lead-actions、quick-run（13 模板）、runComparison、
  event-editing、fmea-templates（26 组）、delivery-bundle、delivery-ux、recording-status、trial 全过。
- C++：trigger_scene_engine_test 现编现跑 T1–T21 + 旧/新引擎对拍全过（一次性容器只读叠加 devops/thirdparty）。
- 浏览器（隔离 18297，改前/改后同页对比）：
  - before-case901-merged.png：改前 1 段合并条 + 卡片 t 待定；
  - after-case901-per-action.png：改后 3 段（巡航5s/切入3.4s/加速11.6s）+ 卡片 t≈0/5/8.4s；
  - regression-913-triggered.png：带 AFTER 触发的 #913 与改前一致（3 条 + 依赖文案 + 画布不变）。
- 跳过：runtime/batch/case-* 等活体集成测试（需 SYNTHETIC_CONSOLE_TEST_URL/SIM_CASE_TEST_URL，
  会重置实例并改库，避免打扰在用的控制台）。

## 已知限制
- 拆条仅显示层；无触发段间仍无缝衔接（引擎语义不变）。
- 合并段展开按动作 duration 累加，与调度器整链求值器的时间轴一致（边界连续已断言）。

## 回退方式
回退本提交即可（显示层单点改动 + 前端包重编）；`git checkout <prev> -- modules/safety_guardian/tools/visualizer/web/src/analysis/virtualSceneLibrary.ts modules/simulator/scenario_simulator/console/lead-actions.mjs` 后重编前端包。

## 对应提交与标签
见索引行 `pnc-console-storyboard-per-action-20261216`。

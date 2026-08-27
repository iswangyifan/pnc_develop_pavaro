---
name: platoon-sim-regression
description: Run the truck-platooning PNC scenario-simulation regression suite and turn the result into a shareable single-file HTML report. Use when asked to 跑回归测试 / 跑仿真回归 / 验证算法改动没跑偏 / 出仿真测试报告, or after changing anything under modules/planning of the pavaro repo. Also covers adding a new test case and watching one case live in the browser.
---

# 编队场景仿真回归

`asw/swcs/algorithm/pnc/tools/sim_regression/` 下的一套回归测试：起仿真、脚本化驱动
工况、从状态轨迹和规划日志算指标、按断言判定、和基线对比、出报告。

改完 PNC 算法跑一遍，确认没把已经修好的问题改回去。

## 前置

- 容器 `x86_dev_pnc_container` 在跑（没跑先 `bash dev_into_x86.sh`）。
- 已经编译过：`./build.sh -q -a -t Debug`，**按退出码判成败**，不要 grep `error:`
  （会漏掉 `CMake Error` 和 `gmake: *** Error 1`）。
- **跑测试时不要同时编译或跑别的仿真**：仿真按墙钟步进，机器负载直接污染结果。

所有命令在宿主机执行，`run_regression.sh` 自己转发进容器。

## 跑

```bash
cd asw/swcs/algorithm/pnc/tools/sim_regression

./run_regression.sh                          # P0，13 条，约 12 分钟
./run_regression.sh --tier P1                # 全量，31 条，约 30 分钟
./run_regression.sh --tier P1 --out RPT.json # 存结果，出报告要用
./run_regression.sh --case cut_in -v         # 单条，带仿真输出
./run_regression.sh --list                   # 列出用例
```

全量要半小时，**放后台跑**，别在前台等。

### 结果状态

| 状态 | 含义 |
|---|---|
| `PASS` / `FAIL` | 正常判定 |
| `XFAIL` / `XPASS` | 用例标了 `known_issue`。断言照常判，失败记 XFAIL 不计入总失败；通过了报 XPASS，提醒把标注去掉 |
| `INVALID` | 规划周期抖动超过 400 ms，机器负载污染了这一轮，重跑即可，不是算法问题 |
| `ERROR` | 仿真起不来或用例本身抛异常 |

判据分两级：**safety / function** 是绝对门限（碰撞、ESTOP、编队断开、求解器拒绝），
不过就是不过；**quality / solver** 是回归门限，锁的是"不要变差"，不是"一定对"。

## 出报告

```bash
python3 report.py RPT.json                     # Markdown，贴单子用
python3 report.py RPT.json --html report.html  # 单文件 HTML，能直接发人
```

HTML 样式全内联、零外部引用，双击就能开，跟系统深浅色。概览磁贴、按模块分组的
结果表、指标明细、已知问题清单都从 JSON 算出来，加新用例不用改报告代码。

手写的分析用两个槽位塞进去（都是 HTML 片段，不是完整文档）：

```bash
python3 report.py RPT.json --html report.html \
    --notes findings.html --appendix caveats.html
```

`--notes` 拼在指标明细之前（放关键发现），`--appendix` 拼在末尾（放局限说明）。
片段里可用的类：`.find`（发现卡片，加 `.warn` / `.good` 变色条）、`.two`（双栏）、
`.panel`、`.num`（强调数字）、`<code>`。

**报告写成本地文件，不要发布成线上 artifact。** 放仓库外（如 workspace 根目录），
免得污染各子仓库的 git status。

## 看单条工况的实际效果

```bash
./run_regression.sh --watch lateral_encroach_overlap   # 跑完不关仿真
./run_regression.sh --stop                             # 看完停掉
```

跑完打印时间轴、逐条断言、指标，然后**保持仿真运行**，浏览器开
`http://127.0.0.1:8090`（容器是 host 网络，宿主机直连）就能看 2D 俯视图。
判定口径和 `runner.py` 完全一样。

排查问题时把网页看到的现象和规划日志对上：日志在
`output/acu-linux-x86_64/debug/pnc/log/`，**glog 按大小切片，`pnc.planning.log`
只指向最后一片**，要看整轮得按启动序号取全部分片（`logparse._run_chunks` 就是干这个的）。

## 基线

```bash
./run_regression.sh --tier P1 --save-baseline   # 算法有意改动、指标合理变化时更新
```

`--save-baseline` 是**合并**不是覆盖，所以单跑一条也能只更新那一条。每次跑都会自动
列出与基线相差超过 20% 的项。

## 加用例

```python
# cases/interaction.py（按 平台/交互/障碍/变道/路口 分五个模块）
from checks import LateralExcursion, MinClearance
from . import case, settle

@case("my_case", tier="P1", desc="一句话说清测什么")
def my_case(s):
    settle(s)                     # 带到稳态巡航并打测量起点
    s.mark("measure")             # 前置动作之后再打一次，瞬态不计入指标
    oid = s.spawn(lane_order=3, s_rel=30, speed=16.0)
    s.change_lane(oid, -1)
    s.wait(20)
    return [LateralExcursion(0.0, 0.5), MinClearance(0.4)]
```

`NoCollision` / `NoEstop` / `SolverHealthy` / `Perf` 每条自动加，不用写。

写用例的几条硬规矩：

- **阈值按"应该是多少"定，不按实测定。** 达不到就加 `known_issue=` 记 XFAIL，
  不要把阈值放宽到刚好通过。
- **防静默空转。** 参数没调好时目标可能全程离得很远，指标一片干净、断言全过，
  其实什么都没测到。用 `InteractionOccurred` 或 `LateralExcursion` 的下界兜住。
  注意方向：目标"不动"会让净距变小还是变大，决定了该用哪一个。
- **事件用状态谓词触发，不要用时刻触发**（`s.wait_until(pred, timeout, what)`）。
  仿真非确定性，按秒数掐会飘。
- **所有时长用 `time.monotonic()`**，`time.time()` 在机器休眠时会跟着墙钟跳，
  过夜跑会算出十几个小时的耗时和假超时。

## 已知限制（设计用例时必须知道）

- **车道宽 3.75 m，卡车含硬间距要占 2.95 m**，本车道内停任何车都物理不可通行。
  静态障碍必须主要落在邻车道（`lateral_offset=2.6`），否则测的是停车不是绕行。
- **编队 FOLLOW 模式不允许整车跨出车道**，超车只能由领航车发起、自车跟随。
- **横向偏移相对测量窗口起点所在车道**的中心线量，越线继续累加。有意变道的用例
  读数就是整条车道宽，这类用例判 `LaneChanges` 而不是 `LateralExcursion`。
- **`ego.lane_id` 仿真里不填**（只给障碍物填），变道次数按最近车道序号 + 1 秒迟滞判。
- **`SET_PLATOON_SPEED` 单独下发不会让自车加速**，领航车车速是上限，得同时调
  `leader_speed()`。
- 只有程序化道路（环道 / 紧环道 / S 弯 / 路口），没有匝道、坡道、真实车道拓扑。
  参考线在匝道口失效这类问题这里复现不了，要靠 ebag 回放补。
- 指标是代理量，没有真值。

## 停仿真

```bash
./run_regression.sh --stop
```

手动停的话：`pkill -9 -x pavaro`（按进程名精确匹配）。
**不要用 `pkill -f pavaro`** —— 仓库路径里含 "pavaro"，`-f` 匹配整条命令行，会把
自己所在的 shell 一起杀掉（表现是 exit 137、后续步骤静默没执行）。杀辅助脚本用
括号防自匹配：`pkill -9 -f "[w]atch_case.py"`。

## 文件

| 文件 | 作用 |
|---|---|
| `runner.py` | 编排、重复运行、报告、基线对比 |
| `report.py` / `report.css` | JSON → Markdown 或单文件 HTML 报告 |
| `watch_case.py` | 跑单条给人看，跑完不关仿真 |
| `simclient.py` | 起停仿真、`/api/cmd` 封装、状态轨迹采集 |
| `geometry.py` | 车道投影、曲率、OBB 净距 |
| `metrics.py` | 从轨迹算行为指标 |
| `logparse.py` | 从 `pnc.planning.log` 提求解器健康度 |
| `checks.py` | 断言库 |
| `cases/` | 用例，按 编队 / 交互 / 障碍 / 变道 / 路口 分五个模块 |
| `baseline.json` | 指标基线 |

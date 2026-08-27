# 场景仿真回归测试

改完 PNC 算法跑一遍，确认没把已经修好的问题改回去。

```bash
./run_regression.sh                             # P0，13 条，约 12 分钟
./run_regression.sh --tier P1 --out RPT.json    # 全量，31 条，约 30 分钟
./run_regression.sh --watch cut_in              # 单条跑完不关仿真，网页上看
./run_regression.sh --stop                      # 停掉仿真
python3 report.py RPT.json --html report.html   # 出单文件报告，能直接发人
```

**完整说明在 [SKILL.md](SKILL.md)**：判据分级、结果状态、怎么加用例、报告怎么塞
手写分析、以及一串设计用例时必须知道的限制（车道宽装不下卡车、编队不许跨车道、
横向偏移的度量口径等）。那份同时也是给 AI agent 用的 skill，装上就能让 agent 自己跑：

```bash
ln -s "$(pwd)" ~/.claude/skills/platoon-sim-regression
```

## 文件

| 文件 | 作用 |
|---|---|
| `run_regression.sh` | 宿主机入口，转发进 `x86_dev_pnc_container` |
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

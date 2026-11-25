# 模块归属

改码前对一下：根因落在**当前用户负责**的模块才改；其他模块只出结论（bag 时刻、topic、现象、后果），按 `SKILL.md` 第 8b 节写 PingCode 评论或转负责人。用户负责哪些模块不清楚就问一次。

| 模块 | 代码位置 | 归属 |
|---|---|---|
| 横向轨迹优化 MCTO | `modules/planning/tasks/optimizers/multi_candi_traj_optimizer` | 规划 |
| 交互式决策 EUDM | `modules/planning/tasks/deciders/eudm` | 规划（决策） |
| 速度规划 | `tasks/deciders/speed_decider`、`tasks/optimizers/speed_optimizer`、`st_graph_decider` | 规划（速度） |
| 编队、领航车、模式切换 | `modules/planning/platoon`、`patterns/`、`scenarios/platoon*` | 规划 |
| 收费站 | `scenarios/platoon_toll_gate` | 规划 |
| 参考线、轨迹拼接、车身信号 | `pnc_map/`、`common/trajectory_stitcher`、`planning.cc` | 规划 |
| 控制 | `modules/control` | 控制 |
| 安全层 | `modules/safety`、`modules/safety_monitor`、`modules/safety_guardian` | 安全 |
| 公共库（卡车模型、状态、proto） | `modules/common` | 共用，改动先通知各模块 |
| 定位 | 上游，`/localization/output` | 定位组（王雅菡） |
| 感知、EM 车道线/障碍物/OCC | 上游，`/perception/em/*` | 感知组 / EM |
| 预测 | 上游，`/perception/em/prediction` | 预测组 |

- 不确定具体找谁：`git log --format=%an -30 -- <目录> | sort | uniq -c | sort -rn` 看最近谁在改，再问用户确认。PingCode 指派用中文显示名。
- 人员变动时直接改这张表。

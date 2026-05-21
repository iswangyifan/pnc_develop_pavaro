# Control Tools

## 1. Lat MPC CSV Replay

用途：回放并对比 `lat_control_log.csv`。

转向曲线说明：

- `lat_controller_cmd_before_postprocess_deg`：来自 `lat_control_log.csv` 里的 `delta_cmd(deg)` / `final_steer_cmd_deg`，是 `LatController` 写 CSV 时的输出，不是完整控制链最终下发值。
- `steer_cmd_final_deg`：真正最终下发的 steering command。工具会先读输入 CSV 中的 `steer_cmd_final_deg`、`control_steering_deg`、`published_steering_deg`、`post_steer_cmd_deg` 或 `wheel_cmd_rad`；如果这些列不存在，会自动读取同目录 `control_final_log.csv`。

```bash
python3 asw/swcs/algorithm/pnc/control/tools/lat_mpc_csv_replay.py \
  --csv /home/jiachunhui/deepway_platoon/log/lat_control_log.csv \
  --csv-b /home/jiachunhui/deepway_platoon/log_b/lat_control_log.csv
```

## 2. Rosbag CSV 提取

用途：从 rosbag 中按 YAML 配置提取字段并生成 CSV。


### 批量目录

```bash
python3 swcs/algorithm/pnc/control/tools/extract_bag_csv.py \
  --bag /deepway/bag/test_steering/ \
  --config swcs/algorithm/pnc/control/tools/extract_bag_default.yaml \
  --jobs 4
```

默认输出：

```text
/deepway/bag/test_steering/<bag_a>.csv
/deepway/bag/test_steering/<bag_b>.csv
```


## 3. 人工驾驶转向分析

用途：分析提取后的 CSV，绘制人工驾驶不同车速下的方向盘转角、方向盘转角变化率、yawrate、ay 包络。

默认人工驾驶筛选：

```text
hnp_work_status != 3
```

### 分析目录下 CSV

只读取该目录当前层的 `*.csv`，不会递归子目录：

```bash
python3 swcs/algorithm/pnc/control/tools/analyze_manual_steering.py \
  --csv /deepway/bag/test_steering/
```

默认输出：

```text
/deepway/bag/test_steering/manual_steering_summary.csv
```

## 4 分析自动驾驶的规划轨迹
python3 swcs/algorithm/pnc/control/tools/analyze_auto_planning_curvature.py

# 侧向 VRU 预警：代码走查与 WARNING / IMMINENT 对照

入口：同目录 [`side_vru_alarm_task.cc`](side_vru_alarm_task.cc) 的 `SideVruAlarmTask::Execute`。  
流水线位置：ClassifiedRisk **T7**（见 [`ClassifiedRiskTask流水线.md`](../../../docs/ClassifiedRiskTask流水线.md)）。  
配置：[`safety_guardian.conf`](../../../../configs/safety_guardian/safety_guardian.conf) 的 `classified_risk.side_vru.*`（下文数值按当前 conf）。

比侧向挤压简单：无宽侧带 soft TTC、无内收角、无横穿/纵向远离否决；**进 2m 高危带即告警**，升档仅靠侧碰 TTC 或间隙。当前 conf **`upgrade_enabled=false`** → 恒 WARNING。

```mermaid
flowchart TD
  start[Execute] --> gate[enabled + ego_speed]
  gate --> loop[遍历 processed]
  loop --> filt[IsVru + high_risk]
  filt --> grade[GradeSideVru]
  grade --> upg["upgrade_enabled? 否则强制 WARNING"]
  upg --> hit["left/right_hit = 高危带"]
  hit --> cap[CapLateral]
  cap --> conf[连续帧]
  conf --> out[side_vru_warn + 左右灯 + ledger]
```

---

## 0. 帧入口与全局门控

1. 读配置：`classified_risk.side_vru`、`ego_geometry`（半宽默认约 1.3m）。
2. 清本帧灯：`alarms.side_vru_warn.active = false`（左右灯不在此清，由命中后再置）。
3. `!enabled` → `Reset()` 后返回。
4. 自车速 `SpeedMpsOr(0) <= min_ego_speed_mps`（**0.2**）→ Reset 返回。
5. 取 `QueryProcessedPredictionObstacles()`；`confirmation_.BeginFrame`。

---

## 1. 逐障碍物：准入

1. **仅 VRU** `IsVru`（行人/骑行）；非 VRU 跳过。
2. **区域**：须 `ego_left/right_high_risk_area`（2m 高危贴身带）；否则跳过。
3. `NearbySide`（`|l|<6`，`s∈(-15,20)`）仅作调试计数，不参与命中。

---

## 2. `GradeSideVru`：定 severity

1. **侧碰接触**：LEFT / RIGHT / FRONT_LEFT / FRONT_RIGHT / **REAR_LEFT** / **REAR_RIGHT**（含后角）。
2. **间隙** `SideGapM` = `|SL_l| - ego_half - width/2`（`ego_body_area` → 0；**不用**朝向投影半宽；无 safety margin）。
3. `v_close` / `ttc_lat` 仅记账，**不定级**。
4. **IMMINENT**：
   - 侧碰且碰撞 TTC **≤ 2.0 s**；或
   - `gap ≤ 0.50 m`（**不要求**横向逼近；负间隙也会 ≤）。
5. 否则 **WARNING**（高危带在场）。

---

## 3. 升档开关、命中、确认、写输出

1. `!upgrade_enabled` → severity 强制 WARNING（当前 conf）。
2. 命中：`left_hit = left_hr`，`right_hit = right_hr`（只要高危带，无 soft/coll/gap 三路分拆）。
3. `CapLateralObstacleEvidenceSeverity`：分类最高 IMM；目标中心 `x < 车尾−10m` 时 IMM→WARNING。
4. `confirmation_.Observe` 连续 **≥ 2** 帧；`BetterCandidate`（severity → 更小 ttc_coll → 更小 ttc_lat → 更小 gap）。
5. 写 `side_vru_warn` + 对应左右灯 + `SIDE_VRU` 账本。

---

## WARNING / IMMINENT 对照

| 项 | IMM-A 侧碰 | IMM-B 间隙 | WARN 高危带 |
|---|---|---|---|
| **区域** | 2m 高危带 | 2m 高危带 | 2m 高危带 |
| **接触** | 要（含后角 L/R/FL/FR/RL/RR） | 不要求 | 不要求 |
| **纵向** | 不要求 | 不要求 | 不要求 |
| **间隙** | 不单独卡 | ≤ 0.50 m | 不要求 |
| **TTC** | 碰撞 TTC ≤ 2.0 s | 不要求 | 不要求 |
| **横向运动** | 不要求 | 不要求 | 不要求 |
| **内收角** | 不要求 | 不要求 | 不要求 |
| **升档** | 须 `upgrade_enabled` | 须 `upgrade_enabled` | 关则恒此档 |

说明：无挤压式 soft TTC / 慢离占用分路；WARNING = 高危带在场。

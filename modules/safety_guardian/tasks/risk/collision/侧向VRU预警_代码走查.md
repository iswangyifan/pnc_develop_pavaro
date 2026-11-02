# 侧向 VRU 预警：代码走查与 WARNING / IMMINENT 对照

比侧向挤压简单：无宽侧带 soft TTC、无内收角、无横穿否决；**进 2m 高危带即告警**。当前 conf **`upgrade_enabled=true`** → 可升 IMM；目标整体越过车头（或落后车尾）且纵向间隙张开速率 > `min_lon_departing_mps`（默认 0.5 m/s）时，IMM 最高压回 WARNING（`lon_depart`）。

```mermaid
flowchart TD
  start[Execute] --> gate[enabled + ego_speed]
  gate --> loop[遍历 processed]
  loop --> filt[IsVru + high_risk]
  filt --> grade[GradeSideVru]
  grade --> upg["upgrade_enabled? 否则强制 WARNING"]
  upg --> lon["lon_departing? IMM→WARNING"]
  lon --> hit["left/right_hit = 高危带"]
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
5. 算自车纵向包络 `EgoLonExtent`（供纵向远离限级）；取 `QueryProcessedPredictionObstacles()`；`confirmation_.BeginFrame`。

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

## 3. 升档开关、纵向远离限级、命中、确认、写输出

1. `!upgrade_enabled` → severity 强制 WARNING（当前 conf **开**，不走此支）。
2. **纵向远离限级** `IsLongitudinallyDeparting`（与挤压共用工具）：目标整体越过车头（或落后车尾）且 bumper 间隙张开速率 **> `min_lon_departing_mps`（默认 0.5 m/s）** → 若本为 IMM 则 **压回 WARNING**（并排重叠不限级；`<0` 关闭）。灯仍可亮，制动交给前向任务。
3. 命中：`left_hit = left_hr`，`right_hit = right_hr`（只要高危带，无 soft/coll/gap 三路分拆）。
4. `CapLateralObstacleEvidenceSeverity`：分类最高 IMM；目标中心 `x < 车尾−10m` 时 IMM→WARNING。
5. `confirmation_.Observe` 连续 **≥ 2** 帧；`BetterCandidate`（severity → 更小 ttc_coll → 更小 ttc_lat → 更小 gap）。
6. 写 `side_vru_warn` + 对应左右灯 + `SIDE_VRU` 账本。

调试 `gate`：`lon_depart` / `coll` / `imminent_gap` / `high_risk`。

---

## WARNING / IMMINENT 对照

| 项 | IMM-A 侧碰 | IMM-B 间隙 | WARN 高危带 |
|---|---|---|---|
| **区域** | 2m 高危带 | 2m 高危带 | 2m 高危带 |
| **接触** | 要（含后角 L/R/FL/FR/RL/RR） | 不要求 | 不要求 |
| **纵向** | 不要求；若已整段越过车头/车尾且间隙张开 > **0.5 m/s**（默认 `min_lon_departing_mps`）→ 压回 WARN | 同左 | 并排不限；越前后且张开快只限 IMM |
| **间隙** | 不单独卡 | ≤ 0.50 m | 不要求 |
| **TTC** | 碰撞 TTC ≤ 2.0 s | 不要求 | 不要求 |
| **横向运动** | 不要求 | 不要求 | 不要求 |
| **内收角** | 不要求 | 不要求 | 不要求 |
| **升档** | 须 `upgrade_enabled`（当前 **true**） | 须 `upgrade_enabled` | 关则恒此档 |

说明：无挤压式 soft TTC / 慢离占用 / fit_closing；WARNING = 高危带在场。IMM 可进动作层 C8。

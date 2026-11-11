# 侧向 VRU 预警：代码走查与 WARNING / IMMINENT 对照

**一句话**：VRU 进 2m 高危贴身带即告警；可比挤压简单得多——无 soft TTC、无内收角、无横穿否决、无六路 OR。

数值以 `safety_guardian.conf` → `classified_risk.side_vru.*` 为准。

```mermaid
flowchart TD
  start[Execute] --> gate[enabled + ego_speed]
  gate --> loop[遍历 processed]
  loop --> filt[IsVru + 高危带]
  filt --> measure[MeasureSideVru]
  measure --> grade[GradeSideVru]
  grade --> upg["!upgrade → 强制 WARNING"]
  upg --> lon["lon_depart → IMM 压回 WARNING"]
  lon --> cap[CapLateral]
  cap --> conf[连续帧 ≥2]
  conf --> best[BetterCandidate]
  best --> out[side_vru_warn + 左右灯 + ledger]
```

代码骨架：`MeasureSideVru` → `GradeSideVru` →（限级）→ `confirmation_` → `SideVruPick` / `BetterCandidate`。  
`ResolveGate` / `NearbySide` 只服务日志，不参与命中。

---

## 0. 帧门控

| 步骤 | 行为 |
|------|------|
| 读配置 | `side_vru` + `ego_geometry`（半宽约 1.3m） |
| 清灯 | 仅 `side_vru_warn.active=false`；左右灯命中后再置 |
| `!enabled` / 车速 ≤ **0.2** | `Reset()` 返回 |
| 准备 | `EgoLonExtent`；`QueryProcessedPredictionObstacles`；`confirmation_.BeginFrame` |

---

## 1. 准入（逐障碍）

1. **`IsVru`**（行人/骑行）；非 VRU 跳过。
2. **高危带** `ego_left/right_high_risk_area`；两侧都无则跳过。  
   **命中侧 = 高危侧**（碰撞/间隙只影响定级，不开新命中）。
3. `NearbySide`（`|l|<6`，`s∈(-15,20)`）→ 仅 `nearby=` 计数。

---

## 2. 量测 → 定级

### `MeasureSideVru` → `SideVruMetrics`

| 量 | 算法 | 是否定级 |
|----|------|----------|
| `side_coll` / `ttc_coll` | 侧碰（含 FL/FR/**RL/RR**）+ 碰撞 TTC | 是（IMM-A） |
| `gap_m` | **`VruSideGapM`** = `\|SL_l\| - ego_half - width/2`（`ego_body`→0；**不用**朝向投影半宽） | 是（IMM-B） |
| `v_close` / `ttc_lat` | 对 `hr\|\|coll` 侧取横向逼近 | **否**，只进账本/选优 |

> 与挤压的 `classified_alarm::SideGapM`（朝向投影半宽）刻意不同。

### `GradeSideVru`

1. 侧碰且 `ttc_coll ≤ imminent_ttc_coll_sec`（**2.0**）→ **IMMINENT**
2. 否则 `gap ≤ imminent_gap_m`（**0.50**）→ **IMMINENT**（不要求横向逼近）
3. 否则 → **WARNING**（能走到这里说明已在高危带）

---

## 3. 限级 → 确认 → 输出

顺序固定：

1. `!upgrade_enabled` → 强制 WARNING（conf 当前 **true**，不走）
2. **`IsLongitudinallyDeparting`**：整体越过车头/落后车尾，且 bumper 间隙张开 **> `min_lon_departing_mps`（conf=2.0）** → IMM 压回 WARNING（并排不限；`<0` 关闭）。灯可亮，制动交前向任务
3. **`CapLateralObstacleEvidenceSeverity`**：分类最高 IMM；中心 `x < 车尾−10m` 时 IMM→WARNING
4. **`confirmation_.Observe` ≥ 2 帧**；通过后累积所有确认目标的 `hit_left/right`（非仅最优）
5. **`BetterCandidate`**：severity → 更小 `ttc_coll` → 更小 `ttc_lat` → 更小 `gap`
6. 写 `side_vru_warn` + 左右灯 + `SIDE_VRU` 账本

调试 gate（不影响判定）：`lon_depart` > `coll` > `imminent_gap` > `high_risk`。

---

## WARNING / IMMINENT 对照

| 项 | IMM-A 侧碰 | IMM-B 间隙 | WARN 高危带 |
|---|---|---|---|
| **区域** | 2m 高危带 | 2m 高危带 | 2m 高危带 |
| **接触** | 要（L/R/FL/FR/RL/RR） | 不要求 | 不要求 |
| **间隙** | 不单独卡 | `VruSideGapM` ≤ **0.50** | 不要求 |
| **TTC** | 碰撞 TTC ≤ **2.0** | 不要求 | 不要求 |
| **横向运动 / 内收角** | 不要求 | 不要求 | 不要求 |
| **纵向远离** | 张开 > **2.0** m/s → 压回 WARN | 同左 | 只限 IMM |
| **升档开关** | 须 `upgrade_enabled` | 须 `upgrade_enabled` | 关则恒此档 |

无挤压式 soft TTC / 占用切片 / fit_closing / dwell。IMM 可进动作层 C8。

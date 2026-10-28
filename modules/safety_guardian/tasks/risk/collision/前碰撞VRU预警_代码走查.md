# 前向 VRU 碰撞预警：代码走查与 WARNING / IMMINENT 对照

架构同前车五入口 OR，差异：**无**横穿航向门、**无**对向排除、软近窗 **25 m**。

```mermaid
flowchart TD
  start[Execute] --> gate[enabled + v_gt_0p2]
  gate --> loop[扫 processed IsVru]
  loop --> regions[走廊_横穿_重叠_inside_ds_req]
  regions --> grade[GradeTtcAndDecelProximity]
  grade --> conf[连续帧 ge_2]
  conf --> out[front_vru_warn + front_warn + FRONT_VRU]
```

---

## 0. 帧入口与全局门控

1. 读 `front_vru_collision` + lon_brake / ego_geometry。
2. 清 `front_vru_collision_warn`。
3. `!enabled` 或 `speed ≤ 0.2` → Reset。

---

## 1. 候选过滤

1. `IsVru`（行人/骑行等；含尺寸门）。
2. **不做** `IsOncomingVehicle` 跳过。
3. 纯后 / 纯侧起源（不在走廊）且非（车头碰+TTC ok / `inside_ds`）→ 跳过。

---

## 2. 区域与 lead_ok

与前车相同：走廊（接触非侧/后）、横穿（FRONT_*/L/R）、`corridor_lead_ok` / `crossing_lead_ok`（领航车尾）。

---

## 3. 命中入口（OR）

| gate | 条件 |
|------|------|
| `corridor_coll_ttc` | 走廊 ∧ TTC \< **3.5** ∧ corridor_lead_ok |
| `corridor_near` | 走廊 ∧ 间隙 ∈ **[0, 2)** ∧ corridor_lead_ok |
| `crossing_coll_ttc` | 横穿 ∧ TTC \< 3.5 ∧ crossing_lead_ok（**无**航向门） |
| `overlap_coll_ttc` | 非走廊非横穿 ∧ 车头碰 TTC \< 3.5 ∧ corridor_lead_ok |
| `inside_ds` | 间隙 \< d_s×1.0 |
| `required_decel` | 走廊 ∧ 横向重叠 ∧ req ≥ **3** ∧ 当前近端面 lead_ok |

---

## 4. 定级

同前车 `GradeTtcAndDecelProximity`：升档资格 → IMM OR（gap / req≥3 / TTC≤**2.5**）。  
`soft_near` 距离窗 = **`hard_brake_distance_m=25`**（前车 60）。  
`CapObstacleEvidenceSeverity` 同前车。

---

## 5. 确认与输出

1. 连续 ≥ **2**；取**单个**最佳确认目标（最高档再比 TTC）。
2. HMI：`front_vru_collision_warn` + `front_warn`。
3. 账本：`FRONT_VRU`，`allow_brake=true`。

---

## WARNING / IMMINENT 对照

| 项 | WARNING | IMMINENT |
|---|---|---|
| **车速 / 对象** | v>**0.2**；VRU | 同左 |
| **入口** | 五入口任一 | 同左 |
| **横穿航向** | **无** | **无** |
| **对向排除** | **无** | **无** |
| **soft_near 窗** | — | ≤**25 m** |
| **定级** | 同前车 S-DECEL | 同左 |
| **连续帧** | ≥2 | ≥2 |
| **G-IMM** | 非主融合压回 | debug1 且 fusion≠8 |
| **HMI / 账本** | `front_vru_*`；`FRONT_VRU` | 同左，severity IMM |

# 前向 VRU 碰撞预警：代码走查

与前车同一套入口。差异：对象 `IsVru`；**无**横穿航向门；**无**对向排除；`imminent_ttc=2.0`；`soft_near` 窗 **25 m**；单代表目标。近距制动仅走廊内 `inside_ds`（无固定 bumper 近距门）。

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

1. 读 `front_vru_collision` + `lon_brake` / `ego_geometry`。
2. 清 `front_vru_collision_warn`。
3. `!enabled` 或 `speed ≤ 0.2` → Reset。

---

## 1. 候选过滤

1. `IsVru`（行人/骑行等）。
2. 不做 `IsOncomingVehicle` 跳过（对向 VRU 仍可走前碰）。
3. 纯后 / 纯侧起源（不在走廊、不在横穿）→ **直接跳过**。其余非走廊非横穿须车头碰+TTC（`inside_ds` 已要求走廊）。

---

## 2. 区域与 lead_ok

1. **走廊** `in_corridor`：`front_driving_area` 且接触非侧/后。
2. **横穿** `in_crossing`：左右 crossing + 已碰撞 + 接触 FRONT_*/LEFT/RIGHT。
3. `corridor_lead_ok`：碰撞 intercept ≤ 当前领航车尾（无领航则过；无碰撞则失败）。`crossing_lead_ok`：TTC 外推领航。`required_decel` 用当前近端面。

---

## 3. 命中入口（OR）

| gate | 条件 |
|------|------|
| `corridor_coll_ttc` | 走廊 ∧ TTC \< **3.5** ∧ corridor_lead_ok |
| `crossing_coll_ttc` | 横穿 ∧ TTC \< 3.5 ∧ crossing_lead_ok（**无**航向门） |
| `overlap_coll_ttc` | 非走廊非横穿 ∧ 车头碰 TTC \< 3.5 ∧ corridor_lead_ok |
| `inside_ds` | **走廊** ∧ bumper 间隙 \< d_s（横向重叠或车头语义） |
| `required_decel` | 横向重叠 ∧ req ≥ **3** ∧ 当前近端面 lead_ok；走廊不要求 TTC；横穿还要碰撞 TTC \< **3.5** |

`d_s`：0/10/20/40→**3**，60→**4**，80→**4.5** m。  
`req`：`(v_rel²/(2 s_brake) − a_lead)×1.2`。

---

## 3b. 走廊：报警

入口 `corridor_coll_ttc`。固定 bumper 近距已删。本入口只报警。

| 项 | 条件 |
|---|---|
| 对象 | VRU；v>**0.2** |
| 碰撞 | 车头碰 TTC `< **3.5**` + `corridor_lead_ok` |
| 连续帧 | ≥ **2** |
| 输出 | `front_vru_collision_warn` + `front_warn`；账本 `FRONT_VRU` **WARNING** |
| 动作 | 不进搜索、不制动 |

---

## 3c. 横穿：报警

入口 `crossing_coll_ttc`。无航向门。同时走廊命中时 gate 标走廊。本入口只报警。

| 项 | 条件 |
|---|---|
| 区域 | 左右横穿；接触 FRONT_*/LEFT/RIGHT |
| 碰撞 | TTC `< **3.5**` + `crossing_lead_ok` |
| 连续帧 | ≥ **2** |
| 输出 | 同上 HMI；`FRONT_VRU` **WARNING** |
| 动作 | 不进搜索、不制动 |

LEFT/RIGHT 且无横向重叠时锁 WARNING（升档资格只认 FRONT_*）。

---

## 3d. 重叠：报警 vs 制动

入口 `overlap_coll_ttc`。无航向门。不排除对向。

### 报警

| 项 | 条件 |
|---|---|
| 碰撞 | TTC `< **3.5**` + `corridor_lead_ok` |
| 留在 WARN | TTC ∈ **(2.0, 3.5)** 且 gap `≥ d_s` 且 req `< **3**` |
| 连续帧 | ≥ **2** |
| 输出 | WARNING；不进搜索 |

### 制动

| 加码 | 条件 |
|---|---|
| TTC | 车头碰撞 TTC `≤ **2.0**` |
| 间隙 | 横向重叠且 gap `< d_s`；无重叠还要碰撞 TTC `≤ **2.5**` |
| 减速度 | 横向重叠且 req `≥ **3**` |

---

## 3e. `inside_ds`：制动

须走廊；不要求 TTC。一命中通常 **IMMINENT**。走廊外即使 gap `< d_s` 也不走本闸。

| 项 | 条件 |
|---|---|
| 间隙 | bumper gap `< d_s` |
| 横向 | 当前横向重叠 **或** 车头碰 FRONT_* |
| 否决 | 纯后/侧 origin 本 Task 丢掉（对向不跳过） |
| 连续帧 | ≥ **2** |
| 输出 | `FRONT_VRU` **IMMINENT** → C1/C4 |
| G-IMM | 非主融合压回 WARNING |

---

## 3f. `required_decel`：制动

| 项 | 条件 |
|---|---|
| 走廊 | 走廊 ∧ 横向重叠 ∧ req≥**3** ∧ 当前近端面 lead_ok |
| 横穿 | `in_crossing` ∧ TTC \< **3.5** ∧ 横向重叠 ∧ req≥**3** ∧ 当前近端面 lead_ok |

横向重叠默认 **当前姿态**（`required_decel_use_current_lateral_overlap=false`）。`true` 时改用预测碰撞姿态 `future_lateral_overlap_m>0`。
| 连续帧 | ≥ **2** |
| 输出 | IMM → C1/C4 |

---

## 4. 定级

`GradeTtcAndDecelProximity`：升档资格缺则锁 WARNING。IMM OR：`gap_hit` ∨ `decel_hit` ∨ `ttc_hit`（TTC≤**2.0**）。侧向目标的 gap/req 升档见 **§6**。  
`soft_near`：无 body 碰、软 TTC\<3.5、横向重叠、距 ≤ **25 m**。非主融合 IMM 压回 WARNING。

---

## 5. 确认与输出

连续 ≥ **2** 帧；只留一个代表（最高档再比 TTC）。HMI `front_vru_collision_warn` + `front_warn`。账本 `FRONT_VRU`，`allow_brake=true`。走廊/横穿 TTC 只报警；`inside_ds` / `required_decel` 直接 IMM。

---

## 6. `side_upgrade_max_ttc_sec`：侧向 gap/req 升档

与前车同一套 `GradeTtcAndDecelProximity`。无**当前** Frenet 横向重叠时，gap / req 升 IMM 还要碰撞 TTC `≤ **2.5**`。TTC 升档不受此门。conf：`classified_risk.front_vru_collision.side_upgrade_max_ttc_sec`；**负数关闭**。

`side_ttc_ok` = 当前横向重叠 ∨ 参数无效/负数 ∨ 碰撞 TTC ∈ **[0, 2.5]**（无 body 碰时用软 TTC）。

拉开豁免（`opening.exempt`）为真时，`gap_hit` / `decel_hit` 不再升 IMM，碰撞 TTC 升档不受影响。见 §7。

| 升档 | 条件 |
|---|---|
| `gap_hit` | `side_ttc_ok` ∧ gap `< d_s` |
| `decel_hit` | (`side_ttc_ok` ∨ **req 横向重叠**) ∧ req≥**3** |
| `ttc_hit` | 不看本门 |

req 横向重叠跟 `required_decel` 同一开关：默认 `false` = 当前姿态；`true` = 预测 `future_lateral_overlap_m>0`。默认下无当前重叠时 req 仍要 TTC≤2.5；开关 `true` 且预测横向重叠成立时，req 升 IMM **绕过**本门。

`inside_ds` 入口仍要当前重叠或车头碰 FRONT_*。本门只拦升档后的 gap/req。

---

## 7. 拉开豁免（只压 gap / req 升档）

`opening_exempt_min_rel_speed_mps > 0` 才启用（现网 **4.0**）。命中后仍可 WARNING；豁免成立时 `GradeTtcAndDecelProximity` 丢掉间隙和所需减速度升档，**碰撞 TTC 仍可升 IMM**。

须同时：

1. 自车纵向车速 **< 20 km/h**
2. 目标纵向加速度有效，且减速度 **< 1.0 m/s²**（`a_lon > -1.0`）
3. 拉开速度 `v_obs − v_ego` **> 4.0 m/s**（已豁免目标退出阈 **3.0 m/s**，取与进入阈的较小值）
4. bumper gap **>** `max(1.3, 自车停车距离 − 目标刹停距离)`。自车停车距离用 `lon_brake.response_time_sec` 与 `inside_safety_dist_min_decel_mps2`；目标刹停用 `opening_exempt_obs_max_decel_mps2`（**6.0**，≤0 视为瞬停）

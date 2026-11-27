## 1. 要解决什么问题

SafetyGuardian 需要一条「自车未来一段时间会开到哪里」的轨迹，用来做：

- 与障碍物 / OCC 的车身重叠碰撞搜索与告警升级
- 驶出道路等预测类风险
- 调试可视化对照

不能只靠 Planning：人工驾驶或规划不可用时没有可靠规划几何；即使自动驾驶，也需要一条「按当前车身运动外推」的并行轨迹，用来补近端风险、对照规划。

因此系统维护两类自车轨迹，再附一条车道中心线作对照：

| 名称 | 角色 |
| --- | --- |
| **安全轨迹（Ego）** | 碰撞与风险主输入 |
| **横摆外推轨迹（YawRate）** | 按车身运动外推；κ 开时带路形补偿；也参与短时窗碰撞 |
| **车道中心线** | EM 自车车道几何 + 用 YawRate 的运动标注，主要用于对照与 κ 源 |

---

## 2. 总体思路

### 2.1 两条轨迹怎么分工

1. **每帧先建 YawRate**  
   始终是「车身运动外推」：纵向用滤波后的车速/加速度，横向用清洗+滤波后的横摆角速度积分。  
   开关 `yaw_rate_kappa_blend_enable` **只决定这条轨迹** 是恒定横摆，还是再往路形曲率收。

2. **再填 Ego（安全轨迹）**  
   - **接管且有可用 Planning** → Ego = 规划几何 + 纵向运动时域  
   - **未接管（或无规划）** → Ego = **本帧 YawRate 的最终结果**（含 κ 开/关后的外形）  
   - **跟随逃逸路径激活时** → Ego 用逃逸路径；YawRate 仍单独按车身外推（逃逸不是「未干预外推」）

这样：κ 相关参数只塑造 YawRate；未接管时安全行为与诊断外推严格同形，避免两套各自积分不一致。

### 2.2 流程概览

```
定位横摆 ω → 限幅清洗 → 主 EMA（日程用）
                      └→ 二次 rollout EMA（积分用）
纵向 v/a 滤波
选 κ 路径：编队 lead 历史 > EM 中心线 → 沿 s 平滑 + 跨帧 EMA
        ↓
建 YawRate（恒 ω 或 ω→v·κ）
        ↓
Ego：接管→Planning；未接管→拷贝 YawRate；逃逸→逃逸路径
        ↓
中心线：几何选道后，用 YawRate 的 v/a/t 标注
```

---

## 3. 横摆与纵向输入

### 3.1 纵向

- 车速、加速度分别做一阶滤波。  
- 预测积分时加速度过小可进死区，避免噪声抖减速。

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `speed_filter_time_constant_sec` | 0.3 | 车速 EMA 时间常数 (s)，0=直通 |
| `acceleration_filter_time_constant_sec` | 1.0 | 加速度 EMA 时间常数 (s) |
| `acceleration_deadband_mps2` | 0.12 | 预测用加速度死区 (m/s²) |
| `max_filter_gap_sec` | 1.0 | 滤波历史最大允许断档 (s)，超则重置 |

### 3.2 横摆清洗与双 EMA

定位给出的 `angular_velocity.z`：

1. **可选限幅（清洗）**：查表 Δω 限幅、和/或自行车稳态带宽；两路都开时取交集，空则回退查表。舵角**不写入**预测用 ω。  
2. **主 EMA**：清洗后再滤波，得到「快跟车身」的 ω，用于弯直分档日程。  
3. **二次 rollout EMA**：只在主 EMA 之上再滤一层，用于轨迹积分，让远点形状更稳。

定位横摆缺失时：方向盘有效则用自行车稳态公式回退；否则按 0。

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `yaw_rate_filter_time_constant_sec` | 0.5 | 主 EMA 时间常数 (s)，0=直通 |
| `yaw_rate_rollout_filter_time_constant_sec` | 1.0 | 积分用二次 EMA (s)，0=直接用主 EMA |
| `yaw_rate_steer_delta_table_enabled` | true | 查表 Δω 限幅 |
| `yaw_rate_steer_bicycle_band_enabled` | true | 自行车稳态带宽限幅 |
| `yaw_rate_steer_bicycle_abs_tol_radps` | 0.06 | 自行车半宽容差 (rad/s) |
| `yaw_rate_steer_validate_min_speed_mps` | 1.0 | 低于该车速不做限幅 (m/s) |
| `yaw_rate_steer_delta_deadzone_radps` | 0.01 | 舵几乎不动时的 \|Δω\| 死区 |
| `yaw_rate_steer_delta_eps_deg` | 0.3 | 舵角变化小于此视为未动 (deg) |
| （查表断点）`yaw_rate_steer_delta_speed_mps` / `_abs_deg` / `_max_dw_radps` | 见 conf | (车速, \|Δ舵\|) → 最大允许 \|Δω\| |

**分工**：主 EMA 管「出弯要不要快点收掉 κ 权重」；rollout EMA 管「线画得稳不稳」。二者解耦，避免出弯日程被二次滤波拖慢。

---

## 4. YawRate 轨迹怎么积出来

### 4.1 基本外推

- 时域：`sample_dt_sec` × 至多 `max_horizon_sec`。  
- 坐标系：自车坐标系（与 Planning path_point 一致）。  
- 每个采样点带位置、航向、弧长、速度、加速度、相对时间，以及牵引车（及挂车）占用几何。

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `enabled` | true | 自车预测总开关 |
| `sample_dt_sec` | 0.2 | 采样步长 (s) |
| `max_horizon_sec` | 4.0 | 最大预测时域 (s) |
| `coarse_window_sec` | 1.0 | 粗包络时间窗 (s) |

定位横摆有效 → 标记输入为滤波横摆；否则舵角回退或零横摆（便于排查本帧用了哪路输入）。

### 4.2 κ 外形（曲率补偿）在干什么

纯恒定 ω 在弯道上会「切弦」：近端还准，远端偏离车道。  
κ 外形的目标：在**近端仍信当前横摆**（利于近端 TTC），远端逐步往「路应该怎么弯」收，但不要全跟死（避免 lead/中心线噪声把尖端甩飞）。

开关关闭：全程恒定 ω₀。  
开关打开且有可用 κ 路径：

- 前一段 **hold**：仍用 ω₀  
- 之后 **smoothstep** 把权重爬到上限 `w_max`  
- 混合：`ω(t) = (1−w)·ω₀ + w·(v·κ)`，其中 κ 按当前弧长从 κ 路径上取值  

无可用 κ 路径时：退回恒定 ω₀（与关开关同形）。

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `yaw_rate_kappa_blend_enable` | **true** | false=恒 ω；true=ω→v·κ。**只塑造 YawRate**；未接管时 Ego 跟最终 YawRate |
| `yaw_rate_kappa_blend_hold_sec` | 0.4 | 直道侧：开始往 κ 收之前冻结 ω₀ 的时长 (s) |
| `yaw_rate_blend_time_sec` | 0.8 | 直道侧：权重从 0 smoothstep 爬到 w_max 的时长 (s) |
| `yaw_rate_kappa_blend_max_weight` | 0.60 | 直道侧：κ 权重上限 [0,1] |

### 4.3 κ 从哪来

优先级：

1. **编队跟随**且有前车历史路径 → 用 lead 历史曲率  
2. 否则若本帧选出了 EM 自车车道中心线 → 由中心线几何差分得到 κ(s)  
3. 都没有 → 无 κ，YawRate 为裸恒 ω  

路径在进混合前会：

- 沿弧长做短窗平滑  
- 再放到固定 s 栅格上做**跨帧 EMA**（抑制 lead 每帧重投影带来的远点抖动）

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `yaw_rate_kappa_path_filter_time_constant_sec` | 0.5 | κ(s) 跨帧 EMA 时间常数 (s)，0=关 |
| `yaw_rate_kappa_path_sample_ds_m` | 1.0 | κ 滤波 s 栅格间距 (m) |

Debug 里本帧 κ 源记为：`none` / `lead_history` / `ego_lane_centerline`。

### 4.4 弯直分档（situational schedule）

直道上 w_max=0.6 较保守；弯中希望更快、更贴路形。用主 EMA 的 \|ω\| 在 \[enter, full\] 上做 smoothstep，得到 `curve_u ∈ [0,1]`，再对 hold / blend / w_max 做直道↔弯中插值：

`有效参数 = (1−u)·直道 + u·弯中`

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `yaw_rate_curve_enter_radps` | 0.06 | \|ω\| 开始进弯的阈值 (rad/s)；≤0 或 full≤enter → 关闭分档 |
| `yaw_rate_curve_full_radps` | 0.15 | \|ω\| 视为满弯的阈值 (rad/s) |
| `yaw_rate_kappa_blend_hold_sec_curve` | 0.2 | 弯中 hold (s) |
| `yaw_rate_blend_time_sec_curve` | 0.3 | 弯中爬升时长 (s) |
| `yaw_rate_kappa_blend_max_weight_curve` | 0.92 | 弯中 w_max |

`curve_u` 再经**非对称**时域处理：进弯慢（防抖）、出弯快（避免 ω 已接近 0 仍卡在高 w_max 去跟 lead κ）。

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `yaw_rate_curve_u_filter_time_constant_sec` | 0.4 | 进弯（上升）EMA 时间常数 (s)，0=关 |
| `yaw_rate_curve_u_filter_time_constant_sec_down` | 0.08 | 出弯（下降）EMA；\<0 表示复用上升侧 |
| `yaw_rate_curve_u_max_step` | 0.08 | 进弯每帧 \|Δcurve_u\| 上限，0=不限 |
| `yaw_rate_curve_u_max_step_down` | 0.45 | 出弯每帧上限；\<0 表示复用上升侧 |

有效 hold / blend / w_max 与 `curve_u` 会写入 debug，便于回放对齐。

---

## 5. Ego 安全轨迹选型

| 条件 | Ego 来源 |
| --- | --- |
| 跟随逃逸路径有效 | 逃逸路径 |
| 自动驾驶（HNP_CONTROL）且有可用规划路径 | 跟踪误差平移后的 Planning 几何 + 纵向运动 |
| 其余（人工 / 无规划） | **拷贝本帧 YawRate 最终结果** |

说明：

- κ 开关**不会**单独再给 Ego 开一条积分路径；未接管时 Ego 就是 YawRate。  
- 接管时 YawRate 仍每帧保留，用于诊断、驶出道路、以及与主轨迹并行的短时窗碰撞。

---

## 6. 车道中心线（对照 + κ 源）

- 用 EM 车道在自车系下选「当前车道」：投影到各中心线，按距离/半宽/航向夹角筛，取最近。  
- 几何优先离散中心点，不足则采样曲线。  
- 输出长度按当前纵向运动估约 8 s 行驶距离，硬上限 150 m。  
- 在 YawRate 时域内，按弧长插值相对时间与 v/a；时域外只延拓 v/a，相对时间留空，避免假时间戳。

中心线**不是**安全碰撞主轨迹；有中心线时，也作为非编队场景的 κ 源。

---

## 7. 碰撞侧怎么用这两条轨迹

碰撞评估可对 **Planning/安全轨迹** 与 **YawRate** 分别搜重叠，再合并（取更早的可信 TTC 等）。

| 参数 | 现网 | 说明 |
| --- | --- | --- |
| `collision.future_trajectory_horizon_sec` | 5.5 | 主未来轨迹搜窗 (s) |
| `collision.yaw_rate_collision_horizon_sec` | 5.5 | YawRate 碰撞搜窗；实际取与主搜窗的较小值；≤0 禁用 YawRate 遍 |
| `collision.yaw_rate_no_kappa_upgrade_horizon_sec` | 1.5 | **无**中心线且**无** lead 历史（裸恒 ω）时：仅 YawRate 命中且要升级 IMMINENT/控车，TTC 需 ≤ 本值；有任一 κ 路径源则不截断 |
| `occ.yaw_rate_collision_horizon_sec` | 5.5 | OCC 侧同样语义 |

设计意图：裸恒 ω 远端不可信，升级要收紧；一旦有路形 κ（中心线或 lead），YawRate 外形更可靠，升级不再用 1.5 s 硬截。

---

## 8. 调试时建议看什么

| Debug 字段 | 含义 |
| --- | --- |
| `yaw_rate_rollout_mode_effective` | 0=恒 ω；1=正在做 ω→κ |
| `yaw_rate_kappa_blend_source` | `none` / `lead_history` / `ego_lane_centerline` |
| `yaw_rate_curve_u` | 弯直分档程度 0~1 |
| `yaw_rate_kappa_blend_hold_sec_effective` 等 | 本帧实际生效的 hold / blend / w_max |
| 轨迹 `source` | 滤波横摆 / 舵角回退 / 零横摆 |
| ActiveEgo `source`（perf） | `planning` / `yaw_rate` / `followed_escape` |

可视化可分别开关：规划原始轨迹、YawRate 轨迹、车道中心线及其占用盒。

---

## 9. 设计取舍（简表）

| 取舍 | 原因 |
| --- | --- |
| κ 只塑造 YawRate，未接管 Ego 拷贝它 | 开关语义清晰；人工驾驶安全轨与外推一致 |
| 近端 hold + w_max\<1 | 近端信车身，远端不完全跟死噪声 κ |
| 弯直分档 + 出弯快收 | 弯中要贴路；出弯避免高 w_max 粘在 lead κ 上 |
| 主 EMA 管日程、rollout 管积分 | 出弯跟得快，远点仍稳 |
| κ 跨帧 EMA | 抑编队 lead 重投影导致的尖端抖动 |
| 无 κ 才截断升级时域 | 裸恒 ω 远端不可信；有路形则可信更长 TTC |

---

## 10. 现网关键参数一览（速查）

**轨迹时域**

- `sample_dt_sec` = 0.2  
- `max_horizon_sec` = 4.0  

**横摆**

- 主 EMA 0.5 s；rollout EMA 1.0 s；查表+自行车限幅均开  

**κ 外形（开）**

- 直道：hold 0.4 / blend 0.8 / w_max 0.60  
- 弯中：hold 0.2 / blend 0.3 / w_max 0.92；enter/full = 0.06 / 0.15  
- curve_u：进 0.4 s / 步 0.08；出 0.08 s / 步 0.45  
- κ 路径 EMA 0.5 s，ds 1 m  

**碰撞**

- YawRate 搜窗 5.5 s  
- 无 κ 时升级截断 1.5 s  

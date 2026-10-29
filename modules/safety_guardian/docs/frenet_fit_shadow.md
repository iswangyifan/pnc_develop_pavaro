# Frenet 历史拟合调试

配置 `prediction_obstacle_processing.frenet_fit_debug_enabled` 控制计算，
默认 C++ 配置关闭，工程 safety_guardian.conf 中开启。选择
`collision.obstacle_trajectory_source = history_fit` 时也会自动计算，
并用于动态车身碰撞检测；默认 `legacy` 保留已有碰撞预测来源。

History Fit 模式优先使用可靠的 Frenet 轨迹，其次使用可靠的 XY 拟合。
历史不足、拟合无效或参考线不能覆盖完整预测时域时，整条轨迹回退运动学。
运动学回退只用原始感知 `native_vx/native_vy` 匀速外推，不使用加速度。
速度和运动方向在整个预测时域内保持不变；原始速度为零时保留当前车身朝向。
Frenet/XY 预测的速率始终取 `hypot(native_vx, native_vy)`，历史拟合只提供
运动方向和路径形状。Frenet 车身朝向随曲线转动，保留初始车身与运动方向的夹角；XY 保持初始朝向。
静态障碍物、软 TTC 和横向判据保持已有逻辑。
调试字段 `collision_prediction_source`、`collision_prediction_reason` 和
`collision_prediction_trajectories` 记录实际来源、回退原因及轨迹。
新日志的暂停步进直接使用这些轨迹，实际选择的 History Fit 点加大显示。
前置处理生成的碰撞轨迹在来源配置及时域一致时供碰撞检测直接复用，
静态目标不生成动态碰撞轨迹。XY 与 Frenet 拟合共用已转换的历史坐标。
每个目标仅保存参考线标识，`frenet_fit.reference` 保留为空数组，
参考线几何沿用帧中的参考线图层，避免逐目标复制。

每帧选择 `/pnc/ref_lines` 的主参考线：车道参考线优先，领航车参考线备用。
当前来源有效时保持；从领航升级到车道需要连续 0.5 秒有效。来源失效立即
回退。参考线须新鲜、几何有效且靠近自车；不进行领航参考线的跨帧形状检查。
历史点每帧重新投影到当前选中的参考线。

Frenet 拟合不限制自车最低速度；自车静止或低速时，只要参考线及历史满足条件，也可以计算。
规划提供新鲜有效的领航车位置时，沿同一基础参考路径投影，车辆位于
领航车前方超过20米且车身朝向相差不超过30度时，跳过XY/Frenet历史拟合，
保留历史采样，使用原始感知速度进行运动学碰撞预测。缺失领航信息时沿用原逻辑。
关注范围为牵引车/挂车尾部后 **20** 米至自车前端加车速乘 4 秒，横向为自车道和
参考线左右各 1.5 个车道宽度，即目标中心 `|l| <= 1.5 * lane_width`。车道宽度缺失沿用已有默认值。
以参考线弧长划分纵向范围，仅投影目标中心，退出增加 0.5 米滞回。
目标朝向与其中心投影点处参考线切向的夹角（折算到 0~90 度，沿参考线反向行驶仍可用）
超过 `frenet_fit_max_heading_diff_deg`（conf **40°**）时 `reason=heading_misaligned`，
退回 XY 拟合；夹角连续 `frenet_fit_heading_resume_hold_sec`（conf **1.4 s**）低于
`frenet_fit_heading_resume_deg`（conf **15°**）才恢复 Frenet，期间回到该值以上则重新计时。
该状态在 ROI 外也更新，斜插目标进入 ROI 前即锁定 XY。恒定 `(s_dot, l_dot)` 外推假设目标
沿参考线行驶，斜插/汇入目标会被外推成横穿车道。夹角写入 `frenet_fit.heading_diff_deg`。
风险触发强制拟合同样受此门限约束。
挂车尾部距离使用整车几何配置，作为沿参考线的近似范围。
`risk_triggered_frenet_fit_enabled=true` 时，上一帧碰撞任务对 `history_xy*` 命中目标登记的强制拟合请求，可在 hold（conf **0.5 s**）内 **bypass ROI** 仍算 Frenet（`reason=risk_triggered`），仅当 `obstacle_trajectory_source=history_fit` 生效。

只对入选目标重新投影历史：将缓存的测量位置用其对应自车位姿转到当前
车体系，再投影到本帧参考线，分别对 s(t)、l(t) 做线性回归。当前观测位置
作为预测起点，拟合斜率的比例与符号确定 SL 路径，转回 XY 后按几何弧长
以原始速率重采样。弯道侧向偏移时按目标路径距离推进，而非参考线距离。
原始速率为零时，预测位置保持不动。历史窗口、点数、时间跨度、
样本间隔门限复用现有历史配置。纵、横向残差仍记录，但不作为拟合门限。
最新历史点相对帧时间须落在 `±history_max_sample_gap_sec` 内，否则为
`stale_history`；帧时间取规划时间戳，最新测量允许超前帧时间。
s_dot 是参考线上的绝对弧长速度，
与现有减去自车速度的 SL_s_dot 不同；s_dot/l_dot 保留为历史诊断值，
不再决定预测推进速率。

每帧向前保留车头距离加自车速度乘4秒，再加10米余量及边界相邻点；
向后仍按筛选范围加目标最大观测速度乘历史窗口，并加10米余量。
原始弧长基准保留；历史或预测超出裁剪部分时
恢复完整参考线重算，只有真实参考线末端才触发截断回退。
裁剪后缓存线段几何；历史点用同帧投影 s 二分定位
前后 10 米的窗口。窗口搜索后用每 16 段的包围盒距离下界检查其余区域，
仅跳过不可能更近的块，保持全局最近点判断及端点不外推规则。

预测间隔 0.2 秒，时域复用 collision.future_trajectory_horizon_sec。
历史覆盖不足、拟合不可靠或范围外使用 fitted_heading 与原始速率生成 XY 预测线；
若 XY 拟合也不可用则不输出轨迹。参考线末端截断，不外推参考线。

Visualizer 的 Derived 图层提供：

- History Fit：统一用黄点显示，每个目标标注 Frenet Fit 或 XY Fit。
  Frenet 结果还标注障碍物 ID、参考线类型和 ID。
  参考线沿用已有图层，不重复绘制；历史 SL 样本保留在调试数据中，不在 XY 场景绘制。
- 暂停后使用预测时间步进显示预测位置；参考线截断处显示红点。

选中目标查看来源、失败原因、s_dot/l_dot、残差、历史样本和截断状态。
几何可变换到世界系，数值面板始终取原始 JSONL 帧。
沿用现有 x86 debug_frame JSONL 通路，ARM 不新增 JSONL 写盘。
旧日志无 frenet_fit 字段仍可加载。

# PNC 问题排查手册

架构、编译、日志目录、产出布局见 pnc 根的 `AGENTS.md`。本文件讲拿到一个 PingCode 问题后，怎么下数据、复现、定位、修复，是 `pnc-issue-resolver` skill 的细节手册。文中相对路径都相对 pnc 根（`asw/swcs/algorithm/pnc`，容器内 `/workspace`），`$S` = `skills/pnc-issue-resolver/scripts`，`$SP` = agent 的临时目录。

## 0. 总流程与硬规则

取问题 → 下 bag → 看实车数据 → 仿真复现 → 逐帧定位 → **汇报根因和方案，等用户确认** → 改码、编译、仿真验证、回归 → 用户说提交再提交 → **加入场景库**。

- **确认闸门**：用户没说"改"就不动代码。"分析一下原因"只分析。用户说"解决 / 处理 L4-xxxxx"或"走全流程"，按 `pnc-issue-resolver` skill 走：**改代码前一定先把方案发给用户确认**，确认后一路做到提交（新分支、不推送）和 PingCode 流转仿真待验证，只在 skill 列的停止条件处停。
- **只改用户负责的模块**：模块和负责人见 `owners.md`。根因在别的模块（或上游的定位、感知、预测、EM）时只排查不改，结论要能直接转给负责人：bag 时刻、topic、现象、后果。用户明确要求跨模块修改时再改。
- 提交在宿主机 pnc 仓库做，不在容器里 `git commit`。
- 临时文件放 `$SP`，不放仓库。
- 内网 GitLab（gitlab.dw.com）要开 UniVPN，`git pull/fetch` 报 502 或连不上就提醒用户开。
- **典型、有价值的问题才进场景库，加之前先问用户**：按类别新建 `skills/pnc-scenario-lib/cases/<问题号>.json`（标准见 `pnc-issue-resolver` 第 7 步和场景库 skill）。车身信号、系统/定位/主从两类不回归，不加；纯感知误检、感知输入错误、预测错误且规划不改的也不加。

## 1. 取问题

```bash
python3 skills/pingcode-bag-download/fetch_issue.py L4-35989 > $SP/issue.json   # 也可只传数字；stdout 是 JSON，登录提示走 stderr
```

- 任何编号都能取到：脚本在默认视图里按编号翻页。登录用自己的 PingCode 账号（环境变量 `PINGCODE_USERNAME` / `PINGCODE_PASSWORD`，或 `skills/pingcode-skill/.pingcode-credentials.json`），配置见 `pingcode-bag-download` skill。
- 标题格式：`【E2521_1927】【路段】【V2.12.3.2-26W39-RD】【测试项】 20260928_114604_现象描述`。依次是车型和车号、路段、实车软件版本、打点时刻、现象。
- **`description` 和 `comments` 一定要全文看完**。评论区常补充精确时刻（"图中时刻 12:43:55.376"）、现象和复测结论。截图和视频看不到，缺关键信息就问用户。
- 精确时刻的优先级：用户消息 > 评论区 > 标题里的打点时刻。

## 2. 下载 bag

"数据地址(L4)"字段分 `[ALG] [PNC] [CAN] [LOG]` 四段，脚本已经解析成 `qiepianhuju.pnc` / `.alg` / `.log` 三组 `{bos_path, bag_name, url, viz}`，原文在 `raw_html`。**字段非空就直接下 [PNC]，不探测、不摸排；为空说明数据组还没上传，告诉用户即可，不找别的途径**（2026-09-02 定稿）。

```bash
cd <pnc根>
URL=$(python3 -c "import json; print(json.load(open('$SP/issue.json'))['qiepianhuju']['pnc']['url'])")
NAME=$(basename "${URL%%\?*}"); DATE=$(grep -oP 'record_\K\d{8}' <<< "$NAME")
ls -la bags/$DATE/$NAME bags/$DATE/${NAME%.ebag}/$NAME 2>/dev/null   # 已经有了就不重下
mkdir -p bags/$DATE && curl -sS -L --retry 5 --retry-delay 3 -C - -o bags/$DATE/$NAME "$URL"
head -c 8 bags/$DATE/$NAME   # 期望 "#ROSBAG "
```

- **下什么**：
  - 只下 `[PNC]` 的 `pnc_*.ebag`，约 200–600 MB。
  - `[ALG]` 有 11 GB 以上，只在要看感知原始输入时才下，而且要串行下。
  - `[LOG]` 是车端日志 zip，查实车崩溃、报错、轨迹丢帧时才下。
  - `[CAN]` 不下。
- **存哪里**：pnc 根下 `bags/<START 日期>/<bag 名>.ebag`，容器内是 `/workspace/bags/...`。早期下载有的放在同名子目录里，查重时两处都要看。
- **403**：签名过期，重跑脚本拿到的还是旧签名。请用户从浏览器点"点击下载"，在 DevTools 里复制真实 URL 发过来，或者找数据组重签。
- `viz` 可视化链接给用户在浏览器看；agent 用 `ebag-reader` 读 ebag。

## 3. bag 基本事实

- 命名：`{pnc|alg}_{车型}_{车号}_pavaro_record_{START}_{END}.ebag`，时间是北京时间。
- **测试员打点后，系统自动切打点前后各 1 分钟**，所以 bag 约 2 分钟（实际约 116 s），打点约在第 60 s，问题一般发生在 50–60 s。例：L4-35989 打点 11:46:04，bag 是 `..._20260928114504_20260928114704`。
- ebag 是未压缩的 rosbag V2.1，消息体是裸 protobuf。用 `ebag-reader` skill 读（`info`、`schema`、`query`、`stats`、`changes`），不要转 ros2bag。消息内时间戳是 UTC epoch 纳秒。
- 关键 topic：

| topic | 内容 |
|---|---|
| `/pnc/planning`、`/pnc/ref_lines`、`/pnc/control(_debug)` | 主板实车规划、参考线、控制输出，可与仿真对比 |
| `/slave/pnc/*`、`/slave/localization/output` | 从板（主从切换问题用） |
| `/v2v/pnc/planning`、`/v2v/localization/output`、`/v2v/*` | 领航车 |
| `/localization/output` | 自车定位，100 Hz |
| `/perception/em/obstacles`、`/perception/em/prediction`、`/perception/em/predictionleadervehicle`、`/perception/em/lanes` | 感知障碍物、预测、领航车预测、车道线 |
| `/psc/state_output`、`/platoon/copmm` | 编队状态、领航车指令 |
| `/data_interface/chassis/chassis_info`、`/vehicle_body` | 底盘：方向盘、挡位、hnp 状态 |
| `/app_version` | 实车软件版本 |
| `/pnc/safety_guardian`、`/pnc/safety_control` | 安全层输出（AEB/AES 风险、紧急制动请求），排除安全层误刹先看它 |

- 仿真复现不出来时，先对比 `/app_version`（或标题版本）和当前分支，可能是代码已经变了。

## 4. 仿真复现

用 `$S/runsim.py`（宿主机执行，容器里跑 `logsim_web.sh --no-nginx`），到点自动停、日志按段拼好：

```bash
B=bags/20260928/pnc_E2521_1927_pavaro_record_20260928114504_20260928114704.ebag
$S/runsim.py $B 40 2026-09-28_11:46:08 $SP/base.log            # 规划；停止时刻 = 问题时刻后几秒，精确到秒
$S/runsim.py $B 40 2026-09-28_11:46:08 $SP/base.log --control  # 再带控制，控制日志在 $SP/base.control.log
$S/runsim.py $B 40 2026-09-28_11:46:08 $SP/ctl.log --control --no-planning   # 控制吃 bag 里的实车规划
$S/runsim.py $B 40 2026-09-28_11:46:08 $SP/base.log --safety   # 带 safety + safety_monitor
```

下面几条是手动跑 `logsim_web.sh` 时要注意的，`runsim.py` 都已处理：

- **查规划必须带 `-p`**，不带就不加载 planning，白跑。用户口述的命令常漏 `-p`，照抄前先核对。其他开关：`-c` 控制、`-safe` safety、`--slave` 从板角色、`--loop false` 不循环。
- **`-s` 默认 40**：让 planning 在问题前约 20 s 起跑，领航车历史、EUDM 状态、参考线都有时间建立。问题早于 55 s 时，取 `-s` = 问题秒数 − 20。不要从 0 跑。
- 回放默认无限循环，不会自己退出。到点用 `pkill -x pavaro` 停，脚本的 trap 会还原 dag 和 config。**不要用 `pkill -f pavaro`**：仓库路径里有 pavaro，会把自己的 shell 也杀掉（exit 137）。
- 启动前确认没有残留 pavaro，否则两个脚本会抢配置，`ebag_name` 被还原成 `/workspace/a.ebag`。
- 日志每约 10 s 轮转成 `pnc.planning_*.log`（开 EUDM 详细打印时约 1 s 一段），`pnc.planning.log` 是指向最新一段的软链，所以要按时间拼接；停止条件也要查全部段，否则错过停止帧，回放循环后日志里会叠好几遍。
- 起了仿真就守到跑完、看完结果，别在后台空跑。
- **一次跑完，离线分析**：先想好要看什么、要加什么打印，跑一次存档，之后都在文件上比。要基线就 `git stash` 跑一次，另存一份。
- 临时调试开关改 `output/.../conf/pnc/planning/planning.conf`，跑完改回。EUDM / MCTO 详细打印直接用 `runsim.py --eudm / --mcto`，会自动改回。
- 要看控制输出的方向盘转角：`runsim.py --control`（等于加 `-c` 并把 `output/.../module/control.module` 临时改成 `DEBUG`），控制日志里的 `steer_cmd_mpc_output` 就是转角指令（单位是度）。控制日志每帧有 `planning timestamp:`（它用的那帧规划的 bag 时间），按它对齐。仿真是开环的，自车状态来自 bag：实车被扰动之后，控制要纠这个偏差，所以只有问题时刻那几帧的转角变化能说明规划的影响。
- 只改 planning 的 `.pb.txt` 参数时，直接改 `output/.../conf/pnc/planning/planning.pb.txt` 就能生效，不用重编；用 sed 改之前先确认匹配唯一（`trajectory_weights` 和 `evaluate_weights` 里都有 `consistency`）。
- 看可视化用 DViz `https://traffic-viewer.deepway-inc.com/`，连接 `ws://127.0.0.1:8765`。

## 5. 读 planning 日志

- 行格式：`<墙钟时间> <tid> <planning> [DEBUG] file.cc:line msg`。行首是仿真运行时的墙钟时间，不是 bag 时间，**bag 时间只看 `traj_timestamp`**。
- **帧边界**：`planning_node.cc` 的 `traj_timestamp: 2026-09-28_11:52:12.60` 在每帧**末尾**打印，这一帧的内容都在它**前面**。按它切帧，不要把内容算到下一帧。
- **毫秒不补零**：`12.60` 是 12.060 s，不是 12.600 s。解析时把毫秒按整数读，再补成 3 位。
- **坐标**：规划输出在本帧定位的车体系下。跨帧比较轨迹前，先用同帧的 `truck localization: x y heading`（`planning.cc`）转到全局坐标系。这样换算会带来 0.1–0.3 m 的整条平移（起点也跟着偏），原因是日志里的定位位姿和轨迹实际所在的位姿不同步，属于测量假象，不是规划跳变。判断跳变要看 `Planned Path Point` 里的曲率帧间变化，或者看起点之后的形状差异。
- **横移看车道系**：车头和车道有 1° 偏角，10 m/s 下车体系里就有 0.17 m/s 的假横移，顺车道直走的预测看着像在往外退。判断轨迹或障碍物相对路面有没有横移，用同时刻 `/perception/em/lanes` 的车道线多项式（`curve_vehicle_coord`，position=1 左线、-1 右线）量到线的距离变化。
- 常用关键字：

| 关键字 | 位置 | 看什么 |
|---|---|---|
| `traj_timestamp` | `planning_node.cc` | 帧边界、bag 时间 |
| `truck localization` | `planning.cc` | 本帧自车位姿 |
| `x_diff_veh, y_diff_veh` | `planning.cc` | 帧间定位跳变，正常 < 0.01 m |
| `[MultiCandiOpt] candidate: lane=… label=…` | MCTO | 每个候选及对应的 EUDM 决策 |
| `[MultiCandiOpt] obst … treat=` | `constraint_projection.cc` | 每个候选里每个障碍物的处理结论：`treat=动作/侧`（guard/pass/yield/stop/blocked）、`why=` 哪条规则定的、`squeeze=`、冲突步 `steps=首-最深/步数`、`need_l` 和可走区间 `side=[ ]` |
| `[MultiCandiOpt] EUDM traj: t=` | MCTO | 候选的 EUDM 种子轨迹，打印在对应 candidate 行之前 |
| `REJECTED`、`penetration` | `admm_ilqr_solver.cc` | 候选被出口检查拒掉 |
| `lane_id: … Total cost: … Safety … LatConsist … Eudm` | `trajectory_evaluator.cc` | 候选代价拆项 |
| `Best lane_id` | `trajectory_evaluator.cc` | 本帧选中的候选 |
| `Planned Path Point` | MCTO | 最终输出路径点 |
| `All candidate trajectory optimizations failed` | MCTO | 全部失败，走 fallback |
| `[MultiCandiOpt] prepare=` | MCTO | 各阶段耗时 |

- 同时看 `pnc.planning.log_ERROR`、`pnc.log_ERROR`。崩溃搜 `receive signal:`（11 是 SIGSEGV）。
- 别肉眼翻原始日志。先用 `$S/frames.py` 出逐帧表（bag 时间、选中候选、各候选代价、输出路径横向位置、速度），在表上找跳变帧，再回原始日志看细节。

## 6. 按现象定位

| 现象 | 先查 | 常见根因、归属 |
|---|---|---|
| SafetyGuardian 一帧不返回、持续 `task is not submitted`，ARM 实车卡住但 x86 回放正常 | 找最后一条 `REF_LINE_FIT` 的下一个目标，检查原始 EM length/width；核对 `ComputeFrontGap` 的边长/0.5 转 int 与采样预算 | L4-47342（关联 L4-47223）：6017 长度 2.616e12 m，入口原本只有下限；采样数量越界转 int 是未定义行为，x86 最小验证得到负数、ARM64 指令可得到 INT_MAX。与 15:23:27.638 实车停帧高度吻合，实车栈待确认。安全层补 `(0.1,40] m` 尺寸门及每边 80 次采样上限（未提交）；上游坏尺寸归 EM。不要因 x86 不复现就排除计算量问题 |
| SafetyGuardian 对侧方同向电动车预测远期向自车靠拢，前向风险升级后输出强刹 | 同帧对照原始预测、history_frenet、后续观测（统一位姿/时间）；区分历史拟合残差与远期趋势误差；检查 crossing_coll_ttc、gap_inside_ds、s_brake_at_min | L4-47189：498 帧10909历史 l_dot≈+0.400 m/s，持续外推使2.4 s预测 y≈-1.570 m；小纵向投影净距约1.038 m经侧碰TTC门升级，no-room分支输出-5 m/s²，并非所需减速度0.935直接给出强刹。同向近并行远期衰减已实现（37273bda）；2026-11-27 追加当前目标前保须在自车尾部至前保之间的位置门，满足后按运动夹角决定权重，不加历史点数/三段趋势资格。原498帧前保已在自车前端之外，现保持未衰减预测，仅几何/单测验证；整包开关及真切入/横穿回归受执行权限阻断，不能宣称消除误刹。随后已最小修改无空间命令选择为max(a_req,配置下限3)，不再强制最大值；单测通过、整包待验证 |
| 判了让行（no_room/yield）规划却头 1 s 不减速、1–2 s 后才刹到 -4.5，车实际不减速 | 打印纵向墙每步 `need`（退到车尾后要比种子少走多少）、`retreat`、`behind` 和输出相对种子的 lag；看种子是否为它减速 | 墙只在退得到的远端压车尾、种子不减速，跟踪代价把刹车拖后。无空间让行已改为从起点按 1.5 m/s² 先退（012cd291，L4-40387）；切入/closing/快车先过仍是原逻辑 |
| 车道线和轨迹一起横移，障碍物不动 | `x_diff_veh`；`/localization/output` 帧间横移（正常 < 2 mm）；和 `/slave/localization/output` 对比（两边原点不同，要用经纬度转 ENU 再比） | 定位跳，归定位同事 |
| 轨迹几帧内左右抖 | 逐帧看 `Best lane_id` 和代价拆项，是不是两个候选来回切；参考线 lane id 有没有变 | 候选代价接近、切换没有门槛（`LatConsist` 负责这个） |
| 匝道/弯道同车道跟车时轨迹在领航车线和车道中心间来回跳 | 逐帧 `Best lane_id` 在 9999 和自车车道间切；对比 PF/LK 种子末速（`EUDM traj` 最后一行 v）和 `Progress`；`v2v acc raw/fitted`；EUDM 打印里 PF 未来的 `ego leading vehicle=` 是不是感知的领航车副本 | 领航车贴弯内走、两线差 1 m 多。上游：融合多发领航车目标、V2V 加速度跳。已加同车道离开领航车线门槛 60、加速度用速度拟合（e16e0efe）；EUDM 前 3 里没有 PF 时仍会跳 |
| 掉头中停车后挂 D 不起步：EUDM 种子一直刹停，或 EUDM 要起步但 MCTO 全拒急停，停车时方向被回正 | 开 EUDM 打印看 `FindLeadVehicleOnLeaderRefLine` 的 gap 是否为负、`KeyScenarios` 的 leader_s 是否在前方；实车 `candidate_trajectory` 的 vmax/代价；底盘 `steer_angle_actual`（方向盘转角，单位 rad）停车期间是否被回正；MCTO `penetration (hard …)` 压到的 OCC | 9999 掉头环线终点在领航车中心，车头角点被全局投影到自车后方尾段 → gap 为负；停车时规划起点沿用上一帧转角、停车轨迹回正，起步转角按机械限速爬升来不及避开右前障碍物。已改：GetSLBoundary 串段时以中心 s 就近重投影、静止时起点取底盘转角且停车轨迹保持转角（b23ab77f，L4-46436）；仿真 s≠0 时 9999 是补全路径，和实车不同 |
| 掉头/急弯出弯时轨迹先往一侧鼓、再往另一侧甩（画龙），末端每帧跳 1–2 m，候选没切 | 逐帧比 `Planned Path Point` 和同一候选的 `EUDM traj`（输出相对种子的横向差）；种子不跳、输出越偏越大就是 MCTO；`Planned Path Point` 的 kappa 是否 +→−→+；`curvature scale step 0/10/30/last` | 种子起点转角比规划起点小、回正受横向 jerk 限速，后段若仍按车身下弯道的大权重纠偏会甩过头。已改按步调曲率权重（0e143cd0）；剩下的平滑偏差来自 EUDM 种子起点转角 |
| 领航车急变道，自车轨迹冲过领航车线、贴路沿（种子没冲） | 车道系逐帧比输出、种子、领航车实际轨迹（领航车位置用 `leader_x/y_vehicle` + `truck localization` 累出来）；`Planned Path Point` 的 kappa 每 5 步变化量除以 `5·1.0·dt/v²`，是否整段贴 ±1；按线程拆求解，看 `line search failed` 次数、`ADMM reached maximum`；拿种子 `delta` 按速率上限截断前推，和输出比 | 跟领航车要的转角速率超过 MCTO 上限（1 m/s³）。上限只在前推截断（`ClampStep`），iLQR 反推不知道，求解停在初值，输出≈种子转角截断前推，回打被拖久而冲出；发布后起点航向被带偏，后面几帧冲出避免不了。已改为反推按盒约束处理转角（e33173ed，L4-37369）；残留：种子远端来自领航车预测，会甩出路外 |
| 领航车位置一帧跳几米到十几米、或航向一帧跳几十度（飘到别的车道/跳到社会车），9999 跟过去，自车点刹或往别处打 | `/perception/em/predictionleadervehicle` 逐帧看 `perception_obstacle` 的 position/theta（自车系）、`message_source`、`id`（感知 id）是否同帧切换；日志 `Lead vehicle pose jump`、`position jump detected` | 上游定位飘（L4-39341，融合→单源 pid 3→0 横跳 14 m）或感知/编队选错目标（L4-39819，id 切换前跳 13 m、航向跳 60°），归对应同事。planning 已加 `IsPoseJump`（6496a658）：相对上一帧可信位姿外推后横向 >2+1·dt m、纵向 >5+2·dt m、航向 >20°+20°/s·dt 判异常，报 `LeadVehicleFromEMError`，进 EMERGENCY_STOP；感知航向正好为 0 时不查航向 |
| 匝道分流鼻/路沿边上，9999 候选全被硬边界拒，选到主路车道或重用旧轨迹往一侧走（或输出急刹后跑到路沿外） | 拒绝打印 `road=excess=hard=`、`wall=0`；bag `/perception/em/lanes` 的 `left/right_road_boudary.road_boundary_type`（1 路沿 2 护栏 3 自然 4 虚拟 5 沟）和点位，看是否有横穿车道的连接段、路沿是否压在领航车轨迹上 | b258c629 按"宽度@s"推硬边界：最近距离宽度在鼻端往后投假约束，种子处一次线性化、输出减速后远端约束失真（L4-40930）。已改按真实折线几何建、按当前轨迹重建、种子平滑整形、间距 0.5 m（ab8df30c）。边界点序按道路方向，别按车头判（掉头会判反，L4-39470 回归踩过）。数据问题转 EM |
| 所有候选被硬边界拒（`REJECTED` 里 hard 大），复用 5 帧后 -1.5 急停；或停车后一直不起步；或掉头后轨迹往原来那条路拉 | 临时打印 `PrepareHardBoundary` 每侧起点越界量、起点最近点类型和有向距离，`CheckRoadViolation` 每步越界量和角点；bag 里 `/perception/em/lanes` 左右边界点的 x 是否随点序单调（画"点序-x"图）；自车后轴是否已在边界外、只是车角压线 | 三类：EM 边界点序折返，倒走段把路内外判反、远端判出界 8–10 m（L4-41507）；掉头从豁口（虚拟段）出去后 EM 还给原路，起点最近点是虚拟段、越界量记 0，后面各步被原路路沿往回拉（L4-40979）；车角压路沿起步，按 3 s 收回、静止 3 s 只走 4.7 m 收不回（L4-41502）。已改：Provider 丢往回走的点、起点后轴已在某侧外不用该侧、越界按路程 max(2 s×车速, 15 m) 收回（e1a07d5f）。锥桶和路沿夹道里停着不走（L4-41503）：判"让不开"用的是路宽层 0.3 m + 锥桶余量，硬边界 0.5 m 再把解推进锥桶被拒；硬边界间距已改按起点车速 0.3→0.5 m（a3543e18），低速贴着锥桶约 0.1 m 过。路口右转停住后车尾压"路沿→虚拟"过渡段不起步（L4-41306）：线段类型原按近端点取，路沿往开口里伸半段；已改为两端都硬才算硬（3a6e93b9）。停车后看到轨迹被换成原地不动，先查 `EPB apply, hold still`：领航车拉 EPB 时自车按规则驻车，不是 MCTO 问题。掉头快回正时全拒点刹（L4-41848，转 EM，MCTO 不改）：EM 把右边界类型给错，应为 4 虚拟却给 1 路沿，领航车已压过去；切到新路那帧边界才出现，车头已过线、后轴还在内，走车角收回，3 s 回不来。领航车压过的路沿先怀疑类型错；查 `/perception/em/lanes` 边界点数从 0 变多的时刻和前角有向距离。EM 数据问题转 EM |
| 选中的候选没变，但种子轨迹在跳 | 逐帧对比 `EUDM traj`；看 `lead_vehicle.cc` 的变道状态日志 | 领航车变道状态闪烁（`lead_vehicle` 归规划编队）；EUDM 本身的问题归同事 |
| 领航车变道时，种子偏离 9999 参考线（外凸或往回拉） | bag 里的 `/pnc/ref_lines` 有 9999 和各车道线（车体系），直接和种子对照；同帧 `ApplyGap: lead and ego on same lane` 打印次数突降，说明有步进了等空档；要看细节就开 `--enable_eudm_debug_print`，看 `lat_track_offset` | EUDM 等空档（`ApplyGapBasedPlanning` 把跟踪线换成目标车道中心 ± 偏移），归同事。常见诱因：目标车道拓扑上相邻、实际离得远（`/pnc/ref_lines` 里中心距远大于两个半车宽之和），偏移按紧邻算，跟踪线落在两条车道中间 |
| 无车道线时旁车道车超车，自车无故点刹（候选只剩 PF/C 或 `no feasible EUDM future` 走备份刹停） | `[EUDM/VirtualObs] record obst_id=`（PF/M 推演撞了谁、几秒）；开 `--enable_eudm_debug_print` 看 `COLLISION_TRAJ`，把自车和该车推演轨迹换到领航车实际轨迹的 s-l 下，和该车后几帧的真实位置比；`/perception/em/prediction` 里该车预测有几秒 | 预测只有 2.5 s，EUDM 推演里走完预测后由纯跟踪沿末段方向直行，弯道里横向偏向自车车道，被当成领航车线上的前车并追着领航车急刹，PF/M 判撞（L4-37520）。已改为推演走出预测路径后的重叠不算硬碰撞（039f5392）；残留：外推段它仍会被当成前车，远端减速。bag 里没有 `/perception/em/lanes` 时最易出现 |
| 无车道线时旁车超车或减速并到后方，领航车没变道，自车却往另一侧让（弯道里朝外、靠墙） | `[MultiCandiOpt] obst … treat=` 这一行的结论（`why=laneless_overtaker` 是无车道线后方超车被忽略）和 `reference shaped off`；用领航车实际轨迹的 s-l 比规划横移、障碍物横距；临时在 `AppendObstacleHalfPlanes` 打印每步墙要求的推移量 | 旧版无车道线并排车分支（fc35ebc8）加前 2 s 直线外推（2995595c），弯道里直线往外甩、判冲突把参考线外推几米；两者都回退后，旧的"后方超车留 1 m 并排净距"墙仍会推：两辆长车在弯道里按刚体算净距少算 0.3–0.7 m，无车道线又不截避让量。已改为回退两提交、无车道线时从后面超上来的车不横向让（629360e6，L4-37658/L4-37628）；残留：EUDM 选前车时把并排车（车尾没过自车车头、弯道里投影重叠几厘米）当前车，按负车距刹车 |
| 收费广场等处领航车没变道，自车轨迹突然向一侧跳、逐帧加大（PF 种子本身偏离领航车线） | 开 `--enable_eudm_debug_print`，看 PF 推演里 `FindGap`（目标车道、`overlap lane … (split)`、找到谁当 gap 后车）和 `ApplyGap: lat_track_offset=`；`lead_vehicle.cc` 的 `lane_id_` / `lv_dis2_nearest_lane_` 是否刚跨 2.8 m；`/perception/em/lanes` 车道线 type 是否 12（虚拟） | 领航车到宽车道中心线距离刚低于 2.8 m 被归进旁边车道，EUDM 当成领航车变道走 gap 逻辑，按分岔重叠把另一侧后车当 gap 后车，沿目标车道偏移参考线（L4-37683）。已改为虚拟车道线处不找 gap（0c49294d）；EUDM 归同事 |
| 领航车早已变完道，侧车让开后自车迟迟不跟着变道（lane_decider 已 LANE_CHANGE，轨迹仍留本车道） | 逐帧 `Best lane_id` 和 9999 / 本车道两个候选的 `Total cost` 拆项（`Comfort`）；9999 是否 `ADMM reached maximum`、`lane=… avoid=…` 两个超限量相等；`seed leaves the avoid cap` | MCTO 按参考点所在车道（领航车车道）算避让上限，自车起点在原车道，上限被"不比种子更紧"夹在种子上、零余量，解稍晚就越界、求解跑满，舒适度代价高输给车道保持候选；跨车道许可只看领航车自己在不在变道。已改：种子出上限的一侧停用上限，领航车已在别的车道时允许跨车道（c8562ee5，L4-37737） |
| 跟领航车变道被并排车挡住时，突然急刹（候选只剩 9999 两个、种子首步 a=-4） | 逐帧看 `cannot find ego lane id`、`Ref line id: … lane marking quality invalid`；`/perception/em/lanes` 的 `lane_mark.quality` 是否 1→0；开 EUDM 打印看 `EgoAgentForwardSimOneStep: leading_vehicle id=`（空、s=1e6）、`FindLeadVehicleOnLeaderRefLine … overlap=`、`CACC … desired_vel=0`；实车 `/pnc/safety_control` 的 `emergency_brake_required` 排除 AEB | 车道线质量失效，车道参考线全被丢，无自车车道；EUDM 只剩 PF，自车离领航车线远（横向不重叠）找不到前车，占位前车 v=0 被 CACC 当真，按 0 速跟车刹到 -4，MCTO 跟着种子刹（L4-37894，归 EUDM；车道线失效归感知） |
| 旁边车道有对向来车时急减速、轨迹左右抖 | `no feasible EUDM future`（改用备份减速轨迹）出现在哪些帧；`eudm-vs-raw max_dev`（EUDM 推演的障碍物轨迹偏离原始预测多少）；开 EUDM 打印看 `COLLISION_CHECK_FAILED`、`OtherAgents ... leading_id=ego` | EUDM 把对向车的前车选成自车，推演里刹停在挂车旁边，所有未来都判碰撞（归同事）；MCTO 在备份减速和正常候选之间来回切 |
| 路口轨迹一帧急转、一帧回到领航车方向（大幅甩） | 参考线打印里本车道带 `right_turn: true`、`is_death`，领航车却直行；候选 label 里 `LANE_KEEPING` 的终点横向；`Total cost` 拆项看 `Progress` 和 `PlatoonFollow`；PF 候选是否 `REJECTED`、EUDM PF future 是否 `cost=inf` | 本车道是转向专用道，EUDM 仍生成沿本车道的未来（`CheckAllowLaneKeep` 已加分岔判断：本车道离领航车线超过 7 m 就不生成，日志 `off leader line`）；跟领航车的候选被侧车挡掉，或 `PlatoonFollow` 封顶后被 `Progress` 抵消，就选中转弯候选 |
| 无车道线时领航车变道，自车往并排车那边挪、净距越来越小 | 日志 `cannot find ego lane id`；并排车的 `treat=` 行、`reference shaped`；求解器行的 `wall:`。相对路面的横移用护栏量：`/perception/em/obstacles` 里 id 4294967295 的 BARRIER 多边形，看自车和并排车离右护栏的距离各自怎么变 | 走廊跟着领航车线（9999 ± 1.1 m）走；并排车被当成后方车，只建 3 s 墙，还用 EUDM 推演（假设它会让）。已改为无车道线并排车用原始预测满时域建墙、守原侧（按随车速的完整横向余量 1.0–1.4 m）、种子投影。残留：感知预测不跟路弯，按直线预测 |
| 无车道线时旁边车道的车被预测并进自车车道，轨迹远端异常横移再拐回 | 并排车的 `treat=` 行；`reference shaped ... max shift`（几米就不正常）；`enters the reference at step`；拿输出远端 y 和同帧 `EUDM traj` 种子比 | 并排车整段时域守侧，它在预测里超到前面再并进来时，守侧墙把远端推出去。已改为只在并排的步守侧。残留：预测里它还在旁边就横穿自车路径时仍会躲（预测问题，实车没并） |
| 有车道线时旁车持续往自车车道挤，自车让到路沿后轨迹往它那边回、司机接管 | `squeezes ego`（挤压车：和车身纵向重叠、净距小于随车速的横向余量 1.0–1.4 m）；`no room within avoid cap ... drop behind`；求解器行 `wall:`。横移要在车道系量（见 §5 坐标），实车净距用 `/perception/em/obstacles` 多边形和 `/perception/em/lanes` 的 position=±1 线 | 让不开后只建纵向墙、横向墙被跳过，种子回车道中心把轨迹带过去。已改为挤压车用原始预测、按当前净距托底、种子投影，退到它后面的步也保留横向墙。残留：预测按顺车道直走，判不出持续挤压；减速偏晚（让不开才刹）；EUDM 种子仍回车道中心 |
| 路口出口地图车道到头、领航车变道，自车还有 ego_lane_id，却往并排车那边挪 | 参考线打印里自车车道 `right_turn`/`is_death`、`Lateral offset to cur ref line ... larger than 3.5`；EUDM `ego lane X is N m off leader line`；并排车是 `behind ego without eudm prediction, skip` 还是 `alongside`；`does not separate side vehicles` | `Frame` 选自车车道不设横向上限，车道到头后 id 还在，旧版 MCTO 只按 id 为空判无车道线，并排车被跳过或只守 3 s。已改为 `NoSeparatingLane`（分岔 >7 m、离车道 >3.5 m 也算），并排车前 2 s 取预测和直线外推中近的（2995595c）。残留：预测提前外拐，2 s 后余量仍会被吃（归预测） |
| 弯道里轨迹几帧内往弯内甩、接着急减速 | `reuse last trajectory`、`emergency stop.`；被拒候选的 `hard` 穿透来自哪个障碍物（`squeezes ego, clear=` 为负就是在车身里）；`/perception/em/obstacles` 里它相对自车的位置是否不动 | 感知误检贴在车身上（报着速度却相对自车不动，归感知），所有候选从第 0 步硬穿透被拒，复用上帧轨迹，超过 5 帧就急停。复用时坐标没换到当帧，轨迹粘着车头转（已修） |
| 横穿行人或让行时轨迹长度不对 | EUDM 种子长度和输出长度对比；`kCrossingYield` 链路 | 让行链路（`SolveCrossingYield`） |
| 几帧规划轨迹丢失 | `log_ERROR`、`All candidate … failed`、CheckInput 超时；车端 `[LOG]` | |
| 主从切换时打方向 | 真实接管时刻看 `/slave/soft/slave_heartbeat_output` 从 0 变 1、底盘方向盘命令冻结，不要看主板 topic 消失 | `TrajectoryStitcher::IsSlaveStandby`；仿真用 `--slave` |
| 灯光、挡位、EPB 不下发 | `hnp_status` | 未激活时 `FillVehicleSignal` 开头直接 return |
| 主板挂掉从板接管，停稳后没挂 N、没鸣笛 | 真实接管时刻看 `/slave/soft/slave_heartbeat_output` 0→1；`/slave/pnc/planning` 的 `stage_type`（30/31/32 = 急停 RECENTER/APPROACH/STANDBY）、`gear_request`、`horn_request`、`epb_request`；`/app_version` 看实车版本；仿真加 `--slave`，日志 `gear_request: … stage:`、`slave takeover: … horn:` | 挂 N：急停 STANDBY 且车速 <0.2 m/s 才发（0b91ea42，V2.13.1 及以前没有）。鸣笛：原来只转发编队指令（含切入/并行）和手动急刹，从板接管不鸣；已改为从板接管（MRM 且主板 /pnc/control 断超 0.3 s）起发气喇叭、停稳停（4d8e1570，L4-37624） |
| 跟领航车时社会车切进自车和领航车之间，自车不减速、追上去和它并排（再被另一侧静止车挤，规划往切入车那边拐） | `[MultiCandiOpt] obst … cuts into the reference at step …, min gap braking=…m -> longitudinal/too close`、`treat=yield/… why=cut_in`；EUDM 打印的自车前车 id（是不是还是领航车 99990）；逐帧 `Planned Speed Point` 速度是否降到切入车车速以下 | EUDM 不把切入车当前车，种子不减速；MCTO 原来判"纵向"就 kNoConflict，没人减速。已改为 kYield 自建纵向墙退到它后面（298a64dc，L4-38099）。种子不减速时墙和种子跟踪拉扯，maxit、MCTO 耗时增加、墙后加速，调终端权重无效，根治靠 EUDM 选切入车为前车 |
| 旁车与车头并排、略快，慢慢并进自车车道（预测仍是车道保持），规划往另一侧（护栏）躲 | 该车 `squeezes ego, clear=` 逐帧变小、`treat=pass/… margin_conflict` 的 `need_l` 变大；`/perception/em/prediction` 的 `maneuverType`（4 车道保持→3 换道）和 `velocity.y`；`closing in on ego at`、`closes in at … lat_gap/lon_gap/dv … gap in`、`why=closing_squeeze` | 挤压车按 1.0–1.4 m 余量横向补，预测不带横向趋势，切入判定要等预测转换道。已改为持续靠过来、不靠自车刹车就能在贴上前到车头前方的挤压车判要切进来：纵向让，横向最多守住当前位置，并排且净距 <0.6 m 才让（0f506e40，L4-39285）。别把退让减速度降到 1 m/s²、也别去掉能退到后面那几步的横向墙：38629 车 9 会贴到 0.1 m |
| 旁车并排挤（净距已在余量内），guardian 向侧边紧急转向躲，规划没先躲，guardian 退出后又往它那边回方向 | `/pnc/safety_guardian` 的 `debug.risk_assessment.primary_evidence.near.{gap_m,v_close_mps}` 和 `response_action.search.selection_reason`（`planning path still collides`）；该车逐帧 `treat=`（`brief_crowding` 冲突不到 5 步、`clear`）和 `close=`；`/perception/em/prediction` 该车预测横向是否一路往外偏；用 `/perception/em/lanes` 左/右线量车身边到线的距离差分，和感知横速比方向 | 感知航向偏约 3° 朝外，预测沿航向外偏，余量冲突只剩一两步被当短暂拥挤；判逼近要求感知横速与位置变化同向，横速反了 `close=0`（L4-47868）。已改为挤压车前 3 s 按自车车道横向保持当前位置（442a86a3），并排段提前约 1.7 s 判 pass。残留：从后方追上、实际急刹的快车，预测匀速，1.3 s 内就“开过去”，冲突窗口太短够不着，仍靠 guardian |
| 旁边车道车实际不动、预测线往自车车道弯（如沿地图过路口并道），跟随车频繁点刹（规划先刹 -2.5 再加速，帧间时有时无） | 逐帧该车 `treat=` 在 `cut_in`/`far_conflict`/`clear` 间切；`cuts into the reference at step A, 0.2m deep at step B`；`ADMM reached maximum`；种子和输出 0.5 s 处 a 对比（输出刹、种子不刹是 MCTO，种子自己刹看 `[EUDM/VirtualObs] build ... a=`）；`/perception/em/lanes` 的 `hdmapLaneData` 看地图连接段 | 余量冲突起点卡在 2.5 s 远端门槛两边、原始预测只擦进参考线几厘米，切入让行逐帧开关。已改为远近按车身切进那一步判（与余量起点取晚的）、切入要侵入 ≥0.2 m（231ce1f9，L4-38811）。残留：EUDM PF/C 虚拟障碍物前馈推演里该车的急刹 a（0/-1.6/-4 逐帧跳），归 EUDM |
| 无车道线时右后方来车，跟随车短暂向一侧猛打方向（路径一帧横跳 0.6 m，几帧内来回） | 后方车的 `treat=` 行在 `yield/… why=no_room` 和 `laneless_overtaker` 间逐帧切换；`enters the reference at step`；车身重叠 `steps=-1-30`、`depth` 在 0.05 死区附近；bag 里它实际有没有并道 | 预测里它在时域末端并进自车路径、车身重叠，旧版"无车道线后方超车不让"只在车身不撞时生效，一撞就按横向让行推向另一侧。已改为车身冲突也不让，种子已撞上的步出口检查不判拒（5bb4507d，L4-38285）；单帧复用残留 |
| 施工路段锥桶侵入车道，轨迹往另一侧偏、贴护栏，伴随额外刹车 | 锥桶（BARRIER sub_type 11–16）的 `treat=pass/… margin_conflict` 或 `yield/… no_room`；输出相对种子的横向差和减速差；护栏 OCC 有没有进 MCTO（日志里 `obst occ_` 的 treat 行）；用 `/perception/em/occ_polygons` 和车道线量锥桶到护栏的走廊宽 | 锥桶按车辆余量 1.0–1.4 m 推轨迹；`no_room` 对侧方静止目标还建纵向墙导致刹车；车速 >30 km/h 时 OCC（护栏）不进 MCTO，另一侧只剩车道线外 0.5 m 的避让上限。已改：静止小目标横向余量减 0.4 m、路沿/OCC 间距 0.3 m、侧方静止目标车身不撞不刹（024ab540，L4-38438）；OCC 门槛改 72 km/h（2b2e024c，L4-38270）。残留：跟领航车让行的那部分偏移 |
| 跟车持续偏一侧（无接管，控制同事评论"规划相对前车历史轨迹偏"），9999 参考线在自车处偏、领航车处贴合 | 用感知车道线做统一参照，比自车、`/pnc/ref_lines` 9999、规划、领航车当前点（日志 `leader_x/y_vehicle`）的车道偏移；在 `LeadVehicle::GenerateReferenceLine` 临时打印历史点和参考线，分清是历史点偏还是拟合偏；`/localization/output` 的 `local_localize_result.euler_ypr.x` 对比 local 位置轨迹 ±2 s 的行驶方向 | 定位航向比行驶方向偏（L4-38297：ESKF 偏左 0.33°）。EM 用偏的航向把领航车放进 local，规划再用当前偏航向转回车体系，旧历史点误差 ≈ 航向偏差 × 记录后行驶距离。归定位（王雅菡）。别先怀疑预测外甩/平滑：截断领航车预测到 4 s 参考线完全不变；主从板对比区分不出（同算法） |
| 被目标车道静止车挡着、领航车已变道，过了静止车后低速并线方向猛打（一帧内种子横跳 1–2 m，候选不变） | `seed_vs_out` 式逐帧比 9999#0 种子和输出；开 `--enable_eudm_debug_print` 看 `FindGap`（静止车当 gap 后车）、`using persisted lat_track_offset_=3.49` → `lead and ego on same lane, return`；`curvature scale step` 是否 ≈9（领航车变道弯被当路弯）；实车比 `/v2v/data_interface/chassis/chassis_info` 领航车转角 | EUDM 空档偏移一步清零，纯跟踪预瞄约 10 m 直接贴领航车线（L4-38794）；MCTO 帧间一致性只管前 2 s，跳最大的 2 s 处不受约束。已改 `consistency_time` 2→3 s（3e5047c6）：峰值 140°→88°。不采用：EUDM 预瞄加长（L4-34873 偏车道中心）、曲率 scale 封顶/置 1（效果小或求解刹停） |
| 锥桶在车道边缘（离车身 0–0.3 m），领航车正常过，跟随车点刹（规划首段 -4、持续约 3 帧） | 种子首步 `EUDM traj` a=-4；开 `--enable_eudm_debug_print` 看 `EgoAgentForwardSimOneStep: leading_vehicle id=` 是不是锥桶、`LAY1_FIRST_STEP_CUTIN`、`CACC ... leading_v=0`；LK 未来 `COLLISION_TRAJ obs <锥桶>`；MCTO 锥桶行 `treat=pass/right why=no_room`（不建纵向墙） | EUDM 选前车横向范围车宽 ±0.8 m（`forward_simulation.cc` `lateral_range` 写死），不区分静止锥桶，PF 把边缘锥桶当 v=0 前车按首步切入刹到 -4；LK 被严格碰撞检查判撞。MCTO 只是跟种子（L4-38798，归 EUDM） |
| 跟领航车变道时，前方远处（40–50 m）有慢车，种子首段突然刹约 1 s 再加速（领航车在加速、主目标 CACC 为正） | 开 `--enable_eudm_debug_print`，看 PF/M 首个动作里 `EGO_CACC_SECOND id=… second_acc= primary_acc=`；`FindLeadingOnLane skip … obs=<id>` 从 `no_cutin_tendency` 变成放行；用 `/pnc/ref_lines` 量它在自车车道和 9999 上的 l；实车比规划、`/pnc/control` 的 `acceleration`、定位速度差分 | EUDM 次近前车（07f45fbc）：只扫当前车道，不看领航车线；次近 CACC 的 `v_ref` 设成它的速度使 gap 融合失效，位置项封顶 +1.5，所以 gap 大时 acc=-0.4×Δv+1.5，和距离无关，取 min 压过领航车（L4-42141，48 m 外 -1.68）。MCTO 只是跟种子。归 EUDM。控制和制动再放大：规划 -1.7、指令 -3.17、实际 -4.9 |
| 弯道出口编队跟车无故点刹（领航车在加速、间距充裕，车却被刹停再拉回，一停一走） | `EGO_CACC_IN id=<旁道车>` 且 `lead(gap,..)` 为负（自车前缘已越过它尾缘）；`final leading_id` 在领航车和旁道慢车间切换；实车无 AEB（`/pnc/safety_control` 空） | EUDM 闭环推演里自车沿领航车参考线切弯越出车道后，被超越的邻道慢车靠航向噪声过切入判据、经 `path=compare` 被选成主前车，CACC 拿负间距 `ApplyCutInAdaptation` 给到 -2.85，种子减速到 2.5、MCTO 跟随。已改：`lateral_out_of_ego_range` 在纵向并排时也做横向过滤（净距 0.8+1.0，0.8~1.8 过渡带留给切入判据）（0f6879c1，L4-41846）。同向并排邻道车贴上来后 MCTO 挤压车刹停是设计行为，不改。教训：kMinLateralSpeed 提 0.1 会让 L4-38798 锥桶走廊偶发触发 6 帧 estop 锁存，别动 |
| 邻道大车（挂车）从侧后方超车、在自己车道内不压线，跟随车点刹（规划 0.3–0.7 s 处刹到 -3 再加速，EUDM 种子不刹） | 实车 `/pnc/planning` 轨迹整段 a（首点 a0 看不出来）和 `candidate_trajectory` 种子对比；该车 `treat=yield/… why=no_room`、`no room within avoid cap … drop behind`、`faster=true body_conflict=false`；它之前是否 `behind ego without eudm prediction, skip`（EUDM 一纳入就开始建墙） | 大车余量 1.28 m 大于实际净距约 1.07 m，避让上限内留不出；它更快但 `faster_pass` 要求 5 s 内超到车头前方，12.8 m 挂车相对速度 3 m/s 要约 9 s，落入 no_room 从起点退到它后面。已改为这类快车也按守位处理、横向守当前位置不刹车（85e0afd4，L4-46936）。控制把 -2.9 放大到 -3.9 |
| 邻道大车超车、在自己车道里居中直行，跟随车点刹（判 `closing_squeeze`，种子不刹） | `closing in on ego at` 的横速和该车在车道系的横向位置变化是否一致；`/perception/em/prediction` 的 velocity 方向对比车道切线（车道线多项式求导）和 theta；用车道线量它车身到自车车道线的距离 | 感知大车速度方向偏 1.5°（航向正常），高速下报出 0.6 m/s 假横速，被判切入、从贴上那步建纵向墙。已改为横速再用横向位置 1 s 变化量校验取小（104fe189，L4-47549）；速度方向偏差转感知 |
| 弯道里弯内侧邻道快车（大车）超车，跟随车点刹（判 `no_room`，`faster=true`，种子不刹） | 临时打印 `SeedMovesToward` 结果、`approach_speed`；用车道线量大车原始预测到自车车道线的距离是否随时间变小（预测没跟上弯道）、种子相对车道中心是否其实在远离 | 预测沿偏了的速度方向直线外推、斜进自车车道造成余量冲突；`SeedMovesToward` 原按起点法向量，弯道里种子顺车道走也算"靠近"，`approach_speed` 只看感知速度，快车先过/守位都被挡。已改为按自车车道横向坐标判、approach 用横向位置校验（885ed3cf，L4-47472）；预测未跟弯归预测/感知 |
| 掉头/急弯中停车后不起步，每帧轨迹一模一样（起点 v=0、a=0，零点几秒后才动），控制给 -2 驻车、方向盘锁死 | 实车 `/pnc/planning` 的 `stitcher_info` 拼接点 v/a 是否恒为 0、起点曲率是否每帧等于方向盘实际转角换算值；`Planned Speed Point: 0` 的 a 是否为 -0 | MCTO 转角跟不上种子时先原地打方向（第一步 a=0），拼接点每帧又重置成实际转角、控制静止不转向 → 不动点。已改为上一帧要起步时沿用其曲率（adf5db76，L4-47982）；别在 MCTO 里禁原地打方向或强制起步加速，优化器会蠕动/刹回绕过去 |
| 掉头/急弯里离领航车很远（前车被感知丢掉、或切入车让完）时猛加速，车速远超弯道限速、横向加速度 2–4 m/s² | 开 `--eudm`：`CalculateDesiredSpeed lane=9999` 的 `speed_limit_by_kappa`/`max_centric_a`，反推 √(a/v²) 得它用的曲率；`EGO_CACC_IN` 的 gap 与 s_desired、ego_v 对 v_desired；修复后看 `EGO_SPEED_CAP` | CACC 位置项按截断误差 15 m 给 kP×15=+1.5，弯道限速只进速度项（kV=0.4），稳态超限速 3.75 m/s；领航车线 `SmoothKappaLocal` 曲率截 0.03 让限速再偏高。已加追间距时不超弯道限速（47c46f26，L4-47992）；0.03 截断未改（按真实曲率限速约 1.2–1.4 m/s，比领航车慢很多，需连限速表一起调） |
| 停车位置、速度、刹停 | `speed_decider`、`speed_optimizer` | 速度规划同事 |
| 障碍物预测轨迹异常 | `/perception/em/prediction` 原始数据 | 预测同事 |
| 挂车扫到障碍物 | — | 挂角来自感知，精度很差，不能拿来建挂车位姿 |
| 单车头跟车时，后方/侧后慢车也触发横向让行（往护栏/路沿推） | 截图或 `/hmi/vehicle_config` 的 `towing`（1 带挂 2 不带）、`/perception/em/predictionleadervehicle` 的 `pred_hmi_veh_conf.towing`、`/data_interface/chassis/vehicle_body` 的 `is_trailer_jointed`、`/perception/em/inner/lidar_trailer_detection` 的 `valid` 是否一致；该车 `treat=` 是否 margin_conflict | 底盘对单车头仍报挂接，MCTO 自车轮廓带虚拟挂车（48 km/h 后伸约 5.7 m），车尾后的慢车被当并排（L4-46255）。已改为是否带挂以 HMI towing 为准、未知才用底盘（960b2c55，fix/ego_trailer_from_hmi） |
| 规划先刹到接近 0、后段又猛加速，加速度上限逐帧涨 | 回放必须带 `-c`（`-p` 没有控制写回）。看 `all candidates rejected, output` 帧数，`no room ... -- stop/yield` 走哪支；`occ_N` 按序号回 prediction 查速度 | L4-42326：车尾 polygon 漏出且速度为 0（感知），全候选被拒后发布被拒轨迹，写回棘轮放大。已修见 MCTO 设计文档 v1.0.18 |
| 收费站社会车（或其他目标）停在收费亭前，跟随车不跟停、低速一直往前蹭，最后靠安全层刹停 | 收费站阶段不走 EUDM/MCTO，`frames.py` 出空表；直接 grep `speed_decider.cc` 的 `id, distance:`、`find target obstacle`、`override target_obstacle to stop obstacle`、`[min stop distance]`、`ff: s_gap`；控制日志 `Stop Point Logic: approaching ... cmd=` 与 `lon_controller.cc a_cmd` 对比。开环验证纵向要把重规划阈值临时设 0.5 | speed_decider 停车墙在领航车车身内就把目标改成停车墙，不看更近的社会车，社会车只剩 front-front 约束（进安全距离后只给 -v²）；min_stop_distance 按墙下发，控制定点停车按墙距离覆盖纵向控制器（-1.0 → -0.1）。已改：墙前任何目标保留为跟车目标且不下发停车距离，控制定点停车与轨迹跟踪取 min（284c8463，L4-47429）；速度规划、控制归同事 |
| 跟车出弯时自车比领航车多往弯内偏，图上领航车历史点向弯内凹一段、前后都正常 | `/perception/em/predictionleadervehicle` 的 `message_source` 是否同段由 2 切 1；`/v2v/localization/output` 的 `global_localize_state`；用 lat/lon 换到同一自车系比感知位置和 V2V，看横向差和航向差。比之前先把真值、历史点、9999 放到同一时刻的自车位姿下，差 0.3 s 远处会多算 | L4-42351：领航车定位 state 18 后切感知源，约 2.4 s 位置滞后 0.35 s，配 lidar 时刻位姿在转弯中偏约 1 m。归 EM，planning 如实拟合 |
| 跟领航车借道绕行本车道静止车，绕到一半方向回正、突然加速贴近静止车导致接管 | 逐帧看 `Eval candidate` 和 `Total cost` 拆项（`Progress`、`Eudm`）：EUDM 最优是否为 `PF/BORROW`、评估器却选中了 `PF/MODERATE`；看 `overrides EUDM BORROW`；控制 `steer_cmd_mpc_output` 是否突然回落 | BORROW 为绕行安全主动限低速（约 2 m/s），相对未减速普通候选在 Progress 上落后 200–300 分，EUDM 偏好封顶（60×3=180）压不住，评估器中途翻盘；且 `ComputeSafetyCost` 原未按 `rear_axle_to_center` 前移牵引车中心（L4-47875）。已改：EUDM 首选 BORROW 且有效时评估器保留 BORROW 候选并修正安全代价车体中心（6c759b4c） |

表里多数是规划（MCTO、EUDM、编队）的条目。控制、安全、速度规划的问题排查完，也按"现象 | 先查 | 根因、归属（提交号、问题号）"加一行，后面的人和 agent 就能直接对上。

## 7. 汇报与修复

- **汇报**分三块：
  - 【现象】bag 时刻（`HH:MM:SS.mmm`，同时给 bag 内秒数）和证据（日志原文或数字）。
  - 【根因】文件:行号和触发条件。
  - 【方案】改哪里、为什么，以及能量化的验证判据。
  然后等用户确认。
- **改码**：
  - 风格和周边代码一致。注释 1–3 行，说大白话。
  - 辅助函数做成所属类的 static 成员，不要放匿名命名空间。
  - `planning.cc`、`trajectory_stitcher.cc`、`local_view.h` 是 CRLF 换行，改完用 `git diff <file> | cat -A` 检查有没有整文件换行变化。
- **编译**：
  - `$S/build.sh $SP/build.log`：编 common + planning + configs（`build_pnc_packages.sh`）；改了控制、安全加 `-m control` / `-m safety` / `-m safety_monitor`。容器没起、CMake 要重新配置它会自己处理。
  - `modules/configs` 下的 `.pb.txt` 也要编译才会部署到 `output`。
  - 报 aarch64 编译器错误时，先 `ln -sfn build_acu-linux-x86_64 build`。
  - 不要用 `./build.sh -qm`，它会清空 `output/`。
- **验证**：
  - 用同一个 bag、同样的 `-s` 跑一次，给出修改前后的量化对比，例如候选切换次数 9→3、最大路径跳变 1.16→0.97 m。
  - 再挑 1–2 个近期别的 bag 回归，确认没有副作用（比如这一项改变选择的帧数为 0）。
  - 改动涉及 MCTO、EUDM 接口、场景切换这类会波及别的场景的逻辑，或者用户要发版，按 `pnc-scenario-lib` skill 跑场景库回归。
- **环境反复出问题时**：编译或仿真跑不通、崩溃、库版本不一致，别连着修环境。把链路每一环的 `AINFO` 加好（统一前缀，方便 grep），交给用户编译运行，说清看哪行日志、期望值是多少。
- **提交**：用户说提交（或全流程模式验证通过）才提交，在宿主机 pnc 仓库执行，新建 `fix/<模块>_<主题>` 分支，不推送。推荐格式：英文标题 `fix(<模块>): <一句话> L4-xxxxx` + 中文分条正文 2–3 条，末尾加 `Co-Authored-By`，按实际执行修改的 AI 模型和 agent 框架如实署名（如 `Co-Authored-By: GLM-5.3 (OpenCode) <noreply@z.ai>`），不要照抄固定名字。

## 8. 场景库回归

见 `skills/pnc-scenario-lib/SKILL.md`：历次实车问题的用例表（随仓库），批量回放、指标对比、缺 bag 时从 PingCode 下载。

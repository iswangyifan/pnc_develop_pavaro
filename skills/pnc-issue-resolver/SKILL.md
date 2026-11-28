---
name: pnc-issue-resolver
description: "Use when user gives a PingCode L4 ID (or a pavaro bag + problem time) to analyze, fix, or fully resolve a PNC bug (planning / control / safety) — from bag download through sim, code fix, commit, and PingCode transition to 仿真待验证."
version: 5.0.0
author: weishouyang
license: MIT
platforms: [linux]
metadata:
  hermes:
    tags: [PNC, PingCode, troubleshooting, simulation, platooning]
    category: software-development
    related_skills: [pingcode-bag-download, pingcode-skill, ebag-reader, pnc-scenario-lib]
---

# PNC 问题：从问题号到仿真待验证

- `$PNC` = pnc 根（本 skill 所在 `skills/` 的上一级，即 `asw/swcs/algorithm/pnc`，容器内 `/workspace`）。
- `$S` = 本 skill 的 `scripts/`，宿主机执行。
- `$SP` = 临时目录。Claude Code 用会话 scratchpad，其他 agent 用 `/tmp/pnc_issue/L4-xxxxx/`。
- 细节手册是 `references/troubleshooting.md`，包括日志格式、关键 topic、**现象 → 根因表（§6）**和各种坑，开始前读它。模块归属看 `references/owners.md`。本文件只管把各步串起来。
- 首次使用（PingCode 账号、依赖）见 `skills/README.md`。

## 两种模式

- **全流程**：用户给问题号并说"解决 / 处理 / 修一下 / 走全流程"。第 3 步把方案发给用户，**确认了才改代码**；确认后改码、验证、回归，**改完先汇报、不提交**；用户确认了再提交、流转仿真待验证。中途只在**停止条件**处停。
- **只分析**：用户说"看一下 / 分析一下原因"。做到第 3 步汇报就停，不改代码。

拿不准是哪种就按只分析。每步做完发一两句进度（在做什么、看到什么），用户随时能打断。

## 停止条件（全流程也要停下来问）

0. **改代码之前**：每次都先把方案发给用户，等确认（第 3 步）。迭代中方案要大改（换修法、改动范围明显变大）也要重新确认。
1. 数据地址为空或 403（按 `pingcode-bag-download` 处理）。
2. 仿真复现不出来，或最新代码已经不出现这个问题：汇报实车和仿真的对比，问用户怎么结单。
3. 根因不在用户负责的模块（见 `owners.md`；上游的定位、感知、预测、EM 都算）：给出能直接转给负责人的结论，不改代码；要不要进场景库按停止条件 10 先问。用户说"写到评论区 / 转给某某"时按第 8b 节做，状态不动。
4. 根因查不清，或修法有几种、各有明显取舍（改参数影响面大、要改接口、要动别人的模块或 `modules/common`）。
5. 验证 5 轮还没达到判据，或回归里出现真回退且修不掉。
6. 开工时 pnc 工作区有未提交改动，或拉不到最新代码（见第 0 步）。
7. PingCode 字段拿不准（见第 8 步）。
8. 编译、仿真环境反复出问题：加好打印交给用户，别死磕。
9. **提交之前**：改码、验证、回归做完先汇报（改了什么、验证数字、回归结论），等用户确认再 `git commit`。顺序：**先提交代码**拿到提交号；要进场景库的，加好用例（`fix` 填这个提交号）后在同一分支**再单独提交一次**。
10. **加单测、进场景库之前**：都先问用户。单测不主动写；场景库只挑典型、有价值的问题（标准见第 7 步），问过再加。

## 0. 开工检查

```bash
cd $PNC && git status --short -uno            # 非空 → 停止条件 6
git switch develop_pavaro && git pull --ff-only   # 内网 GitLab 要开 UniVPN，502/连不上就是没开
$S/build.sh check || $S/build.sh $SP/build_base.log   # output/ 不是当前源码编的就重编（增量约 30 s）
```

- `build.sh` 默认编 common、planning、configs。查控制或安全问题时加 `-m control` / `-m safety` / `-m safety_monitor`。
- 环境问题 `build.sh` 会自己处理：
  - 容器没起，先 `docker start`。
  - 切分支后 CMake 要重新配置（报 `PROJECT_ROOT_DIR is not set`），先带全量构建的环境变量重试（约 15 s），还不行才走 `./build.sh -q -a`（5–7 分钟）。
- pull 失败就提醒用户开 UniVPN，先做第 1–2 步（PingCode 和 bag 下载不走 VPN），仿真前再 pull；还不通就问用户能不能先用本地代码。
- 查 `skills/pnc-scenario-lib/cases/<问题号>.json` 在不在（或 grep `issues`）：有就直接用里面的 bag、`t`、`s`、`stop` 和以前的结论。

## 1. 取问题、下 bag

按 `troubleshooting.md` §1–§2：

- 用 `skills/pingcode-bag-download/fetch_issue.py` 取 JSON，**描述和评论全文看完**。
- 下 [PNC] ebag 到 `bags/<日期>/`。
- 定问题时刻，优先级：用户消息 > 评论 > 标题打点。bag 约第 60 s 打点，问题多在 50–60 s。

## 2. 初判：先看实车，分到模块

1. **先看实车时间线**：
   ```bash
   $S/real_summary.py <bag> --t HH:MM:SS [--pre 20 --post 10] [--control]
   ```
   - 约 2 s 一条，只打印有变化的行。列包括：stage（30–32 为 MRM）、底盘挡位、EPB 请求、车速、前轮转角、fb、规划 vmax / a0 / 首点曲率 / 急停，以及**实车 EUDM 前两个候选的动作、代价、vmax**。
   - `--control` 再加实车控制的加速度指令、转向指令、横向误差、急停和紧急制动标志。
   - 很多问题看它就能分清：EUDM 种子（候选刹停）、MCTO（候选要走、规划不走）、控制（规划正常、指令或执行异常），还是 EPB / 挡位 / 模式。
2. 标题、描述、评论对照 `troubleshooting.md` §6 现象表，写下 1–2 个怀疑方向，以及要在日志里看什么。
3. 按现象定模块，再用对应的入口：

   | 现象 | 先怀疑 | 入口 |
   |---|---|---|
   | 轨迹横向异常：绕障、贴边、往一侧让、抖动、全拒急停 | MCTO | `frames.py`、`mcto_solve.py`、`obs_decision.py`、`obs_clear.py`，`runsim.py --mcto` |
   | 跟谁、变不变道、种子刹停或不起步 | EUDM | `real_summary.py` 的候选代价，`runsim.py --eudm`，手册 §6 的 EUDM 行 |
   | 停车位置、跟停距离、限速、纵向速度剖面 | 速度规划 | 日志 `Planned Speed Point`，`frames.py` 的 1 s / 末端速度 |
   | 9999 线、领航车跳变、模式切换、收费站、车身信号 | 编队 / 场景 | 手册 §6 对应行，`lead_vehicle.cc`、`pattern_fsm` 日志 |
   | 规划正常但车走偏、方向盘抖、刹车被放大 | 控制 | `real_summary.py --control`，`runsim.py --control`（`--no-planning` 用实车规划重放控制），控制日志 `steer_cmd_mpc_output` |
   | AEB / AES 误触发、安全层刹车 | 安全 | `/pnc/safety_guardian`、`/pnc/safety_control`，`runsim.py --safety` |
   | 车道线和轨迹一起横移、障碍物或预测本身不对 | 上游 | 手册 §6 拆层方法，结论转负责人（停止条件 3） |

4. 需要更多信息时，用 `ebag-reader` 查 `/v2v/*`、`/perception/em/*`、`/psc/state_output`（topic 表见手册 §3）。
5. 对比 `/app_version`（或标题里的版本）和当前分支：实车版本之后有没有相关提交，可能已经修过，或表现变了。

## 3. 仿真定位

```bash
$S/runsim.py <bag> <s> <stop> $SP/base.log [--eudm] [--mcto] [--control] [--safety] [--no-planning]
$S/frames.py $SP/base.log --from HH:MM:SS --to HH:MM:SS [--grep 名=正则]
```

**runsim.py 参数**
- `s` 默认 40；问题早于 55 s 时用"问题秒数 − 20"。
- `stop` 是 bag 时刻（问题时刻 +5 s，格式 `YYYY-MM-DD_HH:MM:SS`），不是秒数。
- 到点自动 `pkill -x pavaro`，各模块日志按段去重拼好：
  - 规划日志写到 `base.log`；
  - `--control` 的日志写到 `base.control.log`；
  - `--safety` 的日志写到 `base.safety.log` 和 `base.safety_monitor.log`。
- 退出码：0 到点，2 超时，3 提前退出。
- `--eudm` / `--mcto` 只在本次打开 EUDM / MCTO 调试打印，跑完自动改回。当前产出不认识的开关会跳过。

**复现判据**
- 仿真里 EUDM 候选代价和 `real_summary.py` 的实车代价一致，就算复现。
- 需要领航车历史轨迹的问题（掉头、和 9999 线形状相关）从 s=0 起跑。s 越大丢掉的领航车历史越多，9999 线会变成补全路径。

**找异常帧**
- 先在 `frames.py` 的逐帧表上找异常帧：选中候选切换、`rej` / `maxit`、路径 y 跳、速度掉。再回原始日志看细节，定位到文件:行号。
- `[MCTO_DBG]`（`--mcto`）每帧每个候选打两类：
  - `out`：每 1 s 一行，输出的车速、转角、加速度和起点转角 `steer0`。
  - `pen`：最终校验时每个有穿透的障碍物一行，最深那一步、含余量穿透 `full`、车身穿透 `body`（`body > 0.02` 就会被拒）。
- 规划日志按现象再往下钻（都支持 `--from/--to`，用法见各脚本开头）：

  | 脚本 | 看什么 |
  |---|---|
  | `mcto_solve.py <log> [--grep 名=正则]`；`mcto_solve.py <log...> --stat` | MCTO 耗时、各候选收敛/跑满、越墙量@步、最终代价；`--stat` 对比多份日志的耗时和跑满帧 |
  | `eval_cost.py <log> [--lane X]` | 评估器各候选代价拆项和选中了谁（候选来回切、为什么选它） |
  | `obs_decision.py <log> <目标id>` | MCTO 每帧怎么判这个目标（切入/让行/拥挤/横穿/挤压车/并行）、各候选穿透、输出速度剖面 |
  | `obs_clear.py <log> <bag> <目标id>` | 输出轨迹到目标**实车原始预测**的并排横向净距、在它后面时的纵向净距（直接读 bag） |

- 控制、安全日志还没有专用脚本，用 `grep` 按 `planning timestamp:`（控制）对齐 bag 时间。写了好用的解析脚本就放进 `scripts/`。
- 接管时刻之后的帧不算自动驾驶表现。

**开环回放的局限**
- 回放的底盘、定位都是实车数据。实车被旧版本控制过之后（比如停车时被回正的方向），仿真看不到新版本下会怎样。
- 静止时拼接起点会被规划带着往前跑。
- 只看伪影出现之前的帧下结论。

**先验证假设，再提方案**
- 常驻打印不够才加临时打印：统一前缀，跑完 `git checkout` 撤掉，重编恢复 output。
- 怀疑某一环（预测、平滑、某个约束）时，先加打印量出它对结果的贡献，确认是它再定方案。别直接改代码试：L4-38297 改了"只取 4 s 预测"，参考线一点没变，白绕一圈。

**汇报（一条消息）**
- 【现象】bag 时刻和证据。
- 【根因】文件:行号和触发条件，以及归属哪个模块。
- 【方案】改哪几个文件、怎么改、为什么这样改、可能波及哪些场景、验证判据，以及打算回归的用例。

**在这里停，等用户确认方案**。只分析模式到此结束；全流程在用户确认（或按意见调整）后才往下走。

## 4. 回归基线（方案确认后、改代码之前）

改动之前的 `output/` 就是基线，按 `pnc-scenario-lib` skill 先把基线跑掉：

- 从 `skills/pnc-scenario-lib/cases/` 挑 **3–5 个典型用例**。优先同类别（`cat`）、`owner` 同模块、`fix` 动过同一文件的，再优先近期的。用户要发版才跑全量。
- `skills/pnc-scenario-lib/tools/run.py base_<HEAD短号> --id A --id B ...`。已有结果会跳过，同一 HEAD 的基线可以复用。
- **本地缺 bag 时 `run.py` 会列出来（退出码 4）**。先问用户要不要从 PingCode 数据地址下载：同意就跑 `tools/fetch_bags.py --id ...`，不同意就加 `--skip-missing`，或换用例。

## 5. 改码、验证

1. `git switch -c fix/<模块>_<主题>`（如 `fix/mcto_follow_lc`、`fix/control_lat_offset`），从 develop_pavaro 拉。
2. 按确认的方案改：
   - 风格跟周边一致，注释 1–3 行、说大白话。
   - CRLF 文件（`planning.cc`、`trajectory_stitcher.cc`、`local_view.h` 等）改完用 `git diff | cat -A` 查。
3. `$S/build.sh [-m control ...] $SP/build_fix.log`，失败就看日志修。
4. 同一个 bag、同样参数跑一份 `$SP/fix.log`，用 `$S/frames.py $SP/base.log --cmp $SP/fix.log --from ... --to ...` 看有差别的帧。按第 3 步定的判据量化，例如开始变道 49.0→39.8 s、`maxit` 31→3。
5. 回归：
   - `tools/run.py fix_<主题> --id ...`，用例和基线相同。
   - `tools/compare.py base_<号> fix_<主题>` 出 HTML 报告。
   - 标"变差"的先 `--force` 重跑，排除回放噪声，再进日志判真假。
6. 没达标就回到第 2 步，最多 5 轮。修法要换、或范围明显变大，先回第 3 步重新确认。
7. **不主动加单测**：验证完在汇报里问用户要不要补单测（说明打算测什么、放在哪个 `test/unit/<area>/`），用户同意了再写，写完跑 `planning_ut.sh build -t <target>` 和 `run -L <target>`。

## 6. 提交（宿主机 pnc 仓库，不在容器里）

- 改的模块有设计文档（`docs/planning/`、`docs/control/` 等）就同步：修订记录加一行，对应章节补一段。改了 MCTO 就同步 `docs/planning/设计文档-planning-MCTO.md`。
- **等用户确认后再提交**（停止条件 9）：先汇报改动和验证结果，用户说可以再 `git add <改动文件>` 后提交。推荐格式：
  - 英文标题：`fix(<模块>): <一句话> L4-xxxxx`；
  - 中文分条正文 2–3 条短句，不写测试结果；
  - 末尾加 `Co-Authored-By`，按实际执行修改的 AI 模型和 agent 框架如实署名（如 `Co-Authored-By: GLM-5.3 (OpenCode) <noreply@z.ai>`），不要照抄别人的。
- **不推送**，推送和建 MR 由用户做。

## 7. 记录（随仓库共享，一起提交）

- 场景库：**只挑典型、有价值的问题，加之前先问用户**（停止条件 10）。
  - 值得加：代表一类新的机制或根因；修完容易回退、需要回归盯住；有清楚的回归判据（能写出 `check`）。
  - 不加：场景库里已有同机制的用例（在那条的 `issues` 里补问题号即可）；偶发的数据或环境问题；上游问题且规划不改；车身信号、系统、定位、主从类。
  - 问的时候说明理由和打算放的类别。用户同意后新建 `skills/pnc-scenario-lib/cases/<问题号>.json`，`fix` 填提交号、`cause` 写清楚，然后跑 `tools/fill_takeover.py --id <号>` 和 `tools/gen_index.py`。已有用例补 `fix`、`cause` 不用问。
- 手册：`references/troubleshooting.md` §6 现象表加一行，或补上提交号。
- 这两个文件都在 git 里。**代码先提交**，再在同一分支单独提交一次 `docs(skills): add L4-xxxxx to scenario library ...`（用例 `fix` 填代码提交号，手册行也补上提交号），不要和代码混在一个提交里。同一个问题别和别人重复加，先 `git pull` 看一眼。

## 8. PingCode 流转到仿真待验证

```bash
$S/pc_closeout.py show L4-xxxxx                  # 现值、状态、计划合入版本候选（标出下一个待发版）
$S/pc_closeout.py options pnc                    # 列出 pnc(新-L4问题标签) 全部末级路径
$S/pc_closeout.py run L4-xxxxx --cause "..." --solution "..." --plan <版本> \
    --tags "一级/二级/三级[;另一条]" --ver-dev 2.14.1 --ver-fix 2.15.1 --dry-run   # 先 dry-run 看一遍，再去掉 --dry-run
```

- 脚本按顺序写，每步读回，被拦就退出：原因/方案 → 问题整改 → 计划合入版本、新问题标签、三个软件版本 → 解决结果（默认长期方案修复）→ 仿真待验证。
- 原因、方案要简洁直白，外行能看懂。方案写改了什么和仿真效果，脚本自动加 `MMDD，` 前缀。
- 标签（2026-11-13 起）：
  - 只填 `pnc(新-L4问题标签)`（级联多选，key `pnc`），旧的 PNC(L4问题标签)、PNC大类标签(L4) 不再填。
  - 路径要选到末级（2 级或 3 级都要填满），没到末级脚本会拒。
- 版本：计划合入版本取下一个待发版；开发自测 = 标题里发现问题的版本；仿真验证、实车验证 = 计划合入版本号。
- **拿不准就停下问**：标签有两三个都像、今天就是发版日、版本号对不上标题、不是长期方案（临时方案/非问题）。可以参照 L4-37737、L4-37683、L4-37369 的填法。
- 流转完再 `show` 一次。L4-38438 流转到仿真待验证后"解决结果"被重置成了"未解决"，要单独补写再读回。

## 8b. 别人模块的问题：写评论、转负责人

用户要求时才做（状态不动，不走第 8 步）：

```python
import importlib.util, sys
spec = importlib.util.spec_from_file_location('pc', 'skills/pingcode-skill/pingcode_api.py')
pc = importlib.util.module_from_spec(spec); spec.loader.exec_module(pc)
c = pc.PingCodeClient(); c.ensure_auth(); c._init_mappings()
c.add_comment(38297, text)        # 纯文本，按行分段
c.assign(38297, '王雅菡')          # 名字模糊匹配；先查 c._member_map 确认有这个人
c.get_detail(38297)               # 读回负责人和最新评论
```

- 评论分四段：【问题原因】一两句；【证据链】编号列出关键数字和已排除项；【机制】为什么会这样；【数据】bag 名 + 时间段 + topic。写给对方模块的人看，不写自己模块的内部细节。
- 负责人看 `references/owners.md`，不确定就问用户。

## 9. 最后汇报

一条消息讲清楚：
- 根因；
- 改了什么；
- 验证数字：目标 bag 前后对比和回归结论，附报告路径；
- 分支和改动文件（还没提交，等确认）；确认提交后再给提交号（未推送）；
- 要不要补单测、要不要进场景库（问用户，别先做）；手册加在哪；
- PingCode 各字段填了什么，以及当前状态。

## Pitfalls

- 查规划，仿真必须带 `-p`（`runsim.py` 默认带）。启动前不能有残留 pavaro。停 pavaro 只用 `pkill -x`，`-f` 会杀掉自己的 shell。
- 日志行首是墙钟时间。bag 时间规划日志看 `traj_timestamp`（毫秒不补零），控制日志看 `planning timestamp:`。
- 不要用 `./build.sh -qm`，它会清空 `output/`。arm 编过后 `build` 软链要指回 x86（`build.sh` 会自动处理）。
- 开环回放有帧时序噪声，两次跑同一个 bag 也会有几帧不同。接管后的帧不算自动驾驶表现。
- PingCode 改状态被拦时 HTTP 仍是 200，要看 body 的 code（脚本已处理）。
- ebag-reader：
  - `query` 默认只返回 100 行，要加 `--limit`。
  - `--max-bytes` 超了会静默截断（看 `truncated` 字段），数据只到前半段也不报错。
  - repeated 字段返回 list；选整个子消息时字段名变驼峰。
- 规划日志里 `std::setprecision` 不生效（时间戳会打成 1.792e+09），临时打印要按日志顺序对齐到紧随其后的 `traj_timestamp`。
- 用经纬度自己推车体系时，航向别用行驶方向冒充定位航向：两者本身就可能差零点几度（正是 L4-38297 的根因）。比较时以感知车道线为参照。
- 底盘 `steer_angle_actual` 是方向盘转角，单位 rad；前轮角 = 它 ÷ 转向比 24.85。

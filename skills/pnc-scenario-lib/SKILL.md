---
name: pnc-scenario-lib
description: "Use when user asks for PNC regression (回归测试 / 发版前回归 / 跑场景库 / 看改动有没有副作用), or to add an investigated issue to the scenario library. Replays real-vehicle bug bags listed in cases/ (one JSON file per case), compares metrics between two builds, and downloads missing bags from PingCode on request."
version: 1.0.0
metadata:
  hermes:
    tags: [PNC, regression, simulation, PingCode]
    related_skills: [pnc-issue-resolver, pingcode-bag-download]
---

# PNC 实车问题场景库

历次排查过的实车问题，每个用例对应一个 PingCode 问题号，按现象分 6 类：变道、横向避让、抖动/跳变、异常减速/急停/不走、转弯/掉头、收费站。改代码后或发版前用它回归。

| 位置 | 内容 | 进 git |
|---|---|---|
| `skills/pnc-scenario-lib/cases/<问题号>.json` | 用例，一个问题一个文件，唯一数据源：问题号、bag、问题时刻、`-s`、分类、现象、根因、归属、修复提交、回归看什么 | 是 |
| `skills/pnc-scenario-lib/categories.json` | 分类表（6 类），很少改 | 是 |
| `skills/pnc-scenario-lib/tools/` | `run.py` 批量回放、`compare.py` 对比报告、`metrics.py` 指标、`gen_index.py` 目录页、`fill_takeover.py` 接管时刻、`fetch_bags.py` 下缺的 bag | 是 |
| `bags/<日期>/*.ebag` | 用例 bag，路径写在用例文件的 `bag` 字段（相对 pnc 根） | 否 |
| `bags/scenario_lib/results/<tag>/`、`bags/scenario_lib/index.html` | 回归结果、浏览器目录页（`gen_index.py` 生成） | 否 |

下文命令都在宿主机 pnc 根下执行，`T=skills/pnc-scenario-lib/tools`。容器 `x86_dev_pnc_container` 要开着，不能有残留 pavaro。

## 什么时候跑

- 改了 MCTO、EUDM 接口、场景切换、控制主链路这类会波及别的场景的逻辑。
- 用户说要发版，或要全面回归：跑全量。
- 只改单个问题时：挑 3–5 个相关用例（同 `cat`、同 `owner`、`fix` 动过同一文件、近期的），不跑全量。

## 怎么跑

```bash
$T/run.py base_<HEAD短号> --id L4-A --id L4-B   # 基线：改动前的产出
$T/run.py fix_<主题> --id L4-A --id L4-B        # 改动编译后再跑同一批
$T/compare.py base_<HEAD短号> fix_<主题>         # 出 bags/scenario_lib/results/<基线>_vs_<新>.html
$T/run.py new --cat AVOID                        # 按分类；--all 全量；--list 只列不跑
```

- **基线用改动前的产出**：最好在改代码前先跑。已经改了，就先问用户能不能 `git stash`：stash 后编译跑基线，再 `stash pop`、编译跑新版本。tag 名带上 commit 号，方便以后复用。
- 跑的是 `output/` 里当前的产出，跑之前先编好要测的版本（`skills/pnc-issue-resolver/scripts/build.sh`）。
- 每个用例从 `-s` 跑到问题时刻后 5 s 自动停，约 0.5–1 分钟；全量 150 多个用例，要 1–2 小时，放后台跑并守到结束。
- 已有结果的用例会跳过，`--force` 重跑。改了指标或 takeover 后，用 `--remetric` 重算，不用重新回放。

## 本地缺 bag

bag 不进 git，同事电脑上大多没有。`run.py` 开跑前会检查：缺 bag 就列出问题号和路径，退出码 4，不回放。

1. **先问用户**要不要从 PingCode 数据地址下载。每个约 200–600 MB，列出个数和大致总量。
2. 同意：`$T/fetch_bags.py --id L4-A --id L4-B`（`--missing [--cat X]` 下所有缺的，`--dry-run` 只看能不能下）。
   - 串行下载，断点续传。
   - 只下 [PNC] 段，下到用例 `bag` 字段写的路径，并校验文件头。
   - 需要 PingCode 账号，配置见 `pingcode-bag-download` skill。
3. 不同意，或某个下不了：`run.py ... --skip-missing` 只跑本地有的，或换别的用例。
   - 下不了的常见原因：数据地址为空；403 签名过期，要从网页"点击下载"拿新链接；数据地址里的文件名和用例 bag 对不上（这个用例是按车号 + 时刻匹配来的）。

## 看报告

- 指标窗口：问题时刻前 8 s 到后 3 s；司机接管（`takeover`）落在窗口里时，截到接管为止。
- 比较的指标：急停帧、复用帧、候选全失败、REJECTED、候选切换次数、输出路径帧间形状跳变（@10/20/40 m，已扣掉起点平移）、1 s 内最大减速。变差的排在最前。
- 开环回放有帧时序噪声，同一代码跑两次也会差几帧。标"变差"的先单独 `--id ... --force` 重跑确认，再进日志看。
- 通用指标只能抓明显的回退，而且主要看规划输出。改动相关的用例，还要按该用例文件的 `check` 字段（目录页"回归看什么"一栏）专门量一遍；控制、安全的改动要自己补看对应日志。
- 汇报：变差几个、各是什么原因（真回退还是噪声）、改善几个，附报告路径。

## 加用例

只挑典型、有价值的问题进场景库，**加之前先问用户**，说明理由和打算放的类别，用户同意了再加。

- 值得加：代表一类新的机制或根因；修完容易回退、需要回归盯住；有清楚的回归判据（能写出 `check`）。
- 不加：已有同机制的用例（在那条的 `issues` 里补问题号即可）；偶发的数据或环境问题；车身信号、系统/定位/主从两类；纯感知误检、感知输入错误、预测错误且规划不改的。
- 已有用例补 `fix`、`cause` 不用问。
- 步骤：
  1. 新建 `cases/<问题号>.json`（字段见下表，可以照一条同类用例改），`cat` 选 `categories.json` 里已有 6 类之一。工具读写一律走 `tools/lib_paths.py` 的 `load_cases` / `save_case`，别手写整份列表。
  2. 跑 `$T/fill_takeover.py --id <问题号>`，从 bag 读接管时刻：HNP 从 3–6 跳出的时刻，没有就是 null。
  3. 跑 `$T/gen_index.py`。
  4. 告诉用户加在了哪一类。
- 字段：

  | 字段 | 内容 |
  |---|---|
  | `id`、`issues` | PingCode 号；同一 bag 覆盖几个问题时，`issues` 列全 |
  | `title`、`vehicle` | PingCode 标题、车号 |
  | `bag`、`bag_start`、`tap` | bag 路径（相对 pnc 根）、bag 开始时间、标题打点时刻 |
  | `t`、`t_rel` | 问题时刻（`HH:MM:SS.f`）、它在 bag 里的秒数 |
  | `s`、`stop` | 回放起点秒数；`stop` 是 `t` 后 5 s，格式 `YYYY-MM-DD_HH:MM:SS` |
  | `run` | `false` 表示只查 bag、不仿真 |
  | `cat`、`tags`、`symptom` | 分类、标签、现象 |
  | `cause`、`owner`、`fix`、`check` | 根因、归属、修复提交号、回归时看什么 |
  | `takeover` | 司机接管时刻，`fill_takeover.py` 填 |

- 同一问题后续有修复提交或结论变化时，更新 `fix`、`cause`。
- 用例文件在 git 里。修复代码先提交，用例 `fix` 填那个提交号，再在同一分支单独提交一次，不和代码混提。一个问题一个文件，几个人同时加不同问题不会冲突；同一问题只有一个文件，加之前先 `git pull` 看有没有人加过。
- bag 没有问题号时，按"同车号 + 标题打点时刻落在 bag 时间窗内"匹配（打点约在 bag 第 60 s）。标题车号有时只写 `【2221】`。

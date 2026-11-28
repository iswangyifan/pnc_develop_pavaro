# PNC 问题排查 skills

一套给 AI agent（Claude Code、OpenCode、Codex 等）用的 PNC 问题排查流程和工具。给 agent 一个 PingCode 问题号，它会自己完成：取问题 → 下 bag → 看实车数据 → 仿真复现 → 定位根因 → 出方案（等你确认）→ 改码验证 → 回归 → 提交 → 流转 PingCode。规划、控制、安全的问题都适用。

| skill | 做什么 | 入口 |
|---|---|---|
| `pnc-issue-resolver` | 主流程：从问题号到仿真待验证；排查手册、模块归属、仿真和日志分析脚本 | `pnc-issue-resolver/SKILL.md` |
| `pnc-scenario-lib` | 实车问题场景库回归：用例表、批量回放、对比报告、缺 bag 时下载 | `pnc-scenario-lib/SKILL.md` |
| `pingcode-bag-download` | 按问题号取 PingCode 详情、下载 [PNC] bag | `pingcode-bag-download/SKILL.md` |
| `pingcode-skill` | PingCode 通用操作：查询、创建、评论、指派、改字段 | `pingcode-skill/SKILL.md` |
| `ebag-reader` | 读 ebag（自带 x86_64 可执行文件和依赖库）：info、schema、query、stats、changes | `ebag-reader/SKILL.md` |

## 怎么用

直接对 agent 说就行，例如：

- "看一下 L4-46436，分析原因"：只分析，汇报根因和方案，不改代码。
- "解决 L4-46436"：走全流程。改代码前会先把方案发给你确认。
- "跑一下场景库回归，挑掉头相关的用例"。

agent 读 pnc 根的 `AGENTS.md` 就会找到这里。想让 agent 能按名字直接调用，也可以把它们装成原生 skill：

```bash
bash skills/install.sh                       # 软链到 ~/.claude/skills（Claude Code）
bash skills/install.sh -t ~/.agents/skills   # 其他 agent 的 skill 目录
```

## 第一次用之前

1. 宿主机上有 `python3` 和 `requests`（`pip install requests`），开发容器 `x86_dev_pnc_container` 能起来，`./build.sh -q -a` 至少成功编过一次。
2. 配置**自己的** PingCode 账号，二选一（两个 PingCode skill 共用）：
   - 环境变量 `PINGCODE_USERNAME`、`PINGCODE_PASSWORD`；
   - 文件 `skills/pingcode-skill/.pingcode-credentials.json`：`{"username": "...", "password": "..."}`。

   账号文件和登录后缓存的 cookie（`.pingcode-cookies.json`）都已被 `.gitignore` 忽略，**不要提交，也不要发给别人**。
3. 拉代码要开 UniVPN；PingCode 和 bag 下载不需要。
4. bag 下到 pnc 根的 `bags/<日期>/`，不进 git。场景库回归时本地缺的 bag，agent 会先问你，再从 PingCode 数据地址下载。

## 共享的东西，用完记得提交

- `pnc-issue-resolver/references/troubleshooting.md` §6 现象 → 根因表：查清一个问题就加一行（现象、先查什么、根因和归属、提交号、问题号）。
- `pnc-scenario-lib/cases/` 场景库用例，一个问题一个 JSON 文件：典型、有价值的问题问过再加，后面所有人回归都能用上。
- `pnc-issue-resolver/references/owners.md` 模块归属：人员变动时改。
- 脚本有改进、加了新的分析脚本（尤其控制、安全的日志解析），直接提交到对应 skill 的 `scripts/`。

这几个文件大家都会改，提交前先 `git pull`。

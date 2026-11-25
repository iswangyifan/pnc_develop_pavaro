---
name: pingcode-bag-download
description: Use when user provides a PingCode issue ID (e.g. L4-35989) and wants the issue details or its bag data. Triggers include "下载数据", "找数据", "问题对应的bag", "看一下 L4-xxxxx". 数据地址(L4)字段非空 → 直接 curl [PNC] 段直链下载 .ebag；为空 → 数据未上传，只汇报用户，不走任何其他下载途径。
---

# PingCode 问题数据下载

## 铁律（团队约定）

- **只看"数据地址(L4)"字段**（API 名 `qiepianshuju`）：
  - 非空：直接 curl [PNC] 段直链。不探测 bcecmd 权限，不做 HEAD/GET 签名分析，不摸排。
  - 为空：数据组还没上传，只汇报用户。不翻 `sc/` 旧 bucket，不找替代切片。
- 只下 `pnc_`。`alg_`（11 GB 以上）和 [LOG] 只在用户要、或排查确实需要时才下；[CAN] 不下。多个文件串行下载。
- 用户不回复不等于默许，需要用户选择的事就等回复。能自己做的（解压、写脚本）别甩给用户。

## 1. 取问题

```bash
SKILL_DIR=skills/pingcode-bag-download   # 本 SKILL.md 所在目录（在 pnc 根下执行）
python3 $SKILL_DIR/fetch_issue.py L4-35989 > issue.json   # 也可以只传数字；stdout 是 JSON，提示信息走 stderr
```

| 字段 | 内容 |
|---|---|
| `title` | `【车型_车号】【路段】【版本】【测试项】 YYYYMMDD_HHMMSS_现象`，时间是打点时刻 |
| `description` | 问题描述，已从 HTML 转成纯文本；`description_image_ids` 是描述里的图片地址（直接访问会 401），下载用 pingcode-skill 的 `python3 skills/pingcode-skill/pingcode_api.py download-desc-images <编号> --output <目录>` |
| `comments[]` | `creator`、`created_at`、`text`、`attachments`（常见 `clip_*.mp4`） |
| `event_time`、`event_time_bos` | 问题发生时间；字段为空时从标题解析 |
| `qiepianhuju.pnc` / `.alg` / `.log` | `{bos_path, bag_name, url, viz}`：下载直链和可视化链接 |
| `qiepianhuju.raw_html` | 字段原文 |

- 描述和评论第一次要完整打印。评论区常补充精确时刻、现象和复测结论。用户说"字段里有 X"时，去 `raw_html` 全文确认。
- 查找方式：在默认视图里按编号翻页（query 参数 `pi`，第 0 页最新，每页约 1000 条），任何编号都能找到。旧的全局搜索 `/api/ladon/search` 已经 404，已删除。
- **首次使用**：`pip install requests`，再配置**自己的** PingCode 账号，二选一：环境变量 `PINGCODE_USERNAME` / `PINGCODE_PASSWORD`，或文件 `skills/pingcode-skill/.pingcode-credentials.json`（`{"username":"...","password":"..."}`，两个 PingCode skill 共用，已被 .gitignore 忽略；本目录下放一份同名文件也认）。
- 登录依次尝试：缓存 cookie → 账号密码 → 本机 Chrome cookie（仅 Linux，可选，需 `secretstorage` 和 `cryptography`）。账号密码和 cookie 属机密，不要展示。

## 2. 下载

```bash
PNC_ROOT=.   # pnc 算法仓库根目录（asw/swcs/algorithm/pnc）
URL=$(python3 -c "import json; print(json.load(open('issue.json'))['qiepianhuju']['pnc']['url'])")
NAME=$(basename "${URL%%\?*}")                    # pnc_E2521_1927_pavaro_record_<START>_<END>.ebag
DATE=$(grep -oP 'record_\K\d{8}' <<< "$NAME")      # bag 开始日期
ls -la $PNC_ROOT/bags/$DATE/$NAME $PNC_ROOT/bags/$DATE/${NAME%.ebag}/$NAME 2>/dev/null   # 已经有了就不重下
mkdir -p $PNC_ROOT/bags/$DATE && curl -sS -L --retry 5 --retry-delay 3 -C - -o $PNC_ROOT/bags/$DATE/$NAME "$URL"
head -c 8 $PNC_ROOT/bags/$DATE/$NAME              # 期望 "#ROSBAG "
```

- **存放位置**：pavaro 放在 pnc 根下 `bags/{DATE}/{NAME}.ebag`（平铺）。早期下载有的放在同名子目录里，查重时两处都要看。
- **体积**：pnc 约 200–600 MB，一两分钟下完；alg 11 GB 以上。超过 1 分钟的下载放后台跑，完成后再校验。
- 同一个 bag 覆盖多个问题时只下一次。
- **[LOG]**：`log_L4-{id}_{打点时刻}.zip` 是车端日志，下到 bag 同目录后 unzip，里面是 `pavaro_master.*` 和 `pavaro_slave.*` 的 log 与 log_ERROR。实车崩溃、报错、丢帧时才用。
- **`viz` 可视化链接**：给用户在浏览器打开。本机要对 `deepway-inc.com` 走直连，不走 Clash 代理，否则会 502。

## 3. 下载失败

- **403**：签名过期。有效期由数据组配置，从几十分钟到十几小时不等；API 返回的是字段里存的旧签名，重跑 `fetch_issue.py` 没用。处理办法：请用户在浏览器里点"点击下载"，从 DevTools Network 复制真实 URL 发过来；或者找数据组重新签。不要向用户要 AK/SK。
- **中途断开**：同一条命令重跑，`-C -` 会续传。
- **旧格式（x86_platoon，2026-06 前后）**：`.db3` 或 `.zip`（下载后 unzip，里面是 db3 和 `metadata.yaml`），`fetch_issue.py` 同样能解析出直链。bcecmd 权限已回收，不再使用。

## 4. 下完之后

- 汇报：本地路径、大小、bag 时间窗、打点时刻在 bag 里的秒数。bag 是打点前后各 1 分钟，打点约在第 60 s。
- pavaro 问题接着排查时，按 `skills/pnc-issue-resolver/SKILL.md` 走：看实车数据、仿真、逐帧读日志。
- 场景库回归缺 bag 时，用 `skills/pnc-scenario-lib/tools/fetch_bags.py --id <问题号>` 按用例路径下载（先问用户）。

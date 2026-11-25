---
name: pingcode
description: PingCode项目管理系统操作。当用户提到PingCode、缺陷查询、项目管理缺陷、bug列表、pingcode.deepway.com时激活。支持登录PingCode并查询项目缺陷列表，支持按任意后台配置的条件筛选（含反选）。支持创建缺陷（指定标题、模块、负责人等字段）。
---

# PingCode 项目管理

通过 `pingcode_api.py`（纯 HTTP，仅依赖 `python3` + `requests`）操作 pingcode.deepway.com，任何 AI agent 或终端都能直接调用：查询/创建缺陷、评论、上传图片视频、改负责人、改字段。

> 下文 `<SKILL_DIR>` 指本 SKILL.md 所在目录（pnc 仓库里是 `skills/pingcode-skill`）。

## 首次使用

1. 安装依赖：`pip install requests`。
2. 配置**你自己的** PingCode 账号，二选一：
   - 环境变量：`PINGCODE_USERNAME`、`PINGCODE_PASSWORD`
   - 文件 `<SKILL_DIR>/.pingcode-credentials.json`：`{"username": "...", "password": "..."}`（已被 .gitignore 忽略，不会提交）
3. 之后脚本自动登录，并把 cookie 缓存到 `<SKILL_DIR>/.pingcode-cookies.json`；cookie 失效会自动用账号密码重登。示例中的 `<负责人姓名>` 请换成真实姓名。

⚠️ 账号密码和 cookie 属机密，禁止在聊天、日志或任何输出中展示。

## Python 脚本（推荐）

脚本路径：`<SKILL_DIR>/pingcode_api.py`


### 用法

```bash
SCRIPT=<SKILL_DIR>/pingcode_api.py

# 查询最近 N 天新增缺陷
python3 $SCRIPT query --days 2

# 按级别筛选
python3 $SCRIPT query --days 7 --severity A

# 按模块筛选
python3 $SCRIPT query --days 7 --module PNC

# 按负责人筛选
python3 $SCRIPT query --days 7 --assignee 杨海泉

# 排除某模块
python3 $SCRIPT query --days 7 --exclude-module 动态感知

# 按问题发生时间而非创建时间筛选
python3 $SCRIPT query --days 3 --by-event-time

# JSON 格式输出（适合程序处理）
python3 $SCRIPT query --days 2 --format json

# 获取单个缺陷详情
python3 $SCRIPT detail 11692

# ─── 创建缺陷 ───────────────────────────────────────────────
# 最小参数
python3 $SCRIPT create \
  --title "0412_1830 PNC路口左转轨迹抖动" \
  --severity B \
  --module PNC \
  --assignee <负责人姓名> \
  --event-time "2026-04-12 18:30"

# 带计划用车 + 软件版本 + 测试地点 + 道路类型 + 天气情况
python3 $SCRIPT create \
  --title "0412_1830 PNC路口左转轨迹抖动" \
  --severity B \
  --module PNC \
  --assignee <负责人姓名> \
  --event-time "2026-04-12 18:30" \
  --planned-vehicle "E2520(3381)" \
  --sw-version-dev "v2.5.0-20260412" \
  --test-location "京津塘高速" \
  --road-type "公路（高速）" \
  --weather "白天" \
  --weather "晴天"

# 带任务归属
python3 $SCRIPT create \
  --title "0412_1830 PNC路口左转轨迹抖动" \
  --severity B \
  --module PNC \
  --assignee <负责人姓名> \
  --event-time "2026-04-12 18:30" \
  --task-ownership "研发-单车"

# 带复现发布号 + 功能模块
python3 $SCRIPT create \
  --title "0412_1830 PNC路口左转轨迹抖动" \
  --severity B \
  --module PNC \
  --assignee <负责人姓名> \
  --event-time "2026-04-12 18:30" \
  --vehicle "E2520(3381)" \
  --replay-version "690db8e49a7370752cf45588" \
  --function-module "主功能"

# 带描述文本
python3 $SCRIPT create \
  --title "test" \
  --severity A \
  --module PNC \
  --assignee <负责人姓名> \
  --event-time "2026-04-12" \
  --description "自动化测试创建，请忽略"
# ────────────────────────────────────────────────────────────

# 添加纯文本评论
python3 $SCRIPT comment 11692 "评论内容"

# 添加文字 + 图片/视频评论（可重复传多个 --file）
python3 $SCRIPT comment-media 11692 \
  --text "截图和视频见附件" \
  --file ./shot.jpg \
  --file ./clip.mp4

# 在工作项附件区上传图片/视频
python3 $SCRIPT attach-media 11692 \
  --file ./shot.jpg \
  --file ./clip.mp4

# 修改负责人
python3 $SCRIPT assign 11692 马朋涛

# 设置问题标签（pnc/功能/系统/NN/动态感知/静态感知/定位/软件）
python3 $SCRIPT set-label 15628 --category pnc --values 轻微画龙
python3 $SCRIPT set-label 15628 --category pnc --values 轻微画龙 画龙压线  # 多标签
python3 $SCRIPT set-label 15628 --category pnc --values 68848f0dccb145eb892ee5ac  # 直接用 option id

# 更新单个字段（通用）
python3 $SCRIPT update-property 15628 --key pncwentiL4wentibiaoqian --value '["68848f0dccb145eb892ee5ac"]'

# 下载评论附件
python3 $SCRIPT download-attachments 11692 --output /tmp/attachments

# 下载描述里的内联图片（原图，保存为 L4-<编号>-desc-N.png）
python3 $SCRIPT download-desc-images 11692 --output ./imgs

# 列出复现发布号（版本）列表
python3 $SCRIPT versions
```

### 能力边界

- 选项 ID 对应的显示名不在 API 返回里，遇到未知选项需与页面对照确认。

---
## 创建缺陷详细说明

### API 端点

```
POST https://pingcode.deepway.com/api/agile/work-item
Content-Type: application/json
```

**已验证可用**（2026-04-12 创建成功 L4-12107；2026-04-15 再次实测创建成功并已删除测试单 L4-12413）。

### Payload 格式

```json
{
  "property_values": [
    {"key": "title",    "value": "缺陷标题"},
    {"key": "description", "value": "<p>HTML描述</p>"},
    {"key": "project_id", "value": "64f5712f67d41786a5f31453"},
    {"key": "type",      "value": "64e6c9940cc5d9da6cf66877"},
    {"key": "type_id",   "value": "64e6c9940cc5d9da6cf66877"},
    {"key": "bugjibie",  "value": "<SEVERITY_OPTION_ID 或 null>"},
    {"key": "L4mokuai",  "value": "<MODULE_OPTION_ID>"},
    {"key": "assignee",  "value": "<MEMBER_UID>"},
    {"key": "wentifashengshijian", "value": {"date": 1744456200, "with_time": 1}},
    {"key": "due",       "value": {"date": null, "with_time": 0}},
    {"key": "ceshicheliangL4biandui", "value": ["<VEHICLE_OPTION_ID>"]},
    {"key": "replay_version", "value": "<REPLAY_VERSION_ID 或 null>"},
    {"key": "ruanjianbanbenL4kaifa", "value": "软件版本(L4开发自测) 或 null"},
    {"key": "ruanjianbanbenL4fangzhen", "value": "软件版本(L4仿真验证) 或 null"},
    {"key": "ruanjianbanbenL4shicheyanzheng", "value": "软件版本(L4实车验证) 或 null"},
    {"key": "daoluleixing", "value": "<ROAD_TYPE_OPTION_ID 或 null>"},
    {"key": "xianluleixing", "value": "<ROUTE_TYPE_OPTION_ID 或 null>"},
    {"key": "gongnengmokuaiL4_1", "value": "<FUNCTION_MODULE_OPTION_ID 或 null>"},
    {"key": "renwuguishu", "value": "<TASK_OWNERSHIP_OPTION_ID 或 null>"},
    {"key": "parent_id", "value": null},
    {"key": "iteration", "value": null},
    {"key": "gongnengwentiL4wentibiaoqian",             "value": []},
    {"key": "xitongwentiL4wentibiaoqian_1",            "value": []},
    {"key": "NNwentiL4",                               "value": []},
    {"key": "dongtaiganzhi",                           "value": []},
    {"key": "jingtaiganzhiL4",                         "value": []},
    {"key": "dingweiwentiL4wentibiaoqian",             "value": []},
    {"key": "pncwentiL4wentibiaoqian",                 "value": []},
    {"key": "ruanjianwentiL4wentibiaoqian",            "value": []},
    {"key": "tianqihuanjingL4",                        "value": []},
    {"key": "daolujisheshiL4changjingbiaoqian_1",      "value": []},
    {"key": "mubiaowuweizhileixinghangweiL4changjingbiaoqian_1", "value": []},
    {"key": "zichezhuangtaiL4changjingbiaoqian_1",     "value": []}
  ]
}
```

### 固定常量

| 字段 | 值 | 含义 |
|------|----|------|
| `project_id` | `64f5712f67d41786a5f31453` | L4 项目 ID |
| `type` / `type_id` | `64e6c9940cc5d9da6cf66877` | L4 缺陷类型 ID |

### 必填字段

| CLI 参数 | payload key | 说明 |
|----------|-------------|------|
| `--title` | `title` | 缺陷标题，建议格式：`MMdd_HHMM 问题描述` |
| `--module` | `L4mokuai` | 模块（见下方 MODULE_MAP） |
| `--assignee` | `assignee` | 负责人姓名（模糊匹配成员列表） |
| `--event-time` | `wentifashengshijian` | 问题发生时间，格式 `YYYY-MM-DD` 或 `YYYY-MM-DD HH:MM` |

### 可选字段

| CLI 参数 | payload key | 说明 |
|----------|-------------|------|
| `--severity` | `bugjibie` | 级别 A/B/C（不填则 null） |
| `--vehicle` / `--planned-vehicle` | `ceshicheliangL4biandui` | 测试车辆 / 计划用车，如 `E2520(3381)` |
| `--replay-version` | `replay_version` | 复现发布号 24 位 hex ID |
| `--description` | `description` | 缺陷描述，纯文本自动转 HTML |
| `--sw-version-dev` | `ruanjianbanbenL4kaifa` | 软件版本(L4开发自测) 文本 |
| `--sw-version-sim` | `ruanjianbanbenL4fangzhen` | 软件版本(L4仿真验证) 文本 |
| `--sw-version-real` | `ruanjianbanbenL4shicheyanzheng` | 软件版本(L4实车验证) 文本 |
| `--road-type` | `daoluleixing` | 道路类型名称或 option id，如 `公路（高速）` |
| `--route-type` / `--test-location` | `xianluleixing` | 线路 / 测试地点名称或 option id，如 `京津塘高速` |
| `--function-module` | `gongnengmokuaiL4_1` | 功能模块名称或 option id，如 `主功能` |
| `--task-ownership` | `renwuguishu` | 任务归属名称或 option id，如 `研发-单车` / `研发-编队` / `运营-编队` |
| `--weather` | `tianqihuanjingL4` | 天气环境标签名称或 option id；可重复传多个，或逗号分隔 |

### 成功响应示例

```json
{
  "code": 200,
  "data": {
    "value": {
      "_id": "69dbb7bdb537d42e22bc6de3",
      "identifier": 12107,
      "whole_identifier": "L4-12107",
      "title": "test",
      "assignee": "31eab5f605d3491cae85375cb7e3e44d",
      "state_id": "64e8440ec95d42be54a2abe4",
      "properties": {
        "L4mokuai": "64f589affc4ea7271fd927d7",
        "bugjibie": null,
        ...
      }
    }
  }
}
```

成功判定：`result["code"] == 200`，缺陷 ID 从 `data.value.identifier` 或 `data.value.whole_identifier` 读取。

### 2026-04-15 新增实测结论

已真实创建测试单验证以下字段可以通过 `POST /api/agile/work-item` 提交：

- **计划用车** → `ceshicheliangL4biandui`（数组，哪怕只有一辆也传数组）
- **软件版本(L4开发自测)** → `ruanjianbanbenL4kaifa`（纯文本字符串）
- **软件版本(L4仿真验证)** → `ruanjianbanbenL4fangzhen`（纯文本字符串）
- **软件版本(L4实车验证)** → `ruanjianbanbenL4shicheyanzheng`（纯文本字符串）
- **测试地点** → `xianluleixing`（单选 option id；CLI 可直接传中文名称）
- **道路类型** → `daoluleixing`（单选 option id；CLI 可直接传中文名称）
- **天气情况** → `tianqihuanjingL4`（级联字段，但提交时直接传**子节点 id 数组**即可；例如 `白天` + `晴天`）

⚠️ 关于 **挂载**：
- 当前通过 `references.properties` 枚举 L4 缺陷类型的全部字段，共发现 **69 个字段**。
- 其中**没有发现名称或 key 明确对应“挂载”**的属性。
- 因此目前不能确认“挂载”对应哪个 API 字段；它可能是：
  1. UI 上的别名；
  2. 某个字段在当前缺陷视图未暴露；
  3. 不是 work-item property，而是别的实体/面板字段。
- 后续若要继续定位，建议直接在创建页 UI 中抓表单 DOM 或 network 请求，按展示文案反查。

### 已知选项映射（本次新增）

**任务归属 `renwuguishu`：**
- `6a01938d9a7370752c069528` = 研发-单车
- `6a01938d9a7370752c069529` = 研发-编队
- `6a01938d9a7370752c06952a` = 运营-编队

**道路类型 `daoluleixing`：**
- `6888a287ccb145eb892f2792` = 公路（高速）
- `6888a287ccb145eb892f2793` = 公路（非高速）
- `6888a287ccb145eb892f2794` = 城市道路
- `6888a287ccb145eb892f2795` = 非结构化道路
- `6888a287ccb145eb892f2796` = 特殊封闭区域

**测试地点 / 线路 `xianluleixing`：**
- `6888a2d0f3267b8ee0ea191c` = 京津塘高速
- `6888a2d0f3267b8ee0ea1921` = 天津东疆保税区
- `6888a2d0f3267b8ee0ea191d` = 京津高速延长线
- `6888a2d0f3267b8ee0ea191e` = 荣乌高速
- `6888a2d0f3267b8ee0ea191f` = 成宜高速
- `6888a2d0f3267b8ee0ea1920` = 广西高速
- `6888a2d0f3267b8ee0ea1924` = 新疆路线
- `6888a2d0f3267b8ee0ea1922` = 合肥新港
- `6888a2d0f3267b8ee0ea1923` = 合肥易事特
- `68ac16cef3267b8ee0eddca7` = 成安渝高速
- `69a5373b83e3f82000e4ea6c` = 甘其毛都收费站-狼山收费站(双向)
- `69ba139183e3f82000e66c51` = 长兴线路

**功能模块 `gongnengmokuaiL4_1`：**
- `69c4fbf2b537d42e22bacb8a` = 主功能
- `69c4fbf2b537d42e22bacb8b` = 安全功能
- `69c4fbf2b537d42e22bacb8c` = 诊断与MRC
- `69c4fbf2b537d42e22bacb8d` = 系统服务

**天气环境 `tianqihuanjingL4`（可多选，提交子节点 id 数组）：**
- 环境类：`白天`=`688c7cc3f3267b8ee0ea7841`，`白天逆光`=`688c7cc3f3267b8ee0ea7842`，`光线明暗变化`=`688c7cc3f3267b8ee0ea7843`，`清晨/日出`=`688c7cc3f3267b8ee0ea7844`，`黄昏/日落`=`688c7cc3f3267b8ee0ea7845`，`正午`=`688c7cc3f3267b8ee0ea7846`，`夜晚无路灯`=`688c7cc3f3267b8ee0ea7847`，`夜晚有路灯`=`688c7cc3f3267b8ee0ea7848`，`夜晚对向强光`=`688c7cc3f3267b8ee0ea7849`
- 天气类：`晴天`=`688c7cc3f3267b8ee0ea784b`，`阴天`=`688c7cc3f3267b8ee0ea784c`，`雨中`=`688c7cc3f3267b8ee0ea784d`，`雨后`=`688c7cc3f3267b8ee0ea784e`，`雪天`=`688c7cc3f3267b8ee0ea784f`，`雾天`=`688c7cc3f3267b8ee0ea7850`，`沙尘`=`688c7cc3f3267b8ee0ea7851`，`烟雾`=`688c7cc3f3267b8ee0ea7852`

### 问题标签字段（多选 type=20）

所有问题标签字段提交时传**选项 id 数组**，不填传 `[]`。

**pnc问题（L4问题标签）`pncwentiL4wentibiaoqian`：**
`运行异常：coredump/帧率异常等`=`688c66a4ccb145eb892f839a`
`车道保持不居中`=`68848f0dccb145eb892ee5a8`
`车道保持压线`=`68848f0dccb145eb892ee5a9`
`跟车往一侧偏`=`68848f0dccb145eb892ee5aa`
`跟车压线`=`68848f0dccb145eb892ee5ab`
`轻微画龙`=`68848f0dccb145eb892ee5ac`
`画龙压线`=`68848f0dccb145eb892ee5ad`
`跨车道画龙`=`68848f0dccb145eb892ee5ae`
`转向过大/过急`=`666babef7c77be3b4afaf968`
`加速过大/过急`=`666babef7c77be3b4afaf96e`
`减速过大/过急`=`68848f0dccb145eb892ee5af`
`异常点刹`=`666babef7c77be3b4afaf970`
`异常急刹`=`666babef7c77be3b4afaf971`
`异常刹停`=`68848f0dccb145eb892ee5b0`
`刹停不起步`=`68848f0dccb145eb892ee5b1`
`漏刹`=`68848f0dccb145eb892ee5b2`
`制动不及时`=`666babef7c77be3b4afaf973`
`速度波动`=`68848f0dccb145eb892ee5b3`
`跟车距离近`=`688c66a4ccb145eb892f839b`
`跟车距离过近/碰撞风险`=`688c66a4ccb145eb892f839c`
`跟车距离远`=`68848f0dccb145eb892ee5b4`
`跟车距离波动`=`68848f0dccb145eb892ee5b5`
`跟停过近`=`666babef7c77be3b4afaf96a`
`跟停过远`=`666babef7c77be3b4afaf96b`
`跟起失败`=`666babef7c77be3b4afaf96c`
`起步过慢`=`68848f0dccb145eb892ee5b6`
`加速过慢`=`68848f0dccb145eb892ee5b7`
`跟停顿挫/不舒适`=`68848f0dccb145eb892ee5b8`
`起步顿挫/不舒适`=`68848f0dccb145eb892ee5b9`
`巡航顿挫/不舒适`=`68848f0dccb145eb892ee5ba`
`跟停二次起步`=`666babef7c77be3b4afaf96d`
`方向盘左右摆`=`68848f0dccb145eb892ee5bb`
`与障碍物横向位置近`=`68848f0dccb145eb892ee5bc`
`与障碍物横向位置过近/碰撞风险`=`68848f0dccb145eb892ee5bd`
`横向避让决策错误`=`68848f0dccb145eb892ee5be`
`变道决策错误`=`666babef7c77be3b4afaf974`
`进入错误车道`=`666babef7c77be3b4afaf967`
`变道失败`=`666babef7c77be3b4afaf97a`
`无效变道`=`68848f0dccb145eb892ee5bf`
`规划轨迹异常`=`68848f0dccb145eb892ee5c0`
`规划轨迹跳变`=`666babef7c77be3b4afaf979`
`纵向控制误差大`=`68848f0dccb145eb892ee5c1`
`横向控制误差大`=`68848f0dccb145eb892ee5c2`
`转向灯/双闪异常开启/关闭`=`68848f0dccb145eb892ee5c3`
`EPB拉起/释放异常`=`68848f0dccb145eb892ee5c4`
`模式切换错误`=`68848f0dccb145eb892ee5c5`
`RVIZ显示异常`=`68848f0dccb145eb892ee5c6`
`预测错误`=`666babef7c77be3b4afaf964`
`压线行驶`=`666babef7c77be3b4afaf965`
`制动过大/过急`=`666babef7c77be3b4afaf96f`
`漏制动`=`666babef7c77be3b4afaf972`
`nudge决策错误`=`666babef7c77be3b4afaf975`
`路径决策错误`=`666babef7c77be3b4afaf976`
`速度决策错误`=`666babef7c77be3b4afaf977`
`变道不平顺`=`666babef7c77be3b4afaf97b`
`变道等待时间短`=`666babef7c77be3b4afaf97c`
`轨迹跟踪误差大`=`666babef7c77be3b4afaf97d`
`制动响应不足`=`6a02886983e3f82000eedd53`
`制动响应超调`=`6a02886983e3f82000eedd54`
`软件运行异常`=`666babef7c77be3b4afaf97e`
`其他`=`666fc7df7c77be3b4afb9237`
`无`=`666fc7c67c77be3b4afb9233`

**功能问题（L4问题标签）`gongnengwentiL4wentibiaoqian`：**
`功能状态机问题`=`68847e11f3267b8ee0e9d5f1`
`编队管理问题`=`68847e11f3267b8ee0e9d5f2`
`HMI问题`=`68847e11f3267b8ee0e9d5f3`
`跟停起步问题`=`68847e11f3267b8ee0e9d5f4`
`切入切出问题`=`68847e11f3267b8ee0e9d5f5`
`横向偏移问题`=`68847e11f3267b8ee0e9d5f6`
`异常转向问题`=`68847e11f3267b8ee0e9d5f7`
`异常制动问题`=`68847e11f3267b8ee0e9d5f8`
`异常变道问题`=`68847e11f3267b8ee0e9d5f9`
`紧急制动问题`=`68847e11f3267b8ee0e9d5fa`
`漏制动问题`=`68d0c591b4bb7e6803140313`
`MRC问题`=`68847e11f3267b8ee0e9d5fb`
`画龙问题`=`68847e11f3267b8ee0e9d5fc`
`压线/偏左/偏右`=`68847e11f3267b8ee0e9d5fd`
`体验类问题`=`68847e11f3267b8ee0e9d5fe`
`转向灯问题`=`68847e11f3267b8ee0e9d5ff`
`碰撞风险问题`=`68847e11f3267b8ee0e9d600`
`跟车类问题`=`68847e11f3267b8ee0e9d601`
`功能模式问题`=`68847e11f3267b8ee0e9d602`
`故障问题`=`68847e11f3267b8ee0e9d603`
`其他`=`666fc8167c77be3b4afb926e`
`无`=`666fa6977c77be3b4afb8c6b`

**系统问题（L4问题标签）`xitongwentiL4wentibiaoqian_1`：**
`关联系统-CDCU`=`68848292ccb145eb892ee4a7`
`关联系统-EBS`=`68848292ccb145eb892ee4a8`
`关联系统-EHPS`=`68848292ccb145eb892ee4a9`
`关联系统-VDCU`=`68848292ccb145eb892ee4aa`
`其他关联系统`=`68848292ccb145eb892ee4ab`
`传感器问题`=`666b9c7b7c77be3b4afae679`
`V2V问题`=`688b3204103d9202861b354b`
`域控问题`=`68848292ccb145eb892ee4ac`
`线束问题`=`68848292ccb145eb892ee4ad`
`通信问题`=`68848292ccb145eb892ee4ae`
`车辆结构件问题`=`68848292ccb145eb892ee4af`
`生产导入问题`=`68848292ccb145eb892ee4b0`
`标定问题`=`68848292ccb145eb892ee4b1`
`其他`=`666fc80b7c77be3b4afb926b`
`无`=`6893186accb145eb89304691`

**NN问题（L4）`NNwentiL4`：**
`运行异常：coredump/帧率异常等`=`6888a5d8f3267b8ee0ea19bc`
`漏检`=`688b49c4ccb145eb892f68c6`
`误检`=`688b49c4ccb145eb892f68c7`
`角度错误`=`688b49c4ccb145eb892f68c8`
`距离错误`=`688b49c4ccb145eb892f68c9`
`抖动`=`688b49c4ccb145eb892f68ca`
`类别错误`=`688b49c4ccb145eb892f68cb`
`OD 属性-遮挡`=`688b49c4ccb145eb892f68cc`
`OD 属性-姿态异常`=`688b49c4ccb145eb892f68cd`
`OD 属性-截断`=`688b49c4ccb145eb892f68ce`
`OD 属性-大小错误`=`688b49c4ccb145eb892f68cf`
`OD 属性-重复框`=`688b49c4ccb145eb892f68d0`
`LD 属性-断线`=`688b49c4ccb145eb892f68d1`
`LD 属性-颜色错误`=`688b49c4ccb145eb892f68d2`
`LD 属性-清晰/磨损`=`688b49c4ccb145eb892f68d3`
`LD 属性-被覆盖/遮挡`=`688b49c4ccb145eb892f68d4`
`LD 属性-重线`=`688b49c4ccb145eb892f68d5`
`无`=`68931834103d9202861c137f`

**动态感知问题（L4）`dongtaiganzhi`：**
`运行异常：coredump/帧率异常等`=`6888a5a4f3267b8ee0ea19a8`
`OD漏检`=`69dc6a3083e3f82000e93b4a`
`OCC漏检`=`69dc6a3083e3f82000e93b4b`
`FuOD漏检`=`688b4b74f3267b8ee0ea59bf`
`VOD漏检`=`688b4b74f3267b8ee0ea59c0`
`LOD漏检`=`6891b90ef3267b8ee0eabd23`
`融合漏检`=`688b4b74f3267b8ee0ea59c1`
`FuOD误检`=`688b4b74f3267b8ee0ea59c2`
`VOD误检`=`688b4b74f3267b8ee0ea59c3`
`LOD误检`=`6891b90ef3267b8ee0eabd24`
`OD误检`=`69dc6a3083e3f82000e93b4c`
`OCC误检`=`69dc6a3083e3f82000e93b4d`
`radar_误检`=`688b4b74f3267b8ee0ea59c4`
`radar_测速异常`=`688b4b74f3267b8ee0ea59c5`
`目标分裂`=`688b4b74f3267b8ee0ea59c6`
`位置不准`=`688b4b74f3267b8ee0ea59c7`
`heading不准`=`688b4b74f3267b8ee0ea59c8`
`速度不准`=`688b4b74f3267b8ee0ea59c9`
`Size不准`=`69dc6a3083e3f82000e93b4e`
`运动状态不准`=`688b4b74f3267b8ee0ea59ca`
`ID跳变`=`688b4b74f3267b8ee0ea59cb`
`类型错误/跳变`=`688b4b74f3267b8ee0ea59cc`
`传感器故障`=`688b4b74f3267b8ee0ea59cd`
`预测-轨迹侵入`=`688b4b74f3267b8ee0ea59ce`
`预测-目标未选中`=`688b4b74f3267b8ee0ea59cf`
`预测-目标识别过晚`=`688b4b74f3267b8ee0ea59d0`
`V2V定位_不可用`=`688b4b74f3267b8ee0ea59d1`
`V2V设置_与实际不符`=`688b4b74f3267b8ee0ea59d2`
`v2v车身信号_异常`=`688b4b74f3267b8ee0ea59d3`
`自车局部定位异常`=`688b4b74f3267b8ee0ea59d4`
`预测_复杂道路结构`=`69dc6a3083e3f82000e93b4f`
`V2V_异常`=`69dc6a3083e3f82000e93b50`
`OD_heading偏`=`69dc6a3083e3f82000e93b51`
`标定异常`=`688b4b74f3267b8ee0ea59d5`
`无`=`68931844103d9202861c1383`

**静态感知问题（L4）`jingtaiganzhiL4`：**
`运行异常：coredump/帧率异常等`=`6888a5c8f3267b8ee0ea19b9`
`HDMap_地图异常`=`688b4cef103d9202861b38ac`
`HDMap_地图引擎异常`=`688b4cef103d9202861b38ad`
`HDMap_位置偏左/偏右`=`688b4cef103d9202861b38ae`
`HDMap_Heading偏左/偏右/跳变`=`688b4cef103d9202861b38af`
`纯感知_漏检测`=`688b4cef103d9202861b38b0`
`纯感知_误检测`=`688b4cef103d9202861b38b1`
`纯感知_类型错误`=`688b4cef103d9202861b38b2`
`纯感知_位置偏差大`=`688b4cef103d9202861b38b3`
`纯感知_heading偏差大`=`688b4cef103d9202861b38b4`
`纯感知_抖动`=`688b4cef103d9202861b38b5`
`纯感知_匝道口/分流/合流错误`=`688b4cef103d9202861b38b6`
`纯感知_匝道`=`688b4cef103d9202861b38b7`
`纯感知_隧道`=`688b4cef103d9202861b38b8`
`融合_位置偏`=`688b4cef103d9202861b38b9`
`融合_heading偏`=`688b4cef103d9202861b38ba`
`融合_类型错误`=`688b4cef103d9202861b38bb`
`融合_mapmatch偏差大`=`688b4cef103d9202861b38bc`
`融合_失效`=`688b4cef103d9202861b38bd`
`融合_ID跳变`=`688b4cef103d9202861b38be`
`routing_路线id匹配失败`=`688b4cef103d9202861b38bf`
`routing_无routing消息`=`688b4cef103d9202861b38c0`
`全局定位状态不可用`=`69dc6a5183e3f82000e93b53`
`无`=`6893183cf3267b8ee0eb3585`

**定位问题（L4问题标签）`dingweiwentiL4wentibiaoqian`：**
`运行异常：coredump/帧率异常等`=`688c5f6af3267b8ee0ea7202`
`全局定位_状态切换`=`688c5f6af3267b8ee0ea7203`
`全局定位_位置偏差大`=`688c5f6af3267b8ee0ea7204`
`全局定位_heading偏差大`=`688c5f6af3267b8ee0ea7205`
`全局定位_网络信号不稳定`=`688c5f6af3267b8ee0ea7206`
`全局定位_mapmatch偏差大`=`688c5f6af3267b8ee0ea7207`
`传感器问题和故障`=`69dc6ac383e3f82000e93b7b`
`全局定位_传感器故障`=`688c5f6af3267b8ee0ea7208`
`全局定位_初始化失败/初始化慢`=`688c5f6af3267b8ee0ea7209`
`全局定位_异常`=`688c5f6af3267b8ee0ea720a`
`局部定位_持续偏向左侧/右侧`=`688c5f6af3267b8ee0ea720b`
`局部定位_帧间变化大`=`688c5f6af3267b8ee0ea720c`
`局部定位_异常`=`688c5f6af3267b8ee0ea720d`
`标定异常`=`688c5f6af3267b8ee0ea720e`
`车速信号异常`=`69dc6ac383e3f82000e93b7c`
`RTK假fix`=`69dc6ac383e3f82000e93b7d`
`前后车全局定位不同源`=`69dc6ac383e3f82000e93b7e`
`IMUbias偏差大`=`69dc6ac383e3f82000e93b7f`
`无`=`6893185a103d9202861c13c6`

**软件问题（L4问题标签）`ruanjianwentiL4wentibiaoqian`：**
`运行异常：coredump/帧率异常等`=`688c6b3ff3267b8ee0ea74c6`
`域控OS/硬件问题`=`666bac967c77be3b4afafa23`
`SOC 环境问题`=`68848fe0103d9202861ab707`
`SOC 底软问题`=`68848fe0103d9202861ab705`
`中间件功能问题`=`68848fe0103d9202861ab700`
`中间件性能问题`=`68848fe0103d9202861ab701`
`SOC 性能问题`=`68848fe0103d9202861ab702`
`SOC数据接入问题`=`666bac967c77be3b4afafa26`
`MCU数据接入问题`=`688c6b3ff3267b8ee0ea74c7`
`编队管理问题`=`68848fe0103d9202861ab6fe`
`V2V 通信问题`=`68848fe0103d9202861ab6ff`
`SOC 故障诊断问题`=`68848fe0103d9202861ab708`
`HMI 问题`=`68848fe0103d9202861ab709`
`ADCU3 状态机问题`=`68848fe0103d9202861ab70a`
`ADCU3 仪表显示问题`=`68848fe0103d9202861ab70b`
`ADCU3 功能模块问题`=`68848fe0103d9202861ab70c`
`ADCU3 通信问题`=`68848fe0103d9202861ab70d`
`ADCU3 故障诊断问题`=`68848fe0103d9202861ab70e`
`无`=`666fc7d07c77be3b4afb9235`

### 注意事项

- **只调用一次** `POST /api/agile/work-item`，不要重复提交（每次调用都会产生新缺陷）
- `description` 字段必须是 HTML 格式（用 `<p>...</p>` 包裹），纯文本不会正确显示
- `wentifashengshijian.date` 为 Unix 时间戳（秒），`with_time=1` 表示含具体时刻，`with_time=0` 表示仅日期
- 多选标签字段（如 `pncwentiL4wentibiaoqian`）不填时传 `[]`，不要传 `null`
- `ceshicheliangL4biandui` 是数组（多选），即使只有一辆车也要传 `["<ID>"]`
- `tianqihuanjingL4` 虽然是级联字段（type=34），但**提交时直接传子节点 id 数组即可**，不需要显式传父节点

---
## 登录态 / Cookie

脚本的 `ensure_auth()` 按下面顺序处理：

1. 读取 `<SKILL_DIR>/.pingcode-cookies.json`（上次登录缓存的 cookie）。
2. 调缺陷视图接口 `POST /api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content`（`{"pageIndex":1,"pageSize":1}`）探活，返回 `code: 200` 即有效。
3. 失效则清空 cookie，用账号密码登录：先 `GET /signin`，再 `POST /api/auth/signin`，请求体 `{"identity": "<username>", "password": "<password>", "remember_me": true}`。
4. 登录成功后把 session cookie 写回 `.pingcode-cookies.json`。

账号密码来源见"首次使用"。登录失败（密码错误等）时提示用户更新凭据，不要反复重试。
---

## 评论区添加文字 + 图片/视频评论

### 能力边界

**已实测可用**：
- 图片：jpg / png
- 视频：原理与图片相同，走相同上传链路；只要 PingCode 前端允许该文件类型并能生成 file_id，即可作为评论附件发送
- 多文件：支持，一个评论可传多个附件

### 完整链路

#### Step 1: 获取上传 token

```http
GET /api/typhon/secret/file/upload-token?scope=1&size=<FILE_SIZE>&t=<TIMESTAMP_MS>
```

- `scope=1`：本次实测评论区/附件区都使用 1
- `size`：文件字节数
- 返回 `data.value`，是后续 atlas 上传使用的 JWT token

#### Step 2: 上传文件到 atlas

```http
POST /atlas/file/upload?token=<UPLOAD_TOKEN>&scope=1
Content-Type: multipart/form-data
```

表单字段：
- `title=<文件名>`
- `file=<二进制文件>`

成功响应示例（节选）：

```json
{
  "code": 200,
  "data": {
    "_id": "69dc6cdbcb9beac983899d61",
    "title": "test_upload.jpg",
    "type": 3,
    "file_type": 1,
    "scope": 1,
    "addition": {
      "ext": "jpg",
      "path": "a231dea1-55db-42c6-bc05-ac3dad5817d8",
      "size": 81610,
      "origin_size": {"width": 1015, "height": 606},
      "preview_path": "a231dea1-55db-42c6-bc05-ac3dad5817d8",
      "thumbnails": [...]
    }
  }
}
```

关键字段：
- `data._id` → **file_id**（后续评论/附件区关联都用它）
- `data.addition.path` → 文件存储路径
- `data.title` → 文件名
- 图片通常会带 `origin_size` / `preview_path` / `thumbnails`

#### Step 3: 发评论并挂附件

```http
POST /api/agile/work-items/{WORK_ITEM_ID}/comment
Content-Type: application/json
```

请求体：

```json
{
  "content": [
    {
      "type": "paragraph",
      "children": [
        {"text": "截图和视频见附件"}
      ]
    }
  ],
  "attachments": ["<FILE_ID_1>", "<FILE_ID_2>"]
}
```

### 关键结论

- 评论接口里的 `attachments` 是**数组**
- `attachments` 内传的是 **file_id**（即 atlas 上传返回的 `data._id`）
- 图片和视频的上传前两步完全一致
- 如果只想发媒体不写文字，`content` 仍建议保留一个空 paragraph

### Python 脚本

```bash
python3 <SKILL_DIR>/pingcode_api.py comment-media 12027 \
  --text "截图和视频见附件" \
  --file ./shot.jpg \
  --file ./clip.mp4
```

---

## 工作项附件区上传图片/视频

### 完整链路

前两步与评论区完全相同：

1. `GET /api/typhon/secret/file/upload-token`
2. `POST /atlas/file/upload`

不同点在第三步：

```http
POST /api/agile/work-items/{WORK_ITEM_ID}/attachment
Content-Type: application/json
```

请求体推荐写法：

```json
{"file_id": "<FILE_ID>"}
```

### 实测结果

**已实测可用**：
- `{"file_id": "<FILE_ID>"}` ✅
- `{"attachment_id": "<FILE_ID>"}` ✅（兼容，但语义不如 `file_id` 清晰）

**已实测失败**：
- `{"attachments": ["<FILE_ID>"]}` ❌
- `{"file_ids": ["<FILE_ID>"]}` ❌

报错：

```json
{
  "code": 400,
  "message": "some attachment id incorrect or some attachment is related for other entity"
}
```

### 关键结论

- 工作项附件区接口是**单文件一次一调**的风格
- 推荐循环多次 `POST /attachment` 来挂多个文件
- 图片/视频共享同一套上传链路；差别只在于 PingCode 后端对文件元数据的补充（图片通常会多出缩略图信息）

### Python 脚本

```bash
python3 <SKILL_DIR>/pingcode_api.py attach-media 12027 \
  --file ./shot.jpg \
  --file ./clip.mp4
```

---

## 注意事项（媒体上传）

- **评论区**：先上传文件，再 `POST /comment`，`attachments` 传数组
- **附件区**：先上传文件，再 `POST /attachment`，body 传单值 `file_id`
- `scope=1` 是当前已验证值
- 文件大小要和 `upload-token` 请求中的 `size` 一致
- 如果要支持大视频，脚本层超时要放宽（当前已给上传接口 120s）
- 从 API 语义看，图片和视频没有走两套不同后端；都是 atlas file upload → work-item 关联
- **获取描述内联图片** 仍然是另一条链，不能混淆

---
---

## 内部 API 参考

### API 端点

```
POST /api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content
Content-Type: application/json
Body: {"pageIndex": N, "pageSize": 50}
```

**已知项目 & 视图 ID：**

| 项目 | PROJECT_ID | VIEW_ID | 备注 |
|------|-----------|---------|------|
| L4无人驾驶 | `64f5712f67d41786a5f31453` | `65353cf7f68adcfcbad03eef` | 全部缺陷视图 |

> 其他项目（L2, ADAS-2, AD-DATA）的 ID 需要首次使用时抓取。

### 返回结构

```json
{
  "data": {
    "value": [...],           // 缺陷数组
    "references": {
      "members": [...],       // 成员数组 (uid → display_name)
      "states": {...},        // 状态映射
      "properties": {...}     // 属性/字段定义
    },
    "total": 7601,
    "page_count": 153,
    "page_size": 50,
    "page_index": 1
  }
}
```

### 缺陷对象字段

**内置字段（直接在 item 上）：**
- `identifier` (number) → 编号，如 11391 表示 L4-11391
- `title` (string) → 标题
- `assignee` (string) → 负责人 uid
- `created_at` (unix timestamp) → 创建时间
- `created_by` (string) → 创建人 uid
- `updated_at` / `updated_by` → 更新时间/人
- `completed_at` / `completed_by` → 完成时间/人
- `state_id` (string) → 状态 ID
- `state_type` (number) → 状态类型
- `start` / `due` → 开始/结束时间
- `priority` (string) → 优先级 ID
- `tags` (array) → 标签
- `description` (string) → 描述

**自定义字段（在 `item.properties` 内）：**

| API Key | 显示名 | 类型 | 值格式 |
|---------|--------|------|--------|
| `bugjibie` | bug级别 | 单选(6) | option ID |
| `L4mokuai` | 模块(L4) | 单选(6) | option ID |
| `wentifashengshijian` | 问题发生时间 | 日期(4) | `{date: unix_ts, with_time: 0\|1}` |
| `ceshicheliangL4biandui` | 测试车辆（L4新） | 多选(20) | option ID 数组 |
| `L4ceshicheliang` | 测试车辆(L4旧) | 单选(6) | option ID |
| `daoluleixing` | 道路类型（L4） | 单选(6) | option ID |
| `xianluleixing` | 线路（L4） | 单选(6) | option ID |
| `gongnengfenleiL4` | 功能分类（L4) | 多选(20) | option ID 数组 |
| `jiejuejieguo L4` | 解决结果 | 单选(6) | option ID |
| `xiufufangan` | 修复方案 | 单选(6) | option ID |
| `fangzhenyanzhengjieguo` | 仿真验证结果 | 单选(6) | option ID |
| `shicheyanzhengjieguo` | 实车验证结果 | 单选(6) | option ID |
| `zhongfuwenti` | 重复问题 | 单选(6) | option ID |
| `ruanjianbanbenL4kaifa` | 软件版本(L4开发自测) | 文本(1) | string |
| `ruanjianbanbenL4fangzhen` | 软件版本(L4仿真验证) | 文本(1) | string |
| `ruanjianbanbenL4shicheyanzheng` | 软件版本(L4实车验证) | 文本(1) | string |
| `replay_version` | 复现发布号 | 发布(21) | ID |
| `wentizujian` | 问题组件 | 文本(1) | string |
| `testwentidaleiIDL4` | 问题大类ID（L4） | 文本(1) | string |
| `ceshiyongliID` | 测试用例ID（L4） | 文本(1) | string |
| `wentiyuanyin` | 问题原因 | 富文本(2) | string |
| `jiejuebanfa` | 解决办法 | 富文本(2) | string |
| `yufangcuoshi` | 预防措施 | 富文本(2) | string |
| `jiancecuoshi` | 检测措施 | 富文本(2) | string |
| `jieguanleixingL4wentibiaoqian` | 是否接管（L4问题标签） | 单选(6) | option ID |
| `gongnengwentiL4wentibiaoqian` | 功能问题（L4问题标签） | 多选(20) | option ID 数组 |
| `xitongwentiL4wentibiaoqian_1` | 系统问题（L4问题标签） | 多选(20) | option ID 数组 |
| `NNwentiL4` | NN问题（L4） | 多选(20) | option ID 数组 |
| `dongtaiganzhi` | 动态感知问题（L4） | 多选(20) | option ID 数组 |
| `jingtaiganzhiL4` | 静态感知问题（L4） | 多选(20) | option ID 数组 |
| `dingweiwentiL4wentibiaoqian` | 定位问题（L4问题标签） | 多选(20) | option ID 数组 |
| `pncwentiL4wentibiaoqian` | pnc问题（L4问题标签） | 多选(20) | option ID 数组 |
| `ruanjianwentiL4wentibiaoqian` | 软件问题（L4问题标签） | 多选(20) | option ID 数组 |
| `tianqihuanjingL4` | 天气环境（L4场景标签) | 级联(34) | option ID |
| `daolujisheshiL4changjingbiaoqian_1` | 道路及设施（L4场景标签） | 级联(34) | option ID |
| `mubiaowuweizhileixinghangweiL4changjingbiaoqian_1` | 目标物（位置+类型+行为）（L4场景标签） | 级联(34) | option ID |
| `zichezhuangtaiL4changjingbiaoqian_1` | 自车状态（L4场景标签） | 级联(34) | option ID |

### 已知 ID 映射（L4 项目）

**bug级别：**
- `64f683b1fad5914126144578` = A
- `64f683b1fad5914126144579` = B
- `64f683b1fad591412614457a` = C

**模块(L4)：**
- `64f589affc4ea7271fd927d7` = PNC
- `64f589affc4ea7271fd927d6` = 动态感知
- `68525d1d103d920286176bd9` = （需确认，含扬尘误检等）
- `64f589affc4ea7271fd927d9` = （需确认，含制动/刹车问题）
- `64f589affc4ea7271fd927dd` = 软件
- `64f589affc4ea7271fd927d8` = 静态感知
- `6928249d83e3f82000de0a25` = （需确认）

**状态：**
- `64e8440ec95d42be54a2abe4` = 未解决
- `64e8443470b6e9d3960e02bb` = 非问题
- `64e844b370b6e9d3960e02c1` = 实车待验证
- `64e84461c95d42be54a2abe8` = 问题整改
- `64e844a3548c9e5fb340d7a3` = 仿真待验证

> **注意：** 选项的显示名不在 API 返回中。首次使用新字段时，需要通过数据交叉对比（找一条已知缺陷的属性值 vs 页面显示）来确认映射。已确认的映射写在上面。

---
---

## 筛选能力

### 支持的筛选字段

所有上表中列出的字段均可筛选。常用的筛选组合：

| 用户请求 | 筛选条件 |
|----------|----------|
| "3月10-11日PNC模块的问题" | `wentifashengshijian` 介于 3/10-3/12, `L4mokuai` = PNC_ID |
| "A级未解决bug" | `bugjibie` = A_ID, `state_id` = 未解决_ID |
| "杨海泉负责的问题" | `assignee` = 杨海泉_UID |
| "排除动态感知的B级以上bug" | `bugjibie` ∈ [A_ID, B_ID], `L4mokuai` ≠ 动态感知_ID |
| "3381车上这周的问题" | `ceshicheliangL4biandui` 包含 3381_ID, 时间范围本周 |

### 筛选模式

1. **正选（包含）**：默认，只保留匹配的
2. **反选（排除）**：用户说"排除"、"不包括"、"除了"、"不是"
3. **多条件 AND**：所有条件同时满足
4. **同字段 OR**：如 "A级或B级" → bugjibie ∈ [A_ID, B_ID]

### 时间字段说明

- **问题发生时间** (`wentifashengshijian`): 实际发生时间，用户最常用
- **创建时间** (`created_at`): 录入时间，可能晚于发生时间
- **开始时间** (`start`) / **结束时间** (`due`): 计划时间，非问题发生时间
- 用户说"xx时间的问题"默认用 **问题发生时间** 筛选

#### 标题中的时间 Fallback

很多缺陷标题包含问题发生时间，有两种格式：
- `MMdd_HHmmss`（6位）：`0313_162612领航车丢失` → 3月13日 16:26:12
- `MMdd_HHMM`（4位）：`0321_1453后车定位异常` → 3月21日 14:53

**当 `wentifashengshijian` 字段为空时，必须用正则从标题提取时间作为 fallback：**
```javascript
// 格式1: MMdd_HHmmss (6位)  格式2: MMdd_HHMM (4位)
let m = title.match(/(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})\D/);
if (!m) m = title.match(/(\d{2})(\d{2})_(\d{2})(\d{2})(?:\D|$)/);
// m[1]=月, m[2]=日, m[3]=时, m[4]=分, m[5]=秒(可能无)
```

> 注意：标题中的时间不含年份，默认取当前年。如果跨年查询需要特殊处理。

---

## 输出格式要求

列出问题列表时，**必须至少包含以下字段**：

| 字段 | 来源 |
|------|------|
| 编号 | `L4-` + `identifier` |
| 级别 | `bugjibie` → 映射为 A/B/C |
| 问题发生时间 | `wentifashengshijian` 或标题 fallback |
| 标题 | `title` |
| 模块 | `L4mokuai` → 映射为 PNC/动态感知/静态感知/软件 等 |
| 负责人 | `assignee` → 通过 memberMap 映射 |
| 状态 | `state_id` → 通过 stateMap 映射 |

已知模块映射参见"已知 ID 映射"章节。

---

## 已知项目

| 项目名称 | URL路径 |
|---------|---------|
| L4无人驾驶项目 | /pjm/projects/L4 |
| 智驾1.0（ANP)项目 | /pjm/projects/L2 |
| 智驾2.0项目 | /pjm/projects/ADAS-2 |
| 智驾数据闭环项目 | /pjm/projects/AD-DATA |

## 修改单个字段（property update）

通过 `PUT /api/agile/work-items/{WORK_ITEM_ID}/property` 可以更新单个字段值（2026-05-13 实测可用）。

```
PUT /api/agile/work-items/{WORK_ITEM_ID}/property
Content-Type: application/json
Body: {"key": "<FIELD_KEY>", "value": <NEW_VALUE>}
```

- `key`：字段 key（如 `pncwentiL4wentibiaoqian`）
- `value`：新值，格式与创建时该字段的值格式一致（多选传数组，单选传 option id 等）
- 成功返回 `code: 200`
- ⚠️ 一次只能更新一个字段，如需更新多个字段需多次调用

---

## 修改负责人（指派/转交）

通过内部 API 修改单个缺陷的负责人，无需打开 UI。

### API 端点

```
PUT /api/agile/work-items/{WORK_ITEM_ID}/assignee
Content-Type: application/json
Body: {"assignee": "<TARGET_UID>"}
```

### 步骤

1. **获取 work_item_id**：从视图查询 API 返回的 `_id` 字段获取（不是 `identifier`）
2. **确认目标成员 UID**：从 `references.members` 映射表中查找
3. **调用 PUT 更新负责人**
4. **验证结果**：重新 GET 确认 `assignee` 已变更

命令行：`python3 <SKILL_DIR>/pingcode_api.py assign <编号> <姓名>`

### ⚠️ 安全约束

- **只修改 `assignee` 字段**，body 中不要传其他字段
- **只操作用户明确指定的缺陷**，严禁批量修改或删除
- 执行前务必确认 `WORK_ITEM_ID` 对应的 `identifier`（编号）与用户要求一致
- 修改后必须验证结果

---

## 注意事项

- 缺陷查找：先从视图分页搜索最近 10 页，找不到再 fallback 到 `/api/ladon/search?keywords={identifier}` 全局搜索。
- 分页最大 `pageSize=50`，大量数据需多次请求。
- 选项 ID 的名称需通过数据对比确认（API 不直接返回选项名）；新字段/新选项出现时先确认映射再使用。
- PQL 模式不可靠（中文字段名不被识别），避免使用。
- 所有写操作（创建、评论、上传、改负责人、改字段）都会真实生效，只对用户明确指定的缺陷操作，不要批量或重复调用。

## 描述内联图片

描述里的图片地址 `/atlas/files/public/{ID}` 直接请求会返回 400401（Token missing）。token 由 `GET /api/typhon/secret/file/public-image-token` 签发（有效期约 3 小时），带上 `?token=` 访问 `/atlas/files/public/{ID}/origin-url` 即得原图（不带 `/origin-url` 是压缩预览图）。`download-desc-images` 已封装这一过程；`detail` 输出里的 `description_image_ids` 是图片 ID 列表。

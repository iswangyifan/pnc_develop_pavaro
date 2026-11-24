#!/usr/bin/env python3
"""
PingCode API Client — L4 无人驾驶项目缺陷管理

纯 HTTP 实现（仅依赖 requests），任何 AI agent / 终端都能直接调用。
通过 requests.Session 维护登录态（cookie），支持缓存到本地文件。

用法:
  # 查询最近 N 天新增缺陷
  python3 pingcode_api.py query --days 2

  # 按模块筛选
  python3 pingcode_api.py query --days 7 --module PNC

  # 按级别筛选
  python3 pingcode_api.py query --days 7 --severity A

  # 按负责人筛选
  python3 pingcode_api.py query --days 7 --assignee 杨海泉

  # 排除某模块
  python3 pingcode_api.py query --days 7 --exclude-module 动态感知

  # 获取单个缺陷详情
  python3 pingcode_api.py detail 11692

  # 创建缺陷（最小必填）
  python3 pingcode_api.py create \
    --title "测试标题" \
    --severity A \
    --module PNC \
    --assignee 杨海泉 \
    --event-time "2026-04-12 23:00" \
    --vehicle "E2520(3381)" \
    --replay-version 690db8e49a7370752cf45588

  # 添加纯文本评论
  python3 pingcode_api.py comment 11692 "评论内容"

  # 添加带图片/视频附件的评论
  python3 pingcode_api.py comment-media 11692 --text "现场截图和视频见附件" --file ./shot.jpg --file ./clip.mp4

  # 在工作项“附件”区域上传图片/视频
  python3 pingcode_api.py attach-media 11692 --file ./shot.jpg --file ./clip.mp4

  # 修改负责人
  python3 pingcode_api.py assign 11692 马朋涛

  # 下载评论附件
  python3 pingcode_api.py download-attachments 11692

  # 下载描述里的内联图片
  python3 pingcode_api.py download-desc-images 11692 --output ./imgs

  # 输出格式: --format json|table (默认 table)

上传媒体文件链路（图片/视频通用）：
  1) GET  /api/typhon/secret/file/upload-token?scope=1&size=<bytes>&t=<ms>
  2) POST /atlas/file/upload?token=<jwt>&scope=1  (multipart/form-data)
  3a) 评论区: POST /api/agile/work-items/{id}/comment      + attachments=[file_id,...]
  3b) 附件区: POST /api/agile/work-items/{id}/attachment   + {"file_id":"..."}
"""

import argparse
import json
import mimetypes
import os
import re
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Optional

import requests

# ── 常量 ──────────────────────────────────────────────

BASE_URL = "https://pingcode.deepway.com"
SCRIPT_DIR = Path(__file__).parent

# 账号密码：环境变量 PINGCODE_USERNAME / PINGCODE_PASSWORD 优先，
# 否则读 skill 目录下的 .pingcode-credentials.json（已被 .gitignore 忽略）
CREDENTIALS_FILE = SCRIPT_DIR / ".pingcode-credentials.json"
COOKIE_FILE = SCRIPT_DIR / ".pingcode-cookies.json"

# L4 项目
PROJECT_ID = "64f5712f67d41786a5f31453"
VIEW_ID = "65353cf7f68adcfcbad03eef"
WORK_ITEM_TYPE_ID = "64e6c9940cc5d9da6cf66877"  # L4 缺陷类型
DEFAULT_RESOLUTION_ID = "64f69d2facd2f4fc6e9f5d4e"  # 解决结果 = 未解决

PAGE_SIZE = 50

TZ_SHANGHAI = timezone(timedelta(hours=8))

# ── ID 映射 ───────────────────────────────────────────

SEVERITY_MAP = {
    "64f683b1fad5914126144578": "A",
    "64f683b1fad5914126144579": "B",
    "64f683b1fad591412614457a": "C",
}
SEVERITY_REVERSE = {v: k for k, v in SEVERITY_MAP.items()}

MODULE_MAP = {
    "64f589affc4ea7271fd927d7": "PNC",
    "64f589affc4ea7271fd927d6": "动态感知",
    "64f589affc4ea7271fd927d8": "静态感知",
    "64f589affc4ea7271fd927dd": "软件",
    "64f589affc4ea7271fd927d9": "系统",
    "64f589affc4ea7271fd927dc": "仿真",
    "64f589affc4ea7271fd927da": "调试",
    "64f589affc4ea7271fd927db": "数据",
    "68525d1d103d920286176bd9": "NN",
    "6928249d83e3f82000de0a25": "定位",
}
MODULE_REVERSE = {}
for k, v in MODULE_MAP.items():
    MODULE_REVERSE.setdefault(v, k)

VEHICLE_MAP = {
    "E2507(2808)": "6891bbb1ccb145eb892fced1",
    "E2507(2809)": "6891bbb1ccb145eb892fced2",
    "E2507(5340)": "6891bbb1ccb145eb892fced3",
    "E2520(0041)": "69086e3f9a7370752cf3edb9",
    "E2520(0038)": "69086e3f9a7370752cf3edba",
    "E1801-3(新编队、辉羲)": "6891bbb1ccb145eb892fced4",
    "E1801-2(新编队、数采)": "6891bbb1ccb145eb892fced5",
    "E1801-5(单车/旧编队)": "6891bbb1ccb145eb892fced6",
    "E1801-4(单车/旧编队)": "6891bbb1ccb145eb892fced7",
    "E1801-1(单车)": "6891bbb1ccb145eb892fced8",
    "E2501-5": "6891bbb1ccb145eb892fced9",
    "仿真": "6891bbb1ccb145eb892fceda",
    "E2507(3516成都客户)": "68ac15e7ccb145eb8932f035",
    "E2507(3517成都客户)": "68ac15e7ccb145eb8932f036",
    "E2520(3382)": "6927b20c9a7370752cf5f5ad",
    "E2520(3381)": "6927b20c9a7370752cf5f5ae",
    "E2521(3415)": "6938dbe69a7370752cf716e0",
    "E2521(3416)": "6938dbe69a7370752cf716e1",
    "E2521(3417)": "6938dbe69a7370752cf716e2",
    "E2521(3418)": "6938dbe69a7370752cf716e3",
    "E2521(3419)": "6938dbe69a7370752cf716e4",
    "E2521(3420)": "6938dbe69a7370752cf716e5",
    "E2521(4502)": "6938dbe69a7370752cf716e6",
    "E2521(4503)": "6938dbe69a7370752cf716e7",
    "E2521(1454)": "69c0f4db83e3f82000e71576",
    "E2521(1455)": "69c0f4db83e3f82000e71577",
    "运营车": "69d606a583e3f82000e8bc91",
}
VEHICLE_REVERSE = {v: k for k, v in VEHICLE_MAP.items()}

ROAD_TYPE_MAP = {
    "公路（高速）": "6888a287ccb145eb892f2792",
    "公路（非高速）": "6888a287ccb145eb892f2793",
    "城市道路": "6888a287ccb145eb892f2794",
    "非结构化道路": "6888a287ccb145eb892f2795",
    "特殊封闭区域": "6888a287ccb145eb892f2796",
}
ROAD_TYPE_REVERSE = {v: k for k, v in ROAD_TYPE_MAP.items()}

ROUTE_TYPE_MAP = {
    "京津塘高速": "6888a2d0f3267b8ee0ea191c",
    "天津东疆保税区": "6888a2d0f3267b8ee0ea1921",
    "京津高速延长线": "6888a2d0f3267b8ee0ea191d",
    "荣乌高速": "6888a2d0f3267b8ee0ea191e",
    "成宜高速": "6888a2d0f3267b8ee0ea191f",
    "广西高速": "6888a2d0f3267b8ee0ea1920",
    "新疆路线": "6888a2d0f3267b8ee0ea1924",
    "合肥新港": "6888a2d0f3267b8ee0ea1922",
    "合肥易事特": "6888a2d0f3267b8ee0ea1923",
    "成安渝高速": "68ac16cef3267b8ee0eddca7",
    "甘其毛都收费站-狼山收费站(双向)": "69a5373b83e3f82000e4ea6c",
    "长兴线路": "69ba139183e3f82000e66c51",
}
ROUTE_TYPE_REVERSE = {v: k for k, v in ROUTE_TYPE_MAP.items()}

FUNCTION_MODULE_MAP = {
    "主功能": "69c4fbf2b537d42e22bacb8a",
    "安全功能": "69c4fbf2b537d42e22bacb8b",
    "诊断与MRC": "69c4fbf2b537d42e22bacb8c",
    "系统服务": "69c4fbf2b537d42e22bacb8d",
}
FUNCTION_MODULE_REVERSE = {v: k for k, v in FUNCTION_MODULE_MAP.items()}

TASK_OWNERSHIP_MAP = {
    "研发-单车": "6a01938d9a7370752c069528",
    "研发-编队": "6a01938d9a7370752c069529",
    "运营-编队": "6a01938d9a7370752c06952a",
}
TASK_OWNERSHIP_REVERSE = {v: k for k, v in TASK_OWNERSHIP_MAP.items()}

# ── 问题标签 Maps ─────────────────────────────────────

PNC_LABEL_MAP = {
    "运行异常：coredump/帧率异常等": "688c66a4ccb145eb892f839a",
    "车道保持不居中": "68848f0dccb145eb892ee5a8",
    "车道保持压线": "68848f0dccb145eb892ee5a9",
    "跟车往一侧偏": "68848f0dccb145eb892ee5aa",
    "跟车压线": "68848f0dccb145eb892ee5ab",
    "轻微画龙": "68848f0dccb145eb892ee5ac",
    "画龙压线": "68848f0dccb145eb892ee5ad",
    "跨车道画龙": "68848f0dccb145eb892ee5ae",
    "转向过大/过急": "666babef7c77be3b4afaf968",
    "加速过大/过急": "666babef7c77be3b4afaf96e",
    "减速过大/过急": "68848f0dccb145eb892ee5af",
    "异常点刹": "666babef7c77be3b4afaf970",
    "异常急刹": "666babef7c77be3b4afaf971",
    "异常刹停": "68848f0dccb145eb892ee5b0",
    "刹停不起步": "68848f0dccb145eb892ee5b1",
    "漏刹": "68848f0dccb145eb892ee5b2",
    "制动不及时": "666babef7c77be3b4afaf973",
    "速度波动": "68848f0dccb145eb892ee5b3",
    "跟车距离近": "688c66a4ccb145eb892f839b",
    "跟车距离过近/碰撞风险": "688c66a4ccb145eb892f839c",
    "跟车距离远": "68848f0dccb145eb892ee5b4",
    "跟车距离波动": "68848f0dccb145eb892ee5b5",
    "跟停过近": "666babef7c77be3b4afaf96a",
    "跟停过远": "666babef7c77be3b4afaf96b",
    "跟起失败": "666babef7c77be3b4afaf96c",
    "起步过慢": "68848f0dccb145eb892ee5b6",
    "加速过慢": "68848f0dccb145eb892ee5b7",
    "跟停顿挫/不舒适": "68848f0dccb145eb892ee5b8",
    "起步顿挫/不舒适": "68848f0dccb145eb892ee5b9",
    "巡航顿挫/不舒适": "68848f0dccb145eb892ee5ba",
    "跟停二次起步": "666babef7c77be3b4afaf96d",
    "方向盘左右摆": "68848f0dccb145eb892ee5bb",
    "与障碍物横向位置近": "68848f0dccb145eb892ee5bc",
    "与障碍物横向位置过近/碰撞风险": "68848f0dccb145eb892ee5bd",
    "横向避让决策错误": "68848f0dccb145eb892ee5be",
    "变道决策错误": "666babef7c77be3b4afaf974",
    "进入错误车道": "666babef7c77be3b4afaf967",
    "变道失败": "666babef7c77be3b4afaf97a",
    "无效变道": "68848f0dccb145eb892ee5bf",
    "规划轨迹异常": "68848f0dccb145eb892ee5c0",
    "规划轨迹跳变": "666babef7c77be3b4afaf979",
    "纵向控制误差大": "68848f0dccb145eb892ee5c1",
    "横向控制误差大": "68848f0dccb145eb892ee5c2",
    "转向灯/双闪异常开启/关闭": "68848f0dccb145eb892ee5c3",
    "EPB拉起/释放异常": "68848f0dccb145eb892ee5c4",
    "模式切换错误": "68848f0dccb145eb892ee5c5",
    "RVIZ显示异常": "68848f0dccb145eb892ee5c6",
    "预测错误": "666babef7c77be3b4afaf964",
    "压线行驶": "666babef7c77be3b4afaf965",
    "制动过大/过急": "666babef7c77be3b4afaf96f",
    "漏制动": "666babef7c77be3b4afaf972",
    "nudge决策错误": "666babef7c77be3b4afaf975",
    "路径决策错误": "666babef7c77be3b4afaf976",
    "速度决策错误": "666babef7c77be3b4afaf977",
    "变道不平顺": "666babef7c77be3b4afaf97b",
    "变道等待时间短": "666babef7c77be3b4afaf97c",
    "轨迹跟踪误差大": "666babef7c77be3b4afaf97d",
    "制动响应不足": "6a02886983e3f82000eedd53",
    "制动响应超调": "6a02886983e3f82000eedd54",
    "软件运行异常": "666babef7c77be3b4afaf97e",
    "其他": "666fc7df7c77be3b4afb9237",
    "无": "666fc7c67c77be3b4afb9233",
}
PNC_LABEL_REVERSE = {v: k for k, v in PNC_LABEL_MAP.items()}

WEATHER_ENV_MAP = {
    "环境": "688c7cc3f3267b8ee0ea7840",
    "白天": "688c7cc3f3267b8ee0ea7841",
    "白天逆光": "688c7cc3f3267b8ee0ea7842",
    "光线明暗变化": "688c7cc3f3267b8ee0ea7843",
    "清晨/日出": "688c7cc3f3267b8ee0ea7844",
    "黄昏/日落": "688c7cc3f3267b8ee0ea7845",
    "正午": "688c7cc3f3267b8ee0ea7846",
    "夜晚无路灯": "688c7cc3f3267b8ee0ea7847",
    "夜晚有路灯": "688c7cc3f3267b8ee0ea7848",
    "夜晚对向强光": "688c7cc3f3267b8ee0ea7849",
    "天气": "688c7cc3f3267b8ee0ea784a",
    "晴天": "688c7cc3f3267b8ee0ea784b",
    "阴天": "688c7cc3f3267b8ee0ea784c",
    "雨中": "688c7cc3f3267b8ee0ea784d",
    "雨后": "688c7cc3f3267b8ee0ea784e",
    "雪天": "688c7cc3f3267b8ee0ea784f",
    "雾天": "688c7cc3f3267b8ee0ea7850",
    "沙尘": "688c7cc3f3267b8ee0ea7851",
    "烟雾": "688c7cc3f3267b8ee0ea7852",
}
WEATHER_ENV_REVERSE = {v: k for k, v in WEATHER_ENV_MAP.items()}

STATE_MAP = {
    "64e8440ec95d42be54a2abe4": "未解决",
    "64e8443470b6e9d3960e02bb": "非问题",
    "64e844b370b6e9d3960e02c1": "实车待验证",
    "64e84461c95d42be54a2abe8": "问题整改",
    "64e844a3548c9e5fb340d7a3": "仿真待验证",
}


# ── 工具函数 ───────────────────────────────────────────

def parse_time_from_title(title: str, year: int = None) -> Optional[float]:
    """从标题中提取问题发生时间（fallback）。
    格式1: MMdd_HHmmss  格式2: MMdd_HHMM
    返回 unix timestamp 或 None。
    """
    if year is None:
        year = datetime.now(TZ_SHANGHAI).year
    # 6 位时间
    m = re.search(r'(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})\D', title)
    if not m:
        # 4 位时间
        m = re.search(r'(\d{2})(\d{2})_(\d{2})(\d{2})(?:\D|$)', title)
    if not m:
        return None
    month, day, hour, minute = int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))
    second = int(m.group(5)) if m.lastindex >= 5 else 0
    try:
        dt = datetime(year, month, day, hour, minute, second, tzinfo=TZ_SHANGHAI)
        return dt.timestamp()
    except ValueError:
        return None


def format_ts(ts: float) -> str:
    """Unix timestamp → 本地时间字符串。"""
    return datetime.fromtimestamp(ts, TZ_SHANGHAI).strftime("%m/%d %H:%M")


def parse_cli_datetime(text: str) -> tuple[int, int]:
    """解析 CLI 时间字符串，返回 (unix_ts, with_time)。
    支持：YYYY-MM-DD / YYYY-MM-DD HH:MM / YYYY-MM-DD HH:MM:SS
    """
    text = text.strip()
    formats = [
        ("%Y-%m-%d %H:%M:%S", 1),
        ("%Y-%m-%d %H:%M", 1),
        ("%Y-%m-%d", 0),
    ]
    for fmt, with_time in formats:
        try:
            dt = datetime.strptime(text, fmt).replace(tzinfo=TZ_SHANGHAI)
            return int(dt.timestamp()), with_time
        except ValueError:
            pass
    raise ValueError(f"不支持的时间格式: {text}")


def to_pingcode_html(text: str) -> str:
    """普通文本 → PingCode 富文本 HTML（最小格式）。"""
    lines = text.splitlines() or [""]
    blocks = []
    for line in lines:
        escaped = (
            line.replace("&", "&amp;")
            .replace("<", "&lt;")
            .replace(">", "&gt;")
        )
        blocks.append(f"<p>{escaped}</p>")
    return "".join(blocks)


def truncate(s: str, maxlen: int = 60) -> str:
    return s if len(s) <= maxlen else s[:maxlen - 1] + "…"


def guess_content_type(path: Path) -> str:
    ctype, _ = mimetypes.guess_type(str(path))
    return ctype or "application/octet-stream"


# ── PingCode Client ───────────────────────────────────

class PingCodeClient:
    def __init__(self):
        self.session = requests.Session()
        self.session.headers.update({
            "User-Agent": "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 Chrome/120.0.0.0 Safari/537.36",
            "Accept": "application/json, text/plain, */*",
        })
        self._member_map: dict = {}
        self._state_map: dict = {}
        self._page_count: int = 0
        self._total: int = 0

    # ── 登录 / Cookie ────────────────────────────────

    def _load_cookies(self) -> bool:
        """从本地 cookie 缓存文件加载 cookie。"""
        loaded = False

        if COOKIE_FILE.exists():
            try:
                cookies = json.loads(COOKIE_FILE.read_text())
                for c in cookies:
                    self.session.cookies.set(c["name"], c["value"], domain=c.get("domain", ""))
                loaded = loaded or bool(cookies)
            except Exception:
                pass

        return loaded

    def _save_cookies(self):
        """保存当前 cookie 到本地文件。"""
        cookies = []
        for c in self.session.cookies:
            cookies.append({"name": c.name, "value": c.value, "domain": c.domain})
        COOKIE_FILE.write_text(json.dumps(cookies, ensure_ascii=False))

    def _login(self) -> bool:
        """用账号密码登录 PingCode，返回是否成功。"""
        username = os.environ.get("PINGCODE_USERNAME", "")
        password = os.environ.get("PINGCODE_PASSWORD", "")
        if not (username and password):
            if not CREDENTIALS_FILE.exists():
                print(f"❌ 未找到账号密码：请设置环境变量 PINGCODE_USERNAME / PINGCODE_PASSWORD，"
                      f"或创建 {CREDENTIALS_FILE}", file=sys.stderr)
                return False
            creds = json.loads(CREDENTIALS_FILE.read_text())
            username = creds.get("username", "")
            password = creds.get("password", "")
        if not username or not password:
            print("❌ 账号或密码为空", file=sys.stderr)
            return False

        # Step 1: 获取登录页拿 CSRF / 初始 cookie
        self.session.get(f"{BASE_URL}/signin", timeout=15)

        # Step 2: 尝试 API 登录
        login_payload = {
            "identity": username,
            "password": password,
            "remember_me": True,
        }
        r = self.session.post(
            f"{BASE_URL}/api/auth/signin",
            json=login_payload,
            headers={"Content-Type": "application/json"},
            timeout=15,
        )
        if r.status_code == 200:
            data = r.json()
            if data.get("code") == 200 or data.get("data"):
                self._save_cookies()
                return True
            else:
                print(f"❌ 登录失败: {data.get('message', 'unknown')}", file=sys.stderr)
                return False
        else:
            print(f"❌ 登录请求失败: HTTP {r.status_code}", file=sys.stderr)
            return False

    def ensure_auth(self) -> bool:
        """确保已登录。先尝试 cookie，失败则重新登录。"""
        self._load_cookies()

        def _check() -> bool:
            r = self.session.post(
                f"{BASE_URL}/api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content",
                json={"pageIndex": 1, "pageSize": 1},
                headers={"Content-Type": "application/json"},
                timeout=15,
            )
            if r.status_code == 200:
                data = r.json()
                return data.get("code") == 200 and data.get("data")
            return False

        if _check():
            return True

        # 清掉内存 cookie 后再用本地 cookie 文件重试一次
        self.session.cookies.clear()
        if COOKIE_FILE.exists():
            try:
                cookies = json.loads(COOKIE_FILE.read_text())
                for c in cookies:
                    self.session.cookies.set(c["name"], c["value"], domain=c.get("domain", ""))
                if _check():
                    return True
            except Exception:
                pass

        # Cookie 失效，重新登录
        print("🔑 Cookie 失效，正在重新登录...", file=sys.stderr)
        return self._login()

    # ── 核心 API ──────────────────────────────────────

    def _fetch_view_page(self, page: int) -> dict:
        """获取缺陷视图的一页数据。"""
        r = self.session.post(
            f"{BASE_URL}/api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content",
            json={"pageIndex": page, "pageSize": PAGE_SIZE},
            headers={"Content-Type": "application/json"},
            timeout=30,
        )
        r.raise_for_status()
        return r.json()

    def _init_mappings(self):
        """从第一页初始化成员映射、状态映射、总页数。"""
        data = self._fetch_view_page(1)
        refs = data["data"]["references"]

        self._member_map = {}
        for m in refs.get("members", []):
            self._member_map[m["uid"]] = m["display_name"]

        # 合并远程状态映射（远程优先）
        self._state_map = dict(STATE_MAP)
        states_data = refs.get("states", {})
        if isinstance(states_data, dict):
            for sid, sobj in states_data.items():
                if isinstance(sobj, dict):
                    self._state_map[sid] = sobj.get("name", sid)
                else:
                    self._state_map[sid] = str(sobj)
        elif isinstance(states_data, list):
            for sobj in states_data:
                if isinstance(sobj, dict) and "_id" in sobj:
                    self._state_map[sobj["_id"]] = sobj.get("name", sobj["_id"])

        self._page_count = data["data"]["page_count"]
        self._total = data["data"]["total"]

    def _resolve_member(self, uid: str) -> str:
        return self._member_map.get(uid, uid or "未分配")

    def _resolve_state(self, sid: str) -> str:
        return self._state_map.get(sid, sid)

    # ── 查询 ──────────────────────────────────────────

    def query_defects(
        self,
        days: int = 2,
        severity: str = None,
        module: str = None,
        exclude_module: str = None,
        assignee: str = None,
        time_field: str = "created_at",
        max_pages: int = 30,
    ) -> list[dict]:
        """
        查询缺陷列表。

        Args:
            days: 查最近几天（基于 time_field）
            severity: 按级别筛选 (A/B/C)
            module: 按模块筛选（中文名）
            exclude_module: 排除模块（中文名）
            assignee: 按负责人筛选（中文名，模糊匹配）
            time_field: 时间筛选字段，created_at 或 event_time
            max_pages: 最多往前翻几页
        """
        self._init_mappings()

        now = datetime.now(TZ_SHANGHAI)
        start_ts = (now - timedelta(days=days)).replace(hour=0, minute=0, second=0, microsecond=0).timestamp()
        end_ts = (now + timedelta(days=1)).replace(hour=0, minute=0, second=0, microsecond=0).timestamp()

        # 预处理筛选条件
        sev_id = SEVERITY_REVERSE.get(severity.upper()) if severity else None
        mod_id = MODULE_REVERSE.get(module) if module else None
        exclude_mod_id = MODULE_REVERSE.get(exclude_module) if exclude_module else None

        results = []
        seen = set()

        for page in range(self._page_count, max(0, self._page_count - max_pages), -1):
            data = self._fetch_view_page(page)
            items = data["data"]["value"]
            stop_early = False

            for item in items:
                ident = item["identifier"]
                if ident in seen:
                    continue
                seen.add(ident)

                # 确定时间戳
                if time_field == "event_time":
                    wt = item.get("properties", {}).get("wentifashengshijian")
                    ts = wt["date"] if wt and wt.get("date") else parse_time_from_title(item["title"])
                else:
                    ts = item.get("created_at")

                if ts is None:
                    continue
                if ts < start_ts:
                    stop_early = True
                    continue
                if ts >= end_ts:
                    continue

                # 筛选条件
                props = item.get("properties", {})
                if sev_id and props.get("bugjibie") != sev_id:
                    continue
                if mod_id and props.get("L4mokuai") != mod_id:
                    continue
                if exclude_mod_id and props.get("L4mokuai") == exclude_mod_id:
                    continue
                if assignee:
                    name = self._resolve_member(item.get("assignee", ""))
                    if assignee not in name:
                        continue

                # 问题发生时间（显示用，优先 wentifashengshijian）
                event_ts = None
                wt = props.get("wentifashengshijian")
                if wt and wt.get("date"):
                    event_ts = wt["date"]
                else:
                    event_ts = parse_time_from_title(item["title"])

                results.append({
                    "id": f"L4-{ident}",
                    "_id": item["_id"],
                    "severity": SEVERITY_MAP.get(props.get("bugjibie"), "-"),
                    "module": MODULE_MAP.get(props.get("L4mokuai"), props.get("L4mokuai", "-")),
                    "title": item["title"],
                    "event_time": format_ts(event_ts) if event_ts else "-",
                    "assignee": self._resolve_member(item.get("assignee", "")),
                    "state": self._resolve_state(item.get("state_id", "")),
                    "created_by": self._resolve_member(item.get("created_by", "")),
                    "created_at": format_ts(item["created_at"]) if item.get("created_at") else "-",
                })

            if stop_early:
                break

        # 按编号降序
        results.sort(key=lambda x: int(x["id"].replace("L4-", "")), reverse=True)
        return results

    # ── 详情 ──────────────────────────────────────────

    def _search_by_ladon(self, identifier: int) -> Optional[str]:
        """通过 ladon 全局搜索 API 查找 work_item _id（视图搜索失败时的 fallback）。"""
        try:
            r = self.session.get(
                f"{BASE_URL}/api/ladon/search",
                params={"keywords": str(identifier)},
                timeout=15,
            )
            r.raise_for_status()
            data = r.json()
            raw = data.get("data", [])
            # data 可能是 list 或 dict（如 {"value": [...]}）
            if isinstance(raw, dict):
                results = raw.get("value", [])
            else:
                results = raw
            # 在结果中精确匹配 identifier（ladon 返回格式如 "L4-13382" 或整数）
            target_str = str(identifier)
            for item in results:
                item_id = item.get("identifier")
                if item_id == identifier or item_id == target_str:
                    return item.get("_id") or item.get("work_item_id")
                # 处理 "L4-13382" 格式
                if isinstance(item_id, str) and item_id.endswith(f"-{target_str}"):
                    return item.get("_id") or item.get("work_item_id")
        except Exception:
            pass
        return None

    def _find_work_item_id(self, identifier: int) -> Optional[str]:
        """通过编号查找 work_item _id（先从视图搜索，失败则用 ladon 全局搜索）。"""
        self._init_mappings()
        for page in range(self._page_count, max(0, self._page_count - 10), -1):
            data = self._fetch_view_page(page)
            for item in data["data"]["value"]:
                if item["identifier"] == identifier:
                    return item["_id"]
        # 视图搜索未找到，尝试 ladon 全局搜索
        return self._search_by_ladon(identifier)

    def get_detail(self, identifier: int) -> dict:
        """获取缺陷完整详情。"""
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}

        r = self.session.get(f"{BASE_URL}/api/agile/work-items/{work_item_id}", timeout=15)
        r.raise_for_status()
        data = r.json()
        item = data["data"]["value"]
        refs = data["data"]["references"]

        # 更新成员映射
        for m in refs.get("members", []):
            self._member_map[m["uid"]] = m["display_name"]

        props = item.get("properties", {})

        # 解析描述纯文本
        desc_text = ""
        desc_raw = item.get("description", "")
        if desc_raw:
            # 去除 HTML 标签提取纯文本
            desc_text = re.sub(r'<[^>]+>', ' ', desc_raw).strip()
            desc_text = re.sub(r'\s+', ' ', desc_text)

        # 描述中的图片 ID
        desc_image_ids = re.findall(r'atlas/files/public/([a-f0-9]+)', desc_raw)

        # 解析评论
        comments = []
        for c in item.get("comments", []):
            text = ""
            for block in (c.get("content") or []):
                for child in block.get("children", []):
                    text += child.get("text", "")
                text += "\n"
            text = text.strip()

            attachments = []
            for att in (c.get("attachments") or []):
                attachments.append({
                    "id": att["_id"],
                    "title": att.get("title", ""),
                    "size": att.get("addition", {}).get("size"),
                    "token": att.get("token"),
                })

            comments.append({
                "creator": self._resolve_member(c.get("created_by", "")),
                "created_at": format_ts(c["created_at"]) if c.get("created_at") else "-",
                "text": text,
                "attachments": attachments,
            })

        return {
            "id": f"L4-{identifier}",
            "_id": work_item_id,
            "title": item["title"],
            "severity": SEVERITY_MAP.get(props.get("bugjibie"), "-"),
            "module": MODULE_MAP.get(props.get("L4mokuai"), "-"),
            "assignee": self._resolve_member(item.get("assignee", "")),
            "state": self._resolve_state(item.get("state_id", "")),
            "created_by": self._resolve_member(item.get("created_by", "")),
            "description": desc_text,
            "description_image_ids": desc_image_ids,
            "comments": comments,
        }

    # ── 复现发布号列表 ──────────────────────────────────

    def list_versions(self) -> list[dict]:
        """获取 L4 项目的复现发布号（版本）列表。"""
        self._init_mappings()
        # 通过视图查询获取 references.versions
        VIEW_URL = f"{BASE_URL}/api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content"
        r = self.session.post(VIEW_URL, json={"pageIndex": 1, "pageSize": 1}, timeout=15)
        r.raise_for_status()
        data = r.json()
        versions = data.get("data", {}).get("references", {}).get("versions", [])
        return [
            {"id": v.get("_id"), "name": v.get("name"), "stage": v.get("stage_name")}
            for v in versions
        ]

    # ── 创建缺陷 ──────────────────────────────────────

    def _resolve_member_uid(self, assignee_name: str) -> Optional[str]:
        if not self._member_map:
            self._init_mappings()
        for uid, name in self._member_map.items():
            if assignee_name in name:
                return uid
        return None

    def _resolve_vehicle_id(self, vehicle: str) -> str:
        if vehicle in VEHICLE_MAP:
            return VEHICLE_MAP[vehicle]
        # 允许直接传 option id
        if re.fullmatch(r"[a-f0-9]{24}", vehicle):
            return vehicle
        raise ValueError(f"未知测试车辆: {vehicle}")

    def _resolve_choice_id(self, value: str, mapping: dict[str, str], field_name: str) -> str:
        if value in mapping:
            return mapping[value]
        if re.fullmatch(r"[a-f0-9]{24}", value):
            return value
        raise ValueError(f"未知{field_name}: {value}")

    def _resolve_multi_choice_ids(self, values, mapping: dict[str, str], field_name: str) -> list[str]:
        if not values:
            return []
        if isinstance(values, str):
            raw_values = [values]
        else:
            raw_values = list(values)

        normalized = []
        for raw in raw_values:
            if raw is None:
                continue
            for part in re.split(r"[,，]", str(raw)):
                part = part.strip()
                if part:
                    normalized.append(part)

        return [self._resolve_choice_id(v, mapping, field_name) for v in normalized]

    def create_defect(
        self,
        title: str,
        module: str,
        assignee: str,
        event_time: str,
        severity: str = None,
        vehicle: str = None,
        replay_version: str = None,
        description: str = "",
        sw_version_dev: str = None,
        sw_version_sim: str = None,
        sw_version_real: str = None,
        road_type: str = None,
        route_type: str = None,
        function_module: str = None,
        weather: list[str] = None,
        task_ownership: str = None,
    ) -> dict:
        """
        创建 L4 缺陷。

        必填参数：
          title       - 缺陷标题，建议格式：MMdd_HHMM 问题描述
          module      - 模块名称（中文），如 PNC / 动态感知 / 静态感知 / 软件 / 系统 / 定位
          assignee    - 负责人姓名（支持模糊匹配成员列表）
          event_time  - 问题发生时间，格式：YYYY-MM-DD 或 YYYY-MM-DD HH:MM 或 YYYY-MM-DD HH:MM:SS

        可选参数：
          severity         - 缺陷级别 A/B/C（不填默认 null）
          vehicle          - 测试车辆 / 计划用车，如 E2520(3381)（不填则为空）
          replay_version   - 复现发布号 24位hex ID（不填则为空）
          description      - 纯文本描述，自动转 HTML（不填则空）
          sw_version_dev   - 软件版本(L4开发自测) 文本
          sw_version_sim   - 软件版本(L4仿真验证) 文本
          sw_version_real  - 软件版本(L4实车验证) 文本
          road_type        - 道路类型名称或 option id，例如 城市道路
          route_type       - 线路 / 测试地点名称或 option id，例如 京津塘高速
          function_module  - 功能模块名称或 option id，例如 主功能
          weather          - 天气环境标签名称或 option id，支持多个（如 ["白天", "晴天"]）
          task_ownership   - 任务归属名称或 option id，例如 研发-单车 / 研发-编队 / 运营-编队

        成功返回：
          {
            "success": True,
            "id": "L4-12107",      # 缺陷编号
            "_id": "69dbb7b...",   # 内部 MongoDB ID
            "title": "...",
            "severity": "B",
            "module": "PNC",
            "assignee": "张三",
            "state": "未解决"
          }

        注意：每次调用都会真实创建一条缺陷，不要重复调用！
        """
        self._init_mappings()

        sev_id = SEVERITY_REVERSE.get(severity.upper()) if severity else None

        mod_id = MODULE_REVERSE.get(module)
        if not mod_id:
            return {"error": f"未知模块: {module}", "available": sorted(MODULE_REVERSE.keys())}

        assignee_uid = self._resolve_member_uid(assignee) if assignee else None
        if assignee and not assignee_uid:
            return {"error": f"未找到成员: {assignee}", "available": sorted(set(self._member_map.values()))}

        try:
            event_ts, with_time = parse_cli_datetime(event_time)
        except ValueError as e:
            return {"error": str(e)}

        # vehicle 可选
        vehicle_id = None
        if vehicle:
            try:
                vehicle_id = self._resolve_vehicle_id(vehicle)
            except ValueError as e:
                return {"error": str(e)}

        # replay_version 可选
        if replay_version and not re.fullmatch(r"[a-f0-9]{24}", replay_version):
            return {"error": f"replay_version 看起来不是合法 ID: {replay_version}"}

        try:
            road_type_id = self._resolve_choice_id(road_type, ROAD_TYPE_MAP, "道路类型") if road_type else None
            route_type_id = self._resolve_choice_id(route_type, ROUTE_TYPE_MAP, "线路/测试地点") if route_type else None
            function_module_id = self._resolve_choice_id(function_module, FUNCTION_MODULE_MAP, "功能模块") if function_module else None
            weather_ids = self._resolve_multi_choice_ids(weather, WEATHER_ENV_MAP, "天气环境") if weather else []
            task_ownership_id = self._resolve_choice_id(task_ownership, TASK_OWNERSHIP_MAP, "任务归属") if task_ownership else None
        except ValueError as e:
            return {"error": str(e)}

        payload = {
            "property_values": [
                {"key": "title", "value": title},
                {"key": "description", "value": to_pingcode_html(description or "")},
                {"key": "wentizujian", "value": None},
                {"key": "wentiyuanyin", "value": None},
                {"key": "jiejuebanfa", "value": None},
                {"key": "attachments", "value": None},
                {"key": "project_id", "value": PROJECT_ID},
                {"key": "type", "value": WORK_ITEM_TYPE_ID},
                {"key": "bugjibie", "value": sev_id},
                {"key": "L4mokuai", "value": mod_id},
                {"key": "assignee", "value": assignee_uid},
                {"key": "wentifashengshijian", "value": {"date": event_ts, "with_time": with_time}},
                {"key": "due", "value": {"date": None, "with_time": 0}},
                {"key": "ceshicheliangL4biandui", "value": [vehicle_id] if vehicle_id else []},
                {"key": "replay_version", "value": replay_version or None},
                {"key": "ruanjianbanbenL4kaifa", "value": sw_version_dev},
                {"key": "ruanjianbanbenL4fangzhen", "value": sw_version_sim},
                {"key": "ruanjianbanbenL4shicheyanzheng", "value": sw_version_real},
                {"key": "daoluleixing", "value": road_type_id},
                {"key": "xianluleixing", "value": route_type_id},
                {"key": "gongnengmokuaiL4_1", "value": function_module_id},
                {"key": "renwuguishu", "value": task_ownership_id},
                {"key": "gongnengwentiL4wentibiaoqian", "value": []},
                {"key": "xitongwentiL4wentibiaoqian_1", "value": []},
                {"key": "NNwentiL4", "value": []},
                {"key": "dongtaiganzhi", "value": []},
                {"key": "jingtaiganzhiL4", "value": []},
                {"key": "dingweiwentiL4wentibiaoqian", "value": []},
                {"key": "pncwentiL4wentibiaoqian", "value": []},
                {"key": "ruanjianwentiL4wentibiaoqian", "value": []},
                {"key": "tianqihuanjingL4", "value": weather_ids},
                {"key": "daolujisheshiL4changjingbiaoqian_1", "value": []},
                {"key": "mubiaowuweizhileixinghangweiL4changjingbiaoqian_1", "value": []},
                {"key": "zichezhuangtaiL4changjingbiaoqian_1", "value": []},
                {"key": "parent_id", "value": None},
                {"key": "type_id", "value": WORK_ITEM_TYPE_ID},
                {"key": "iteration", "value": None},
                {"key": "jiejuejieguoL4", "value": DEFAULT_RESOLUTION_ID},
                {"key": "zhongfuwenti", "value": None},
                {"key": "xiufufangan", "value": None},
                {"key": "fangzhenyanzhengjieguo", "value": None},
                {"key": "shicheyanzhengjieguo", "value": None},
            ]
        }

        r = self.session.post(
            f"{BASE_URL}/api/agile/work-item",
            json=payload,
            headers={"Content-Type": "application/json"},
            timeout=30,
        )
        r.raise_for_status()
        result = r.json()
        if result.get("code") != 200:
            return {"error": result.get("message", "unknown"), "raw": result}

        value = result["data"]["value"]
        props = value.get("properties", {})
        return {
            "success": True,
            "id": value.get("whole_identifier") or f"L4-{value.get('identifier')}",
            "_id": value.get("_id"),
            "short_id": value.get("short_id"),
            "title": value.get("title"),
            "severity": SEVERITY_MAP.get(props.get("bugjibie"), props.get("bugjibie")),
            "module": MODULE_MAP.get(props.get("L4mokuai"), props.get("L4mokuai")),
            "assignee": self._resolve_member(value.get("assignee", "")),
            "state": self._resolve_state(value.get("state_id", "")),
            "event_time": format_ts(props["wentifashengshijian"]["date"]) if props.get("wentifashengshijian", {}).get("date") else "-",
            "vehicle": [VEHICLE_REVERSE.get(v, v) for v in props.get("ceshicheliangL4biandui", [])],
            "sw_version_dev": props.get("ruanjianbanbenL4kaifa"),
            "sw_version_sim": props.get("ruanjianbanbenL4fangzhen"),
            "sw_version_real": props.get("ruanjianbanbenL4shicheyanzheng"),
            "road_type": ROAD_TYPE_REVERSE.get(props.get("daoluleixing"), props.get("daoluleixing")),
            "route_type": ROUTE_TYPE_REVERSE.get(props.get("xianluleixing"), props.get("xianluleixing")),
            "function_module": FUNCTION_MODULE_REVERSE.get(props.get("gongnengmokuaiL4_1"), props.get("gongnengmokuaiL4_1")),
            "weather": [WEATHER_ENV_REVERSE.get(v, v) for v in props.get("tianqihuanjingL4", [])],
            "task_ownership": TASK_OWNERSHIP_REVERSE.get(props.get("renwuguishu"), props.get("renwuguishu")),
        }

    # ── 评论 ──────────────────────────────────────────

    def add_comment(self, identifier: int, text: str) -> dict:
        """给缺陷添加纯文本评论。"""
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}

        paragraphs = [
            {"type": "paragraph", "children": [{"text": line}]}
            for line in text.split("\n")
        ]
        r = self.session.post(
            f"{BASE_URL}/api/agile/work-items/{work_item_id}/comment",
            json={"content": paragraphs},
            headers={"Content-Type": "application/json"},
            timeout=15,
        )
        r.raise_for_status()
        result = r.json()
        if result.get("code") == 200:
            value = result["data"]["value"]
            return {
                "success": True,
                "comment_id": value["_id"],
                "attachment_count": value.get("attachment_count", 0),
            }
        return {"error": result.get("message", "unknown"), "raw": result}

    def _upload_file(self, file_path: str) -> dict:
        """上传单个文件到 atlas，返回 file metadata。适用于图片/视频/普通文件。"""
        path = Path(file_path).expanduser().resolve()
        if not path.exists() or not path.is_file():
            return {"error": f"文件不存在: {file_path}"}

        size = path.stat().st_size
        token_r = self.session.get(
            f"{BASE_URL}/api/typhon/secret/file/upload-token",
            params={"scope": 1, "size": size, "t": int(time.time() * 1000)},
            timeout=30,
        )
        token_r.raise_for_status()
        token_result = token_r.json()
        if token_result.get("code") != 200:
            return {"error": token_result.get("message", "获取上传 token 失败"), "raw": token_result}

        upload_token = token_result["data"]["value"]
        with path.open("rb") as f:
            files = {
                "title": (None, path.name),
                "file": (path.name, f, guess_content_type(path)),
            }
            upload_r = self.session.post(
                f"{BASE_URL}/atlas/file/upload",
                params={"token": upload_token, "scope": 1},
                files=files,
                timeout=120,
            )
        upload_r.raise_for_status()
        upload_result = upload_r.json()
        if upload_result.get("code") != 200:
            return {"error": upload_result.get("message", "上传文件失败"), "raw": upload_result}
        return upload_result["data"]

    def add_comment_with_media(self, identifier: int, text: str, files: list[str]) -> dict:
        """给缺陷添加文字+媒体附件评论。图片/视频都走同一上传链路。"""
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}
        if not files:
            return {"error": "至少提供一个 --file"}

        uploaded = []
        file_ids = []
        for file_path in files:
            info = self._upload_file(file_path)
            if "error" in info:
                return {"error": f"上传失败: {file_path}", "detail": info, "uploaded": uploaded}
            uploaded.append({
                "file_id": info.get("_id"),
                "title": info.get("title"),
                "size": info.get("addition", {}).get("size"),
                "ext": info.get("addition", {}).get("ext"),
                "path": info.get("addition", {}).get("path"),
            })
            file_ids.append(info.get("_id"))

        paragraphs = [
            {"type": "paragraph", "children": [{"text": line}]}
            for line in (text.split("\n") if text else [""])
        ]
        r = self.session.post(
            f"{BASE_URL}/api/agile/work-items/{work_item_id}/comment",
            json={"content": paragraphs, "attachments": file_ids},
            headers={"Content-Type": "application/json"},
            timeout=30,
        )
        r.raise_for_status()
        result = r.json()
        if result.get("code") != 200:
            return {"error": result.get("message", "评论失败"), "raw": result, "uploaded": uploaded}

        value = result["data"]["value"]
        return {
            "success": True,
            "comment_id": value["_id"],
            "attachment_count": value.get("attachment_count", 0),
            "uploaded": uploaded,
        }

    def attach_media(self, identifier: int, files: list[str]) -> dict:
        """在工作项附件区上传媒体文件。图片/视频都适用。"""
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}
        if not files:
            return {"error": "至少提供一个 --file"}

        attached = []
        for file_path in files:
            info = self._upload_file(file_path)
            if "error" in info:
                return {"error": f"上传失败: {file_path}", "detail": info, "attached": attached}
            file_id = info.get("_id")
            r = self.session.post(
                f"{BASE_URL}/api/agile/work-items/{work_item_id}/attachment",
                json={"file_id": file_id},
                headers={"Content-Type": "application/json"},
                timeout=30,
            )
            r.raise_for_status()
            result = r.json()
            if result.get("code") != 200:
                return {"error": result.get("message", "挂附件失败"), "raw": result, "attached": attached}
            value = result["data"]["value"]
            attached.append({
                "attachment_id": value.get("_id"),
                "file_id": value.get("file_id"),
                "title": value.get("title"),
                "size": value.get("addition", {}).get("size"),
                "ext": value.get("addition", {}).get("ext"),
                "path": value.get("addition", {}).get("path"),
            })

        return {"success": True, "attached": attached}

    # ── 修改负责人 ────────────────────────────────────

    def assign(self, identifier: int, assignee_name: str) -> dict:
        """修改缺陷负责人。assignee_name 支持模糊匹配。"""
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}

        # 查找目标成员 UID
        target_uid = None
        for uid, name in self._member_map.items():
            if assignee_name in name:
                target_uid = uid
                break
        if not target_uid:
            return {"error": f"未找到成员: {assignee_name}", "available": list(set(self._member_map.values()))}

        r = self.session.put(
            f"{BASE_URL}/api/agile/work-items/{work_item_id}/assignee",
            json={"assignee": target_uid},
            headers={"Content-Type": "application/json"},
            timeout=15,
        )
        r.raise_for_status()
        result = r.json()
        if result.get("code") == 200:
            return {"success": True, "new_assignee": assignee_name}
        return {"error": result.get("message", "unknown")}

    # ── 更新单个字段 ──────────────────────────────────────

    def update_property(self, identifier: int, key: str, value) -> dict:
        """更新缺陷的单个字段。value 格式与创建时一致（多选传数组，单选传 id 等）。"""
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}

        r = self.session.put(
            f"{BASE_URL}/api/agile/work-items/{work_item_id}/property",
            json={"key": key, "value": value},
            headers={"Content-Type": "application/json"},
            timeout=15,
        )
        r.raise_for_status()
        result = r.json()
        if result.get("code") == 200:
            return {"success": True, "identifier": f"L4-{identifier}", "field": key, "value": value}
        return {"error": result.get("message", "unknown")}

    # ── 下载附件 ──────────────────────────────────────

    def download_attachments(self, identifier: int, output_dir: str = ".") -> list[dict]:
        """下载缺陷评论中的所有附件。"""
        detail = self.get_detail(identifier)
        if "error" in detail:
            return [detail]

        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)

        downloaded = []
        for comment in detail.get("comments", []):
            for att in comment.get("attachments", []):
                token = att.get("token")
                title = att.get("title", "attachment")
                if not token:
                    downloaded.append({"title": title, "error": "no token"})
                    continue

                url = f"{BASE_URL}/atlas/file/download-url?action=download&token={token}"
                r = self.session.get(url, timeout=60)
                if r.status_code == 200 and "application/json" not in r.headers.get("content-type", ""):
                    filepath = out / title
                    filepath.write_bytes(r.content)
                    downloaded.append({"title": title, "size": len(r.content), "path": str(filepath)})
                else:
                    downloaded.append({"title": title, "error": f"HTTP {r.status_code}", "body": r.text[:200]})

        return downloaded

    def download_description_images(self, identifier: int, output_dir: str = ".") -> list[dict]:
        """下载缺陷描述里的内联图片（原图）。

        图片地址 /atlas/files/public/{id} 需要 token，由 /api/typhon/secret/file/public-image-token 签发，
        有效期约 3 小时。
        """
        detail = self.get_detail(identifier)
        if "error" in detail:
            return [detail]
        ids = list(dict.fromkeys(detail.get("description_image_ids", [])))  # 去重保序
        if not ids:
            return []

        r = self.session.get(f"{BASE_URL}/api/typhon/secret/file/public-image-token", timeout=15)
        data = r.json().get("data") if r.status_code == 200 else None
        token = data.get("value") if isinstance(data, dict) else data
        if not token:
            return [{"error": "获取 public-image-token 失败", "body": r.text[:200]}]

        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        ext_map = {"image/png": ".png", "image/jpeg": ".jpg", "image/gif": ".gif", "image/webp": ".webp"}
        results = []
        for n, fid in enumerate(ids, 1):
            resp = self.session.get(f"{BASE_URL}/atlas/files/public/{fid}/origin-url",
                                    params={"token": token}, timeout=60)
            ctype = resp.headers.get("content-type", "").split(";")[0]
            if resp.status_code != 200 or not ctype.startswith("image/"):
                results.append({"id": fid, "error": f"HTTP {resp.status_code}", "body": resp.text[:200]})
                continue
            path = out / f"L4-{identifier}-desc-{n}{ext_map.get(ctype, '')}"
            path.write_bytes(resp.content)
            results.append({"id": fid, "size": len(resp.content), "path": str(path)})
        return results


# ── 输出格式 ───────────────────────────────────────────

def print_table(items: list[dict], columns: list[tuple[str, str, int]]):
    """简易表格输出。columns: [(key, header, width), ...]"""
    # 表头
    header = " | ".join(h.ljust(w) for _, h, w in columns)
    sep = "-+-".join("-" * w for _, _, w in columns)
    print(header)
    print(sep)
    for item in items:
        row = " | ".join(truncate(str(item.get(k, "-")), w).ljust(w) for k, _, w in columns)
        print(row)


def print_defect_table(items: list[dict]):
    columns = [
        ("id", "编号", 10),
        ("severity", "级别", 4),
        ("module", "模块", 10),
        ("title", "标题", 50),
        ("event_time", "发生时间", 12),
        ("assignee", "负责人", 10),
        ("state", "状态", 10),
    ]
    print_table(items, columns)
    print(f"\n共 {len(items)} 条")


# ── CLI ────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="PingCode L4 缺陷管理 CLI")
    sub = parser.add_subparsers(dest="command", required=True)

    # query
    q = sub.add_parser("query", help="查询缺陷列表")
    q.add_argument("--days", type=int, default=2, help="最近几天 (默认 2)")
    q.add_argument("--severity", type=str, help="级别筛选 (A/B/C)")
    q.add_argument("--module", type=str, help="模块筛选 (中文名)")
    q.add_argument("--exclude-module", type=str, help="排除模块 (中文名)")
    q.add_argument("--assignee", type=str, help="负责人筛选 (模糊匹配)")
    q.add_argument("--by-event-time", action="store_true", help="按问题发生时间筛选 (默认按创建时间)")
    q.add_argument("--format", choices=["json", "table"], default="table", help="输出格式")

    # detail
    d = sub.add_parser("detail", help="获取缺陷详情")
    d.add_argument("identifier", type=int, help="缺陷编号 (如 11692)")

    # create
    cr = sub.add_parser("create", help="创建 L4 缺陷")
    cr.add_argument("--title", required=True, type=str, help="缺陷标题")
    cr.add_argument("--description", default="", type=str, help="描述（纯文本，自动转 HTML）")
    cr.add_argument("--severity", required=False, default=None, choices=["A", "B", "C", "a", "b", "c"], help="级别（可选）")
    cr.add_argument("--module", required=True, type=str, help="模块（如 PNC / 动态感知 / 静态感知 / 软件）")
    cr.add_argument("--assignee", required=False, default=None, type=str, help="负责人姓名（支持模糊匹配，可不填则为未分配）")
    cr.add_argument("--event-time", required=True, type=str, help="问题发生时间，支持 YYYY-MM-DD / YYYY-MM-DD HH:MM / YYYY-MM-DD HH:MM:SS")
    cr.add_argument("--vehicle", "--planned-vehicle", dest="vehicle", required=False, default=None, type=str, help="测试车辆/计划用车名称或 option id，例如 E2520(3381)（可选）")
    cr.add_argument("--replay-version", required=False, default=None, type=str, help="复现发布号（可选，24位hex ID）")
    cr.add_argument("--sw-version-dev", type=str, help="软件版本(L4开发自测) 文本")
    cr.add_argument("--sw-version-sim", type=str, help="软件版本(L4仿真验证) 文本")
    cr.add_argument("--sw-version-real", type=str, help="软件版本(L4实车验证) 文本")
    cr.add_argument("--road-type", type=str, help="道路类型名称或 option id，例如 城市道路")
    cr.add_argument("--route-type", "--test-location", dest="route_type", type=str, help="线路/测试地点名称或 option id，例如 京津塘高速")
    cr.add_argument("--function-module", type=str, help="功能模块（L4）名称或 option id，例如 主功能")
    cr.add_argument("--weather", action="append", help="天气环境标签名称或 option id，可重复传或用逗号分隔，例如 --weather 白天 --weather 晴天")
    cr.add_argument("--task-ownership", type=str, help="任务归属名称或 option id，例如 研发-单车 / 研发-编队 / 运营-编队")

    # comment
    c = sub.add_parser("comment", help="添加纯文本评论")
    c.add_argument("identifier", type=int, help="缺陷编号")
    c.add_argument("text", type=str, help="评论内容")

    # comment-media
    cm = sub.add_parser("comment-media", help="添加文字 + 图片/视频评论")
    cm.add_argument("identifier", type=int, help="缺陷编号")
    cm.add_argument("--text", type=str, default="", help="评论文字，可为空")
    cm.add_argument("--file", dest="files", action="append", required=True, help="媒体文件路径，可重复传多个 --file")

    # attach-media
    am = sub.add_parser("attach-media", help="在附件区上传图片/视频")
    am.add_argument("identifier", type=int, help="缺陷编号")
    am.add_argument("--file", dest="files", action="append", required=True, help="媒体文件路径，可重复传多个 --file")

    # assign
    a = sub.add_parser("assign", help="修改负责人")
    a.add_argument("identifier", type=int, help="缺陷编号")
    a.add_argument("assignee", type=str, help="新负责人姓名")

    # set-label
    sl = sub.add_parser("set-label", help="设置问题标签（pnc/功能/系统/NN/动态感知/静态感知/定位/软件）")
    sl.add_argument("identifier", type=int, help="缺陷编号")
    sl.add_argument("--category", required=True, choices=["pnc", "function", "system", "nn", "dynamic", "static", "location", "software"], help="标签类别")
    sl.add_argument("--values", required=True, nargs="+", help="标签名称列表（中文名称或 option id），如 --values 轻微画龙 画龙压线")

    # update-property
    up = sub.add_parser("update-property", help="更新缺陷单个字段")
    up.add_argument("identifier", type=int, help="缺陷编号")
    up.add_argument("--key", required=True, type=str, help="字段 key（如 pncwentiL4wentibiaoqian）")
    up.add_argument("--value", required=True, type=str, help="字段值（JSON 格式，如 [\"id1\",\"id2\"] 或 \"id1\"）")

    # download-attachments
    dl = sub.add_parser("download-attachments", help="下载评论附件")
    dl.add_argument("identifier", type=int, help="缺陷编号")
    dl.add_argument("--output", type=str, default=".", help="保存目录")

    # download-desc-images
    di = sub.add_parser("download-desc-images", help="下载描述里的内联图片")
    di.add_argument("identifier", type=int, help="缺陷编号")
    di.add_argument("--output", type=str, default=".", help="保存目录")

    # versions
    vs = sub.add_parser("versions", help="列出复现发布号（版本）列表")

    args = parser.parse_args()

    client = PingCodeClient()
    if not client.ensure_auth():
        print("❌ 无法登录 PingCode", file=sys.stderr)
        sys.exit(1)

    if args.command == "query":
        items = client.query_defects(
            days=args.days,
            severity=args.severity,
            module=args.module,
            exclude_module=args.exclude_module,
            assignee=args.assignee,
            time_field="event_time" if args.by_event_time else "created_at",
        )
        if args.format == "json":
            print(json.dumps(items, ensure_ascii=False, indent=2))
        else:
            print_defect_table(items)

    elif args.command == "detail":
        result = client.get_detail(args.identifier)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "create":
        result = client.create_defect(
            title=args.title,
            description=args.description,
            severity=args.severity,
            module=args.module,
            assignee=args.assignee,
            event_time=args.event_time,
            vehicle=args.vehicle,
            replay_version=args.replay_version,
            sw_version_dev=args.sw_version_dev,
            sw_version_sim=args.sw_version_sim,
            sw_version_real=args.sw_version_real,
            road_type=args.road_type,
            route_type=args.route_type,
            function_module=args.function_module,
            weather=args.weather,
            task_ownership=args.task_ownership,
        )
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "comment":
        result = client.add_comment(args.identifier, args.text)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "comment-media":
        result = client.add_comment_with_media(args.identifier, args.text, args.files)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "attach-media":
        result = client.attach_media(args.identifier, args.files)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "assign":
        result = client.assign(args.identifier, args.assignee)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "set-label":
        # 标签类别 → 字段 key 映射
        CATEGORY_KEY_MAP = {
            "pnc": "pncwentiL4wentibiaoqian",
            "function": "gongnengwentiL4wentibiaoqian",
            "system": "xitongwentiL4wentibiaoqian_1",
            "nn": "NNwentiL4",
            "dynamic": "dongtaiganzhi",
            "static": "jingtaiganzhiL4",
            "location": "dingweiwentiL4wentibiaoqian",
            "software": "ruanjianwentiL4wentibiaoqian",
        }
        field_key = CATEGORY_KEY_MAP[args.category]

        # 名称 → option id 映射（所有标签字段共用）
        LABEL_NAME_MAP = {
            "运行异常：coredump/帧率异常等": "688c66a4ccb145eb892f839a",
            "车道保持不居中": "68848f0dccb145eb892ee5a8",
            "车道保持压线": "68848f0dccb145eb892ee5a9",
            "跟车往一侧偏": "68848f0dccb145eb892ee5aa",
            "跟车压线": "68848f0dccb145eb892ee5ab",
            "轻微画龙": "68848f0dccb145eb892ee5ac",
            "画龙压线": "68848f0dccb145eb892ee5ad",
            "跨车道画龙": "68848f0dccb145eb892ee5ae",
            "转向过大/过急": "666babef7c77be3b4afaf968",
            "加速过大/过急": "666babef7c77be3b4afaf96e",
            "减速过大/过急": "68848f0dccb145eb892ee5af",
            "异常点刹": "666babef7c77be3b4afaf970",
            "异常急刹": "666babef7c77be3b4afaf971",
            "异常刹停": "68848f0dccb145eb892ee5b0",
            "刹停不起步": "68848f0dccb145eb892ee5b1",
            "漏刹": "68848f0dccb145eb892ee5b2",
            "制动不及时": "666babef7c77be3b4afaf973",
            "速度波动": "68848f0dccb145eb892ee5b3",
            "跟车距离近": "688c66a4ccb145eb892f839b",
            "跟车距离过近/碰撞风险": "688c66a4ccb145eb892f839c",
            "跟车距离远": "68848f0dccb145eb892ee5b4",
            "跟车距离波动": "68848f0dccb145eb892ee5b5",
            "跟停过近": "666babef7c77be3b4afaf96a",
            "跟停过远": "666babef7c77be3b4afaf96b",
            "跟起失败": "666babef7c77be3b4afaf96c",
            "起步过慢": "68848f0dccb145eb892ee5b6",
            "加速过慢": "68848f0dccb145eb892ee5b7",
            "跟停顿挫/不舒适": "68848f0dccb145eb892ee5b8",
            "起步顿挫/不舒适": "68848f0dccb145eb892ee5b9",
            "巡航顿挫/不舒适": "68848f0dccb145eb892ee5ba",
            "跟停二次起步": "666babef7c77be3b4afaf96d",
            "方向盘左右摆": "68848f0dccb145eb892ee5bb",
            "与障碍物横向位置近": "68848f0dccb145eb892ee5bc",
            "与障碍物横向位置过近/碰撞风险": "68848f0dccb145eb892ee5bd",
            "横向避让决策错误": "68848f0dccb145eb892ee5be",
            "变道决策错误": "666babef7c77be3b4afaf974",
            "进入错误车道": "666babef7c77be3b4afaf967",
            "变道失败": "666babef7c77be3b4afaf97a",
            "无效变道": "68848f0dccb145eb892ee5bf",
            "规划轨迹异常": "68848f0dccb145eb892ee5c0",
            "规划轨迹跳变": "666babef7c77be3b4afaf979",
            "纵向控制误差大": "68848f0dccb145eb892ee5c1",
            "横向控制误差大": "68848f0dccb145eb892ee5c2",
            "转向灯/双闪异常开启/关闭": "68848f0dccb145eb892ee5c3",
            "EPB拉起/释放异常": "68848f0dccb145eb892ee5c4",
            "模式切换错误": "68848f0dccb145eb892ee5c5",
            "RVIZ显示异常": "68848f0dccb145eb892ee5c6",
            "预测错误": "666babef7c77be3b4afaf964",
            "压线行驶": "666babef7c77be3b4afaf965",
            "制动过大/过急": "666babef7c77be3b4afaf96f",
            "漏制动": "666babef7c77be3b4afaf972",
            "nudge决策错误": "666babef7c77be3b4afaf975",
            "路径决策错误": "666babef7c77be3b4afaf976",
            "速度决策错误": "666babef7c77be3b4afaf977",
            "变道不平顺": "666babef7c77be3b4afaf97b",
            "变道等待时间短": "666babef7c77be3b4afaf97c",
            "轨迹跟踪误差大": "666babef7c77be3b4afaf97d",
            "制动响应不足": "6a02886983e3f82000eedd53",
            "制动响应超调": "6a02886983e3f82000eedd54",
            "软件运行异常": "666babef7c77be3b4afaf97e",
            "其他": "666fc7df7c77be3b4afb9237",
            "无": "666fc7c67c77be3b4afb9233",
            "功能状态机问题": "68847e11f3267b8ee0e9d5f1",
        }

        # 解析 values：支持中文名称或 option id
        label_ids = []
        for v in args.values:
            if v in LABEL_NAME_MAP:
                label_ids.append(LABEL_NAME_MAP[v])
            elif len(v) == 24 and all(c in '0123456789abcdef' for c in v):
                label_ids.append(v)  # looks like an option id
            else:
                # 尝试模糊匹配
                matches = [name for name in LABEL_NAME_MAP if v in name]
                if len(matches) == 1:
                    label_ids.append(LABEL_NAME_MAP[matches[0]])
                elif len(matches) > 1:
                    print(f"❌ '{v}' 模糊匹配到多个: {matches}，请更精确", file=sys.stderr)
                    sys.exit(1)
                else:
                    print(f"❌ 未知标签: '{v}'，可用标签: {list(LABEL_NAME_MAP.keys())}", file=sys.stderr)
                    sys.exit(1)

        result = client.update_property(args.identifier, field_key, label_ids)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "update-property":
        try:
            value = json.loads(args.value)
        except json.JSONDecodeError:
            value = args.value  # 纯文本 fallback
        result = client.update_property(args.identifier, args.key, value)
        print(json.dumps(result, ensure_ascii=False, indent=2))

    elif args.command == "download-attachments":
        results = client.download_attachments(args.identifier, args.output)
        print(json.dumps(results, ensure_ascii=False, indent=2))

    elif args.command == "download-desc-images":
        results = client.download_description_images(args.identifier, args.output)
        print(json.dumps(results, ensure_ascii=False, indent=2))

    elif args.command == "versions":
        results = client.list_versions()
        print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

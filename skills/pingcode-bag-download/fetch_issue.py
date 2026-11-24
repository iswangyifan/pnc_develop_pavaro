#!/usr/bin/env python3
"""
精简版 PingCode 问题详情获取脚本 — 仅供 pingcode-bag-download skill 使用。

用法:
  python3 fetch_issue.py 14599
  python3 fetch_issue.py L4-14599

返回 JSON（stdout，提示信息走 stderr），包含 title / description / comments / event_time /
qiepianhuju（数据地址字段，已解析出 pnc/alg/log 的下载直链）等。
"""

import html as html_lib
import json
import os
import re
import shutil
import sqlite3
import sys
import tempfile
from datetime import datetime, timedelta, timezone
from pathlib import Path

import requests

BASE_URL = "https://pingcode.deepway.com"
PINGCODE_DOMAIN = "pingcode.deepway.com"
PROJECT_ID = "64f5712f67d41786a5f31453"
VIEW_ID = "65353cf7f68adcfcbad03eef"
TZ = timezone(timedelta(hours=8))

SKILL_DIR = Path(__file__).resolve().parent
CREDENTIALS_FILE = SKILL_DIR / ".pingcode-credentials.json"  # {"username","password"}，也可用环境变量
if not CREDENTIALS_FILE.exists():  # share the account file with pingcode-skill under skills/
    CREDENTIALS_FILE = SKILL_DIR.parent / "pingcode-skill" / ".pingcode-credentials.json"
COOKIE_FILE = SKILL_DIR / ".pingcode-cookies.json"
CHROME_COOKIE_DB = Path.home() / ".config/google-chrome/Default/Cookies"

SEVERITY_MAP = {
    "64f683b1fad5914126144578": "A",
    "64f683b1fad5914126144579": "B",
    "64f683b1fad591412614457a": "C",
}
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
STATE_MAP = {
    "64e8440ec95d42be54a2abe4": "未解决",
    "64e8443470b6e9d3960e02bb": "非问题",
    "64e844b370b6e9d3960e02c1": "实车待验证",
    "64e84461c95d42be54a2abe8": "问题整改",
    "64e844a3548c9e5fb340d7a3": "仿真待验证",
}


def parse_time_from_title(title: str):
    year = datetime.now(TZ).year
    m = re.search(r'(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})\D', title)
    if not m:
        m = re.search(r'(\d{2})(\d{2})_(\d{2})(\d{2})(?:\D|$)', title)
    if not m:
        return None
    month, day, hour, minute = int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4))
    second = int(m.group(5)) if m.lastindex >= 5 else 0
    try:
        return datetime(year, month, day, hour, minute, second, tzinfo=TZ).timestamp()
    except ValueError:
        return None


def _to_datetime(ts) -> datetime:
    # 有的问题"发生时间"存的是毫秒（L4-36300），按秒解析会溢出
    return datetime.fromtimestamp(ts / 1000 if ts > 1e11 else ts, TZ)


def fmt_ts(ts) -> str:
    return _to_datetime(ts).strftime("%m/%d %H:%M")


def fmt_ts_bosdate(ts) -> str:
    """返回 YYYYMMDD_HHMMSS 格式。"""
    return _to_datetime(ts).strftime("%Y%m%d_%H%M%S")


class Client:
    def __init__(self):
        self.session = requests.Session()
        self.session.headers.update({
            "User-Agent": "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 Chrome/120.0.0.0",
            "Accept": "application/json, */*",
        })
        self._members = {}
        self._states = dict(STATE_MAP)
        self._page_count = 0

    def _set_cookies(self, cookies):
        for c in cookies:
            self.session.cookies.set(c["name"], c["value"], domain=c.get("domain", PINGCODE_DOMAIN))

    def _save_cookies(self):
        cookies = [{"name": c.name, "value": c.value, "domain": c.domain}
                   for c in self.session.cookies]
        COOKIE_FILE.write_text(json.dumps(cookies, ensure_ascii=False, indent=2))

    def _probe(self) -> bool:
        try:
            r = self.session.post(
                f"{BASE_URL}/api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content",
                json={"pageIndex": 1, "pageSize": 1},
                headers={"Content-Type": "application/json"},
                timeout=15,
            )
            if r.status_code != 200:
                return False
            d = r.json()
            return d.get("code") == 200 and bool(d.get("data"))
        except Exception:
            return False

    def _try_load(self, source_name: str, cookies) -> bool:
        if not cookies:
            return False
        self.session.cookies.clear()
        self._set_cookies(cookies)
        if self._probe():
            print(f"✅ 使用 {source_name} 登录成功", file=sys.stderr)
            self._save_cookies()
            return True
        return False

    def _cookies_from_password(self):
        """用账号密码登录：环境变量 PINGCODE_USERNAME/PINGCODE_PASSWORD，或 skill 目录下的凭据文件。"""
        user = os.environ.get("PINGCODE_USERNAME", "")
        pwd = os.environ.get("PINGCODE_PASSWORD", "")
        if not (user and pwd) and CREDENTIALS_FILE.exists():
            try:
                cred = json.loads(CREDENTIALS_FILE.read_text())
                user, pwd = cred.get("username", ""), cred.get("password", "")
            except Exception:
                return None
        if not (user and pwd):
            return None
        try:
            self.session.cookies.clear()
            self.session.get(f"{BASE_URL}/signin", timeout=15)
            r = self.session.post(f"{BASE_URL}/api/auth/signin",
                                  json={"identity": user, "password": pwd, "remember_me": True},
                                  headers={"Content-Type": "application/json"}, timeout=15)
            if r.status_code != 200:
                return None
            return [{"name": c.name, "value": c.value, "domain": c.domain} for c in self.session.cookies]
        except Exception:
            return None

    def _cookies_from_cache(self):
        if not COOKIE_FILE.exists():
            return None
        try:
            return json.loads(COOKIE_FILE.read_text())
        except Exception:
            return None

    def _cookies_from_chrome(self):
        """从本机 Chrome 浏览器解密提取 PingCode cookies (Linux v11/v2 schema)。"""
        if not CHROME_COOKIE_DB.exists():
            return None
        try:
            from cryptography.hazmat.primitives.kdf.pbkdf2 import PBKDF2HMAC
            from cryptography.hazmat.primitives import hashes
            from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
            from cryptography.hazmat.backends import default_backend
            import secretstorage
        except ImportError as e:
            print(f"⚠️  缺少依赖（pip install cryptography secretstorage）: {e}", file=sys.stderr)
            return None

        # 复制 SQLite 文件（Chrome 锁定时直接读会失败）
        tmp = tempfile.mktemp(suffix=".db")
        try:
            shutil.copy2(CHROME_COOKIE_DB, tmp)
            conn = sqlite3.connect(tmp)
            cur = conn.cursor()
            cur.execute("SELECT name, host_key, encrypted_value FROM cookies WHERE host_key LIKE ?",
                        (f"%{PINGCODE_DOMAIN}%",))
            rows = cur.fetchall()
            conn.close()
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

        if not rows:
            return None

        # 从 GNOME keyring 取 Chrome v2 密钥
        try:
            bus = secretstorage.dbus_init()
            coll = secretstorage.get_default_collection(bus)
            if coll.is_locked():
                coll.unlock()
            chrome_pw = None
            for item in coll.get_all_items():
                attrs = item.get_attributes()
                if isinstance(attrs, dict) and \
                   attrs.get("xdg:schema") == "chrome_libsecret_os_crypt_password_v2" and \
                   attrs.get("application") == "chrome":
                    chrome_pw = item.get_secret()
                    break
        except Exception as e:
            print(f"⚠️  无法访问 GNOME keyring: {e}", file=sys.stderr)
            return None

        if not chrome_pw:
            print("⚠️  Chrome 密钥未在 keyring 中找到", file=sys.stderr)
            return None

        kdf = PBKDF2HMAC(algorithm=hashes.SHA1(), length=16, salt=b"saltysalt",
                        iterations=1, backend=default_backend())
        key = kdf.derive(chrome_pw)
        iv = b" " * 16

        cookies = []
        for name, host, enc in rows:
            if not enc or len(enc) < 19:
                continue
            try:
                version = enc[:3]
                payload = enc[3:]
                cipher = Cipher(algorithms.AES(key), modes.CBC(iv), backend=default_backend())
                dec = cipher.decryptor().update(payload) + cipher.decryptor().finalize()
                pad = dec[-1]
                if not (1 <= pad <= 16):
                    continue
                # v10/v11 格式：前 32 字节是 host_key 的 SHA256，跳过
                offset = 32 if version in (b"v10", b"v11") else 0
                value = dec[offset:-pad].decode("utf-8")
                cookies.append({"name": name, "value": value, "domain": host})
            except Exception:
                continue
        return cookies if cookies else None

    def ensure_auth(self) -> bool:
        # 1. 缓存的 cookie 文件（最快）
        if self._try_load("缓存的 cookie", self._cookies_from_cache()):
            return True

        # 2. 账号密码登录
        if self._try_load("账号密码", self._cookies_from_password()):
            return True

        # 3. 从本机 Chrome 浏览器自动提取（Linux，可选，需已在 Chrome 中登录）
        print("🔍 尝试从 Chrome 浏览器提取 cookie...", file=sys.stderr)
        if self._try_load("Chrome 浏览器", self._cookies_from_chrome()):
            return True

        # 全部失败：给出清晰指引
        print("", file=sys.stderr)
        print("❌ 无法登录 PingCode。请按以下任一方式获取登录态：", file=sys.stderr)
        print("", file=sys.stderr)
        print("   方式 A（推荐）：设置环境变量 PINGCODE_USERNAME / PINGCODE_PASSWORD，", file=sys.stderr)
        print(f'           或创建 {CREDENTIALS_FILE}: {{"username":"...","password":"..."}}', file=sys.stderr)
        print("", file=sys.stderr)
        print("   方式 B：在 Chrome 中登录 https://pingcode.deepway.com 后重跑（Linux，需 cryptography/secretstorage）", file=sys.stderr)
        print("", file=sys.stderr)
        print(f"   方式 C：手动写入 cookie 文件 {COOKIE_FILE}", file=sys.stderr)
        print('           格式: [{"name":"s-...","value":"...","domain":"pingcode.deepway.com"}]', file=sys.stderr)
        print("", file=sys.stderr)
        return False

    def _fetch_page(self, page: int) -> dict:
        # 分页参数是 query 里的 pi（从 0 开始，第 0 页最新），body 里的 pageIndex/pageSize 会被忽略；
        # 每页固定约 1000 条，按编号从新到旧。2026-09-29 实测。
        r = self.session.post(
            f"{BASE_URL}/api/agile/projects/{PROJECT_ID}/defect/views/{VIEW_ID}/content",
            params={"pi": page},
            json={},
            headers={"Content-Type": "application/json"},
            timeout=30,
        )
        r.raise_for_status()
        return r.json()

    def _init(self) -> dict:
        d = self._fetch_page(0)["data"]
        refs = d["references"]
        self._members = {m["uid"]: m["display_name"] for m in refs.get("members", [])}
        states = refs.get("states", {})
        if isinstance(states, dict):
            for sid, obj in states.items():
                self._states[sid] = obj.get("name", sid) if isinstance(obj, dict) else str(obj)
        self._page_count = d["page_count"]
        return d

    def _find_work_item_id(self, identifier: int) -> str | None:
        """在视图里翻页找问题的 _id。先按编号估页号，再按每页编号区间往前后挪。"""
        first = self._init()
        pages = {0: first["value"]}
        ids0 = [x["identifier"] for x in first["value"]]
        if not ids0:
            return None
        per_page = max(1, len(ids0))
        page = min(self._page_count - 1, max(0, (max(ids0) - identifier) // per_page))
        seen = set()
        while 0 <= page < self._page_count and page not in seen:
            seen.add(page)
            items = pages.get(page)
            if items is None:
                items = self._fetch_page(page)["data"]["value"]
            for item in items:
                if item["identifier"] == identifier:
                    return item["_id"]
            ids = [x["identifier"] for x in items]
            if not ids:
                return None
            if identifier > max(ids):
                page -= 1
            elif identifier < min(ids):
                page += 1
            else:
                return None  # 落在本页区间里却没有：已删除或不在这个视图
        return None

    @staticmethod
    def _parse_qiepianshuju(html: str) -> dict:
        """解析"数据地址(L4)"字段（API 名 qiepianshuju）。

        字段值是 HTML，分 [ALG] [PNC] [CAN] [LOG] 段，每段一个 bos 路径 + "点击下载"签名直链，
        部分段还有"可视化"链接。现行 pavaro 格式（2026-09）：
            <p><b>[PNC]<br></b> bos:/adc-data-raw-prod/raw_data/pavaro-slice/l4/20260928/E2521_1927/
                slice_job_9094_..-L4-35989/bag/pnc_E2521_1927_pavaro_record_<START>_<END>/<同名>.ebag</p>
            <p>点击下载：<a href="https://adc-data-raw-prod.bj.bcebos.com/v1/...ebag?authorization=...">..</a></p>
            <p>可视化：<a href="https://traffic-viewer.deepway-inc.com/?ds=remote-file&ds.url=...">..</a></p>
        旧格式（x86_platoon）是 autodrive/tiaoshi/sc/.../*.db3 或 adc-data-raw-prod/.../*.zip，同样能解析。

        Returns:
            {
                "pnc": {"bos_path", "bag_name"(文件名去扩展名), "url"(下载直链), "viz"(可视化链接)} | None,
                "alg": 同上 | None,
                "log": 同上 | None,   # 车端日志 zip
                "raw_html": 原 HTML 字符串
            }
        """
        result = {"pnc": None, "alg": None, "log": None, "raw_html": html or ""}
        if not html:
            return result

        sections = re.split(r"\[(PNC|ALG|CAN|LOG)\]", html, flags=re.IGNORECASE)
        # sections 形如: ['<前缀>', 'ALG', '<ALG 段>', 'PNC', '<PNC 段>', ...]
        for i in range(1, len(sections) - 1, 2):
            kind = sections[i].lower()
            if kind not in result:
                continue
            body = sections[i + 1]
            path_match = re.search(r"(?:bos:/+)?([^\s<>\"']+?\.(?:ebag|db3|zip))(?=[\s<\"']|$)", body)
            url_match = re.search(r"点击下载[^<]*<a[^>]+href=\"([^\"]+)\"", body)
            viz_match = re.search(r"可视化[^<]*<a[^>]+href=\"([^\"]+)\"", body)
            if not path_match and not url_match:
                continue
            bos_path = path_match.group(1) if path_match else None
            filename = (bos_path or url_match.group(1).split("?", 1)[0]).rsplit("/", 1)[-1]
            result[kind] = {
                "bos_path": bos_path,
                "bag_name": filename.rsplit(".", 1)[0],
                "url": html_lib.unescape(url_match.group(1)) if url_match else None,
                "viz": html_lib.unescape(viz_match.group(1)) if viz_match else None,
            }
        return result

    @staticmethod
    def _html_to_text(html: str) -> tuple[str, list[str]]:
        """描述字段可能是纯文本也可能是 HTML，转成纯文本，顺带取出图片地址。"""
        if not html:
            return "", []
        images = re.findall(r"<img[^>]+src=\"([^\"]+)\"", html)
        text = re.sub(r"<br\s*/?>|</p>|</div>|</li>", "\n", html)
        text = html_lib.unescape(re.sub(r"<[^>]+>", "", text))
        text = "\n".join(line.strip() for line in text.splitlines() if line.strip())
        return text, images

    def get_detail(self, identifier: int) -> dict:
        # 全局搜索 /api/ladon/search 已下线（2026-09-29 实测 404），只能在视图里翻页找。
        work_item_id = self._find_work_item_id(identifier)
        if not work_item_id:
            return {"error": f"未找到 L4-{identifier}"}

        r = self.session.get(f"{BASE_URL}/api/agile/work-items/{work_item_id}", timeout=15)
        r.raise_for_status()
        data = r.json()["data"]
        item = data["value"]

        for m in data["references"].get("members", []):
            self._members[m["uid"]] = m["display_name"]

        props = item.get("properties", {})

        # 提取事件时间
        event_ts = None
        wt = props.get("wentifashengshijian")
        if wt and wt.get("date"):
            event_ts = wt["date"]
        else:
            event_ts = parse_time_from_title(item["title"])

        # 提取切片数据（qiepianshuju）字段：HTML 格式，含 [PNC]/[ALG] 各一条带签名的 BOS 链接
        qiepianhuju = self._parse_qiepianshuju(props.get("qiepianshuju", ""))
        description, description_images = self._html_to_text(item.get("description") or "")

        # 解析评论（保留标题和附件信息，供参考）
        # ⚠️ 已删除评论 content 是 None；c.get("content", []) 在 key 存在但值为 None 时
        #    不会用默认值（仅 key 不存在才用），list comprehension 直接对 None 迭代会抛
        #    'NoneType' object is not iterable。改用 `(c.get("content") or [])` 兜底。
        #    同时 block/children 也做 None 防御 + dict 类型检查，应对 content 形态变化。
        #    2026-06-16 L4-18799 案例确立。
        comments = []
        for c in item.get("comments", []):
            text = "".join(
                child.get("text", "")
                for block in (c.get("content") or [])
                if isinstance(block, dict)
                for child in (block.get("children") or [])
                if isinstance(child, dict)
            ).strip()
            attachments = [
                {"id": a["_id"], "title": a.get("title", ""), "size": a.get("addition", {}).get("size"), "token": a.get("token")}
                for a in c.get("attachments", [])
            ]
            comments.append({
                "creator": self._members.get(c.get("created_by", ""), c.get("created_by", "")),
                "created_at": fmt_ts(c["created_at"]) if c.get("created_at") else "-",
                "text": text,
                "attachments": attachments,
            })

        return {
            "id": f"L4-{identifier}",
            "_id": work_item_id,
            "title": item["title"],
            "severity": SEVERITY_MAP.get(props.get("bugjibie"), "-"),
            "module": MODULE_MAP.get(props.get("L4mokuai"), "-"),
            "assignee": self._members.get(item.get("assignee", ""), item.get("assignee", "") or "未分配"),
            "state": self._states.get(item.get("state_id", ""), item.get("state_id", "")),
            "event_time": fmt_ts(event_ts) if event_ts else None,
            "event_time_bos": fmt_ts_bosdate(event_ts) if event_ts else None,
            "created_by": self._members.get(item.get("created_by", ""), ""),
            "description": description,
            "description_image_ids": description_images,
            "comments": comments,
            "qiepianhuju": qiepianhuju,
        }


def main():
    if len(sys.argv) < 2:
        print("用法: python3 fetch_issue.py <issue_id>", file=sys.stderr)
        print("示例: python3 fetch_issue.py 14599", file=sys.stderr)
        print("      python3 fetch_issue.py L4-14599", file=sys.stderr)
        sys.exit(1)

    raw = sys.argv[1].strip()
    m = re.fullmatch(r"(?:L4-)?(\d+)", raw, re.IGNORECASE)
    if not m:
        print(f"❌ 无法解析问题 ID: {raw}", file=sys.stderr)
        sys.exit(1)
    identifier = int(m.group(1))

    client = Client()
    if not client.ensure_auth():
        print("❌ 无法登录 PingCode", file=sys.stderr)
        sys.exit(1)

    result = client.get_detail(identifier)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

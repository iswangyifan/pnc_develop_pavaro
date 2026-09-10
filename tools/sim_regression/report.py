"""把 runner.py 的 JSON 结果转成报告。

    python3 report.py /tmp/RPT.json                  # Markdown，贴单子用
    python3 report.py /tmp/RPT.json --html out.html  # 自带样式的单文件，能直接发人

手写的分析用 --notes（拼在指标明细之前）和 --appendix（拼在末尾）塞进去，都是 HTML 片段。
"""

import argparse
import html
import json
import os
import time

from cases import load_all

HERE = os.path.dirname(os.path.abspath(__file__))

# 用例模块 → 报告里的分组名，顺序就是报告里的顺序
GROUPS = [("platoon", "编队基础"), ("interaction", "交互"),
          ("obstacle", "障碍物"), ("lanechange", "变道与弯道"),
          ("intersection", "路口低速转弯")]

# 指标明细的列：字段、表头、单位
COLUMNS = [("v_mean", "均速", "m/s"), ("decel_max", "峰值减速", "m/s²"),
           ("jerk_abs_p95", "jerk p95", "m/s³"), ("lat_offset_max", "横向让出", "m"),
           ("lane_change_count", "越线", "次"), ("min_clearance", "最小净距", "m"),
           ("estop_frames", "ESTOP", "帧"), ("mcto_ms_p95", "MCTO p95", "ms"),
           ("admm_iter_p95", "ADMM p95", "轮"), ("admm_maxiter_ratio", "触顶率", "")]

BADGE = {"PASS": "✅", "FAIL": "❌", "XFAIL": "⚠️", "XPASS": "🎉",
         "INVALID": "◻️", "ERROR": "💥"}


def num(x):
    """给人看的数：inf 和缺失都写成破折号，其余保留两位有效小数。"""
    if x is None or x == float("inf"):
        return "—"
    if isinstance(x, float):
        return "%.0f" % x if abs(x) >= 100 else ("%.2f" % x).rstrip("0").rstrip(".")
    return str(x)


def grouped(rows, reg):
    """按用例模块分组，组内保持定义顺序。"""
    order = {name: i for i, name in enumerate(reg)}
    by_name = {r["case"]: r for r in rows}
    out = []
    for mod, label in GROUPS:
        got = [by_name[n] for n in reg
               if n in by_name and reg[n].fn.__module__.endswith(mod)]
        if got:
            out.append((label, sorted(got, key=lambda r: order[r["case"]])))
    rest = [r for r in rows
            if not any(r in g for _, g in out)]
    if rest:
        out.append(("其他", rest))
    return out


def tally(rows):
    t = {}
    for r in rows:
        t[r["status"]] = t.get(r["status"], 0) + 1
    return t


# ---------------- Markdown ----------------

def markdown(rows, reg):
    t = tally(rows)
    out = ["# 编队规划控制 仿真回归测试报告", "",
           "用例 %d 条，%s。" % (len(rows), "，".join(
               "%s %d" % (k, v) for k, v in sorted(t.items()))), "",
           "## 结果总览", "",
           "| 用例 | 档 | 场景 | 结果 | 耗时 s | 未通过项 |", "|---|---|---|---|---|---|"]
    for label, group in grouped(rows, reg):
        out.append("| **%s** | | | | | |" % label)
        for r in group:
            c = reg[r["case"]]
            bad = "；".join("%s(%s)" % (f[0], f[3]) for f in r["failed"]) or "-"
            out.append("| %s | %s | %s | %s %s | %.0f | %s |" % (
                r["case"], c.tier, c.scenario,
                BADGE.get(r["status"], ""), r["status"], r["wall_s"], bad))

    out += ["", "## 指标明细", "",
            "| 用例 | " + " | ".join(h for _, h, _ in COLUMNS) + " |",
            "|---" * (len(COLUMNS) + 1) + "|"]
    for _, group in grouped(rows, reg):
        for r in group:
            out.append("| %s | %s |" % (r["case"], " | ".join(
                num(r["summary"].get(k)) for k, _, _ in COLUMNS)))

    known = [r for r in rows if reg[r["case"]].known_issue]
    if known:
        out += ["", "## 已知问题", ""]
        for r in known:
            out.append("- **%s**（%s）：%s" % (
                r["case"], r["status"], reg[r["case"]].known_issue))
    return "\n".join(out) + "\n"


# ---------------- 单文件 HTML ----------------

def _tiles(rows):
    t = tally(rows)
    n = len(rows)
    ok = t.get("PASS", 0) + t.get("XPASS", 0)
    bad = t.get("FAIL", 0) + t.get("ERROR", 0)
    collide = sum(1 for r in rows if r["summary"].get("hard_penetration_max", 0) > 0)
    rejected = sum(r["summary"].get("solver_rejected", 0) for r in rows)
    cells = [
        ("ok" if not bad else "", "通过", ok, "占 %d 条的 %d%%" % (n, round(100.0 * ok / max(1, n)))),
        ("wn" if t.get("XFAIL") else "", "已知问题", t.get("XFAIL", 0), "XFAIL，阈值按应有标准定"),
        ("", "失败 / 错误", bad, "INVALID %d" % t.get("INVALID", 0)),
        ("", "碰撞", collide, "按硬穿透 &gt; 0 计"),
        ("", "求解器拒绝", rejected, "boxed-in %d" % sum(
            r["summary"].get("solver_boxed_in", 0) for r in rows)),
    ]
    return "\n".join(
        '<div class="tile %s"><p class="k">%s</p><p class="v">%s</p>'
        '<p class="n">%s</p></div>' % (cls, k, v, note) for cls, k, v, note in cells)


def _overview(rows, reg):
    out = []
    for label, group in grouped(rows, reg):
        out.append('<tr class="grp"><th colspan="5">%s</th></tr>' % html.escape(label))
        for r in group:
            c = reg[r["case"]]
            st = r["status"]
            bad = "；".join("%s %s" % (f[0], f[3]) for f in r["failed"]) or "—"
            out.append(
                '<tr class="s-%s"><td class="mono">%s</td><td>%s</td>'
                '<td><span class="tier t%s">%s</span></td>'
                '<td><span class="pill p-%s">%s</span></td>'
                '<td class="note">%s</td></tr>'
                % (st.lower(), html.escape(r["case"]), html.escape(c.desc),
                   c.tier[-1], c.tier, st.lower(), st, html.escape(bad)))
    return "\n".join(out)


def _metrics(rows, reg):
    head = ('<tr><th>用例</th>' + "".join(
        '<th class="n">%s<span class="u">%s</span></th>' % (h, u)
        for _, h, u in COLUMNS) + '</tr>')
    out = []
    for label, group in grouped(rows, reg):
        out.append('<tr class="grp"><th colspan="%d">%s</th></tr>'
                   % (len(COLUMNS) + 1, html.escape(label)))
        for r in group:
            tds = "".join('<td class="n">%s</td>' % num(r["summary"].get(k))
                          for k, _, _ in COLUMNS)
            out.append('<tr class="s-%s"><td class="mono">%s</td>%s</tr>'
                       % (r["status"].lower(), html.escape(r["case"]), tds))
    return head, "\n".join(out)


def _known(rows, reg):
    known = [r for r in rows if reg[r["case"]].known_issue]
    if not known:
        return ""
    items = "\n".join(
        '<li><code>%s</code>（%s）：%s</li>'
        % (html.escape(r["case"]), r["status"],
           html.escape(reg[r["case"]].known_issue)) for r in known)
    return ('<section><h2>已知问题</h2><p class="lede">这些用例的阈值按'
            '"应该是多少"写，不按实测写，所以会一直亮着，直到行为真的收敛。</p>'
            '<div class="find warn"><ul>%s</ul></div></section>' % items)


def html_report(rows, reg, label, notes="", appendix=""):
    css = open(os.path.join(HERE, "report.css"), encoding="utf-8").read()
    t = tally(rows)
    mins = sum(r["wall_s"] for r in rows) / 60.0
    scenes = {}
    for r in rows:
        s = reg[r["case"]].scenario
        scenes[s] = scenes.get(s, 0) + 1
    head, body = _metrics(rows, reg)
    return """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pavaro 编队回归测试</title>
<style>
%s
</style>
</head>
<body>
<header class="masthead"><div class="wrap">
  <div class="mh-title">
    <p class="eyebrow">场景仿真回归 · %s</p>
    <h1>Pavaro 编队回归测试</h1>
    <p class="sub">卡车编队规划控制在程序化道路上的全工况回归。</p>
  </div>
  <dl class="runid">
    <dt>构建</dt><dd>%s</dd>
    <dt>用例</dt><dd>%d</dd>
    <dt>用时</dt><dd>%.0f min</dd>
  </dl>
</div></header>
<div class="wrap">
<div class="tiles">
%s
</div>
<section>
  <h2>结果总览</h2>
  <p class="lede">按用例模块分组。P0 是每次改完都要跑的核心档，每条对应一类出过问题的失效模式或一条没被覆盖过的分支。</p>
  <div class="scroll"><table>
    <thead><tr><th>用例</th><th>测什么</th><th>档</th><th>结果</th><th>未通过项</th></tr></thead>
    <tbody>
%s
    </tbody>
  </table></div>
</section>
%s
<section>
  <h2>指标明细</h2>
  <p class="lede">横向让出相对测量窗口起点所在车道的中心线量，越线继续累加；有意变道的用例读数就是整条车道宽。最小净距为 OBB 保守间距，"—" 表示该轮没有非领航车目标。</p>
  <div class="scroll"><table>
    <thead>
%s
    </thead>
    <tbody>
%s
    </tbody>
  </table></div>
</section>
%s
%s
<footer>%d 用例 · %.0f min · %s · %s</footer>
</div>
</body>
</html>
""" % (css, time.strftime("%Y-%m-%d"), html.escape(label), len(rows), mins,
       _tiles(rows), _overview(rows, reg), notes, head, body, _known(rows, reg),
       appendix, len(rows), mins, html.escape(label),
       "、".join("%s ×%d" % (k, v) for k, v in sorted(
           scenes.items(), key=lambda kv: -kv[1])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("result", help="runner.py --out 生成的 JSON")
    ap.add_argument("--html", metavar="FILE", help="输出自带样式的单文件 HTML")
    ap.add_argument("--notes", metavar="FILE", help="插在指标明细之前的 HTML 片段")
    ap.add_argument("--appendix", metavar="FILE", help="插在报告末尾的 HTML 片段")
    ap.add_argument("--label", default="x86 Debug", help="构建标识")
    args = ap.parse_args()

    rows = json.load(open(args.result, encoding="utf-8"))
    reg = load_all()
    rows = [r for r in rows if r["case"] in reg]
    if args.html:
        def frag(path):
            return open(path, encoding="utf-8").read() if path else ""
        open(args.html, "w", encoding="utf-8").write(
            html_report(rows, reg, args.label, frag(args.notes),
                        frag(args.appendix)))
        print("已生成 %s" % args.html)
    else:
        print(markdown(rows, reg), end="")


if __name__ == "__main__":
    main()

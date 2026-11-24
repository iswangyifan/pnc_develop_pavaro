#!/usr/bin/env python3
"""比较两次回归（基线 vs 新版本），出本地 HTML 报告。

用法：tools/compare.py <基线 tag> <新 tag> [输出 html，默认 results/<基线>_vs_<新>.html]
判"变差"的门槛按开环回放的帧时序噪声定，单次差异小于门槛的不标。
"""
import html
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib_paths import CASES, RESULTS  # noqa: E402

# 指标, 名称, 变差判据(a, b) -> bool
RULES = [
    ('estop', '急停帧', lambda a, b: b - a >= 1),
    ('reuse', '复用帧', lambda a, b: b - a >= 2),
    ('allfail', '候选全失败', lambda a, b: b - a >= 2),
    ('novalid', '评估无可用', lambda a, b: b - a >= 1),
    ('nofuture', 'EUDM 无未来', lambda a, b: b - a >= 2),
    ('rejected', 'REJECTED', lambda a, b: b - a >= 5),
    ('switches', '候选切换', lambda a, b: b - a >= 3),
    ('jump10', '帧间跳@10m', lambda a, b: b - a > 0.3 and b > 1.3 * a),
    ('jump20', '帧间跳@20m', lambda a, b: b - a > 0.3 and b > 1.3 * a),
    ('jump40', '帧间跳@40m', lambda a, b: b - a > 0.5 and b > 1.3 * a),
    ('a1min', '1s 内最大减速', lambda a, b: b < a - 0.5),
]
BETTER = {k: (lambda a, b, f=f: f(b, a)) for k, _, f in RULES}


def main():
    base, new = sys.argv[1], sys.argv[2]
    out = sys.argv[3] if len(sys.argv) > 3 else os.path.join(RESULTS, '%s_vs_%s.html' % (base, new))
    lib = json.load(open(CASES))
    A = json.load(open(os.path.join(RESULTS, base, 'metrics.json')))
    B = json.load(open(os.path.join(RESULTS, new, 'metrics.json')))
    meta = {}
    for t in (base, new):
        p = os.path.join(RESULTS, t, 'meta.json')
        meta[t] = json.load(open(p)) if os.path.exists(p) else {}
    rows, worse_n, better_n = [], 0, 0
    for c in lib['cases']:
        if c['id'] not in A or c['id'] not in B:
            continue
        a, b = A[c['id']], B[c['id']]
        worse = [n for k, n, f in RULES if f(a.get(k, 0) or 0, b.get(k, 0) or 0)]
        better = [n for k, n, f in RULES if BETTER[k](a.get(k, 0) or 0, b.get(k, 0) or 0)]
        bad_run = b.get('status') != 'ok' or b.get('frames', 0) == 0
        if bad_run:
            worse.append('回放未到问题时刻(%s)' % b.get('status'))
        worse_n += bool(worse)
        better_n += bool(better) and not worse
        rows.append((c, a, b, worse, better))
    rows.sort(key=lambda r: (not r[3], not r[4], r[0]['cat']))
    cells = []
    for c, a, b, worse, better in rows:
        cls = 'worse' if worse else ('better' if better else '')
        vals = ''.join('<td>%s → %s</td>' % (a.get(k, '-'), b.get(k, '-')) for k, _, _ in RULES)
        cells.append('<tr class="%s"><td><b>%s</b><br><span class="dim">%s · %s</span></td><td>%s</td>%s<td>%s</td></tr>' % (
            cls, html.escape(c['id']), html.escape(c['cat_name']), html.escape(c['t']), html.escape(c['symptom']), vals,
            html.escape('；'.join(worse) or ('改善：' + '、'.join(better) if better else ''))))
    head = ''.join('<th>%s</th>' % n for _, n, _ in RULES)
    page = '''<!doctype html><html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>回归对比 %s vs %s</title><style>
:root{--bg:#fff;--fg:#1d1d1f;--dim:#6e6e73;--line:#e5e5ea;--bad:#fde8e8;--good:#e7f6ec}
@media (prefers-color-scheme:dark){:root{--bg:#1c1c1e;--fg:#f2f2f7;--dim:#98989d;--line:#38383a;--bad:#4a1f1f;--good:#1f3a28}}
body{background:var(--bg);color:var(--fg);font:14px/1.5 -apple-system,"PingFang SC","Noto Sans CJK SC",sans-serif;margin:0;padding:16px}
table{border-collapse:collapse;width:100%%;font-size:12.5px}th,td{border-bottom:1px solid var(--line);padding:6px 8px;text-align:left;vertical-align:top}
th{position:sticky;top:0;background:var(--bg)}tr.worse{background:var(--bad)}tr.better{background:var(--good)}.dim{color:var(--dim)}
.wrap{overflow-x:auto}</style></head><body>
<h2>场景库回归对比</h2>
<p>基线 <b>%s</b>：%s<br>新版本 <b>%s</b>：%s %s</p>
<p>共 %d 个用例；<b>变差 %d</b>，改善 %d。指标统计窗口为问题时刻前 8 s 到后 3 s，司机接管落在窗口里的截到接管时刻（之后车跟着司机走，回放的规划不算数）。开环回放同一代码跑两次也会有个别帧不同，单个用例的小幅变化先重跑一次确认。</p>
<div class="wrap"><table><tr><th>用例</th><th>现象</th>%s<th>结论</th></tr>%s</table></div></body></html>''' % (
        html.escape(base), html.escape(new), html.escape(base), html.escape(meta[base].get('head', '')),
        html.escape(new), html.escape(meta[new].get('head', '')),
        '（有未提交改动）' if meta[new].get('dirty') else '', len(rows), worse_n, better_n, head, ''.join(cells))
    open(out, 'w').write(page)
    print('%s：%d 个用例，变差 %d，改善 %d' % (out, len(rows), worse_n, better_n))


if __name__ == '__main__':
    main()

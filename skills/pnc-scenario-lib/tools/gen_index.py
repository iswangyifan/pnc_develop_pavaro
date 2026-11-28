#!/usr/bin/env python3
"""由 cases/ 下的用例生成场景库目录页 index.html。加或改了用例后重跑一次。"""
import collections
import html
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib_paths import WORK, load_cases, load_categories  # noqa: E402
E = html.escape


def main():
    cases, cats = load_cases(), load_categories()
    by_cat = collections.OrderedDict((k, []) for k in cats)
    for c in cases:
        by_cat[c['cat']].append(c)
    owners = collections.Counter(c['owner'] for c in cases)
    nav = ''.join('<a href="#%s">%s <b>%d</b></a>' % (k, E(v), len(by_cat[k])) for k, v in cats.items())
    secs = []
    for k, lst in by_cat.items():
        rows = []
        for c in lst:
            others = [i for i in c['issues'][1:]]
            cmd = 'bash logsim_web.sh -b %s -s %d -p --no-nginx' % (c['bag'], c['s']) if c['run'] else '仅查 bag，不需仿真'
            rows.append('''<tr data-k="{search}"><td class="id"><b>{id}</b>{others}<div class="dim">{veh}<br>{date} {t}（bag {rel}s）</div></td>
<td>{sym}<div class="tags">{tags}</div><div class="dim ttl">{title}</div></td><td>{cause}</td><td>{owner}</td><td>{fix}</td>
<td>{check}</td><td><code>{cmd}</code></td></tr>'''.format(
                search=E((c['id'] + ' ' + ' '.join(c['issues']) + c['symptom'] + c['cause'] + c['owner'] + ' '.join(c['tags'])
                          + (c['vehicle'] or '') + (c['fix'] or '')).lower()),
                id=E(c['id']), others=('<div class="dim">' + E(' '.join(others)) + '</div>') if others else '',
                veh=E(c['vehicle'] or ''), date=E((c['bag_start'] or '')[:10]), t=E(c['t'][:8]), rel=c['t_rel'] if c['t_rel'] is not None else '?',
                sym=E(c['symptom']), tags=''.join('<span>%s</span>' % E(t) for t in c['tags']), title=E(c['title']),
                cause=E(c['cause']), owner=E(c['owner']), fix=E(c['fix'] or '—'), check=E(c['check']), cmd=E(cmd)))
        secs.append('<h2 id="%s">%s <span class="dim">%d</span></h2><div class="wrap"><table><tr><th>问题号</th><th>现象</th>'
                    '<th>根因</th><th>归属</th><th>修复</th><th>回归看什么</th><th>仿真命令</th></tr>%s</table></div>'
                    % (k, E(cats[k]), len(lst), ''.join(rows)))
    page = '''<!doctype html><html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Planning 实车问题场景库</title><style>
:root{--bg:#fff;--fg:#1d1d1f;--dim:#6e6e73;--line:#e5e5ea;--chip:#eef2f7;--accent:#0a64d6}
@media (prefers-color-scheme:dark){:root{--bg:#1c1c1e;--fg:#f2f2f7;--dim:#98989d;--line:#38383a;--chip:#2c2c2e;--accent:#4c9bff}}
body{background:var(--bg);color:var(--fg);font:14px/1.55 -apple-system,"PingFang SC","Noto Sans CJK SC",sans-serif;margin:0;padding:16px;max-width:1500px}
h1{font-size:22px;margin:4px 0}h2{font-size:17px;margin:28px 0 8px}.dim{color:var(--dim);font-size:12px}
nav{display:flex;flex-wrap:wrap;gap:8px;margin:12px 0}nav a{color:var(--accent);text-decoration:none;background:var(--chip);padding:3px 10px;border-radius:12px}
input{width:100%;max-width:420px;padding:7px 10px;border:1px solid var(--line);border-radius:8px;background:var(--bg);color:var(--fg);font-size:14px}
.wrap{overflow-x:auto}table{border-collapse:collapse;width:100%;font-size:13px}
th,td{border-bottom:1px solid var(--line);padding:7px 8px;text-align:left;vertical-align:top}th{white-space:nowrap}
td.id{white-space:nowrap}code{font-size:11.5px;word-break:break-all}.ttl{margin-top:4px}
.tags span{display:inline-block;background:var(--chip);border-radius:9px;padding:0 7px;margin:3px 4px 0 0;font-size:11.5px}
</style></head><body>
<h1>Planning 实车问题场景库</h1>
<div class="dim">共 {n} 个用例，{nrun} 个可仿真回归 · 生成于 {upd} · 归属：{own}</div>
<nav>{nav}</nav>
<input id="q" placeholder="搜索：问题号 / 车号 / 现象 / 标签 / 归属 / commit">
<p class="dim">回归：<code>skills/pnc-scenario-lib/tools/run.py base --all</code> 跑基线，改完代码编译后 <code>tools/run.py new --all</code>，再 <code>tools/compare.py base new</code> 出对比报告。详见 skills/pnc-scenario-lib/SKILL.md。</p>
{secs}
<script>
document.getElementById('q').addEventListener('input',e=>{{const q=e.target.value.trim().toLowerCase();
document.querySelectorAll('tr[data-k]').forEach(r=>{{r.style.display=!q||r.dataset.k.includes(q)?'':'none'}})}});
</script></body></html>'''
    page = page.replace('{{', '{').replace('}}', '}')
    for k, v in dict(n=len(cases), nrun=sum(c['run'] for c in cases), upd=E(time.strftime('%Y-%m-%d')),
                     own=E('，'.join('%s %d' % kv for kv in owners.most_common())), nav=nav, secs=''.join(secs)).items():
        page = page.replace('{%s}' % k, str(v))
    os.makedirs(WORK, exist_ok=True)
    open(os.path.join(WORK, 'index.html'), 'w').write(page)
    print('index.html：%d 个用例' % len(cases))


if __name__ == '__main__':
    main()

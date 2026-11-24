#!/usr/bin/env python3
"""PingCode 问题流转到"仿真待验证"：填原因/方案 → 问题整改 → 版本与标签 → 解决结果 → 仿真待验证。每步读回确认。

用法：
  pc_closeout.py show <号>              当前状态、各字段现值、计划合入版本候选
  pc_closeout.py options <字段key>      列字段全部选项；pnc 列出新问题标签的全部末级路径
  pc_closeout.py run <号> --cause 原因 --solution 方案 --plan V2.15.1-26W42-RD-20261015 \\
      --tags 决策/起停决策问题/收费站停走错误[;另一条路径] --ver-dev 2.14.1 --ver-fix 2.15.1 \\
      [--result 长期方案修复] [--dry-run]
选项一律按名字精确匹配，任何一个对不上就在写入前退出。方案不以 4 位日期开头时自动加今天的 MMDD，。
标签只填 pnc(新-L4问题标签)（2026-11-13 起），路径要写到末级（2 级或 3 级），旧的 PNC(L4问题标签)、PNC大类标签不再填。
"""
import argparse
import datetime
import html
import importlib.util
import re
import sys

from pnc_env import PINGCODE_API

spec = importlib.util.spec_from_file_location('pc', PINGCODE_API)
pc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pc)

S_FIX = '64e84461c95d42be54a2abe8'   # 问题整改
S_SIM = '64e844a3548c9e5fb340d7a3'   # 仿真待验证
F = [  # (key, 名称)，按填写顺序
    ('wentiyuanyin', '问题原因'), ('jiejuebanfa', '解决方案(L4)'),
    ('jihuaherubanben_1', '计划合入版本'), ('pnc', 'pnc(新-L4问题标签)'),
    ('ruanjianbanbenL4kaifa', '软件版本(L4开发自测)'),
    ('ruanjianbanbenL4fangzhen', '软件版本(L4仿真验证)'), ('ruanjianbanbenL4shicheyanzheng', '软件版本(L4实车验证)'),
    ('jiejuejieguoL4', '解决结果'),
]
CASCADE = {'pnc'}  # 级联多选字段，值是末级选项 id 列表


class Closeout:
    def __init__(self):
        self.c = pc.PingCodeClient()
        if not self.c.ensure_auth():
            sys.exit('PingCode 登录失败')
        # 视图分页一次运行内不变，缓存起来；查号原来每次都要翻两页（约 5 s）
        fetch, pages = self.c._fetch_view_page, {}
        self.c._fetch_view_page = lambda n: pages[n] if n in pages else pages.setdefault(n, fetch(n))
        self.wids = {}
        self._trees = {}
        props = self.c._fetch_view_page(1)['data']['references']['properties']
        self.props = {p['key']: p for p in (props.values() if isinstance(props, dict) else props)}

    def opts(self, key):
        if key in CASCADE:
            return {self.tag_path(key, i): i for i in self.tag_leaves(key)}
        return {(o.get('text') or o.get('name')): o['_id'] for o in self.props[key].get('options') or []}

    def tag_tree(self, key):
        # 级联字段视图里只带用到的选项，完整的树要单独取
        if key not in self._trees:
            r = self.c.session.get('%s/api/agile/work-item/properties/%s/data-source-items?is_all=1'
                                   % (pc.BASE_URL, key), timeout=20).json()
            self._trees[key] = {o['_id']: o for o in r['data']['value']}
        return self._trees[key]

    def tag_path(self, key, oid):
        t = self.tag_tree(key)
        o = t.get(oid)
        if not o:
            return oid
        return '/'.join([t[p]['text'] for p in o.get('parent_ids') or [] if p in t] + [o['text']])

    def tag_leaves(self, key):
        t = self.tag_tree(key)
        parents = {o.get('parent_id') for o in t.values()}
        return [i for i in t if i not in parents]

    def tag_id(self, key, path):
        leaves = {self.tag_path(key, i): i for i in self.tag_leaves(key)}
        path = '/'.join(x.strip() for x in path.strip().split('/'))
        if path in leaves:
            return leaves[path]
        under = [p for p in leaves if p.startswith(path + '/')]
        if under:
            sys.exit('标签 "%s" 没填到末级，可选：\n  %s' % (path, '\n  '.join(under)))
        sys.exit('没有标签 "%s"，用 options %s 查全部路径' % (path, key))

    def oid(self, key, name):
        m = self.opts(key).get(name)
        if not m:
            sys.exit('%s 没有选项 "%s"，可选：%s' % (key, name, ' / '.join(self.opts(key))))
        return m

    def wid(self, ident):
        if ident not in self.wids:
            self.wids[ident] = self.c._find_work_item_id(ident)
            if not self.wids[ident]:
                sys.exit('找不到 L4-%d' % ident)
        return self.wids[ident]

    def item(self, ident):
        wid = self.wid(ident)
        d = self.c.session.get('%s/api/agile/work-items/%s' % (pc.BASE_URL, wid), timeout=15).json()['data']
        return wid, d['value'], d['references']['states'][0]['name']

    def show_value(self, key, v):
        if v in (None, '', []):
            return '（空）'
        if key in CASCADE:
            vs = v if isinstance(v, list) else [v]
            return '、'.join(self.tag_path(key, x) for x in vs)
        names = {i: n for n, i in self.opts(key).items()}
        if isinstance(v, list):
            return '、'.join(names.get(x, x) for x in v)
        if v in names:
            return names[v]
        return re.sub(r'<[^>]+>', ' ', str(v)).strip()

    def write(self, ident, key, value):
        r = self.c.session.put('%s/api/agile/work-items/%s/property' % (pc.BASE_URL, self.wid(ident)),
                               json={'key': key, 'value': value},
                               headers={'Content-Type': 'application/json'}, timeout=15).json()
        _, v, _ = self.item(ident)
        got = v['properties'].get(key)
        ok = r.get('code') == 200 and (sorted(got) == sorted(value) if isinstance(value, list) else got == value)
        print('  %-24s %s  %s' % (dict(F)[key], 'ok' if ok else '失败', self.show_value(key, got)))
        if not ok:
            sys.exit('写入 %s 失败：%s' % (key, r))

    def state(self, ident, sid, name):
        wid, v, cur = self.item(ident)
        if v['state_id'] == sid:
            print('  状态已是 %s' % name)
            return
        r = self.c.session.put('%s/api/agile/work-items/%s/state' % (pc.BASE_URL, wid), json={'state_id': sid},
                               headers={'Content-Type': 'application/json'}, timeout=15).json()
        _, v, now = self.item(ident)
        # 被流程拦住时 HTTP 仍是 200，要看 body 的 code 和读回的状态
        if r.get('code') != 200 or v['state_id'] != sid:
            sys.exit('状态 %s → %s 失败：code=%s %s（现在 %s）' % (cur, name, r.get('code'), r.get('message'), now))
        print('  状态 %s → %s ok' % (cur, now))


def rich(text):
    if text.lstrip().startswith('<'):
        return text
    return ''.join('<p>%s</p>' % html.escape(l, quote=False) for l in text.strip().splitlines() if l.strip())


def plan_candidates(co):
    today = datetime.date.today()
    rows = []
    for name in co.opts('jihuaherubanben_1'):
        m = re.search(r'-(\d{8})$', name)
        if m:
            d = datetime.datetime.strptime(m.group(1), '%Y%m%d').date()
            if d >= today - datetime.timedelta(days=7):
                rows.append((d, name))
    rows.sort()
    nxt = next((n for d, n in rows if d > today), None)
    for d, n in rows:
        tag = '今天发版，要问用户' if d == today else ('← 下一个待发版' if n == nxt else '')
        print('    %s %s' % (n, tag))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('show')
    s.add_argument('id')
    o = sub.add_parser('options')
    o.add_argument('key')
    r = sub.add_parser('run')
    r.add_argument('id')
    for k in ('cause', 'solution', 'plan', 'tags', 'ver_dev', 'ver_fix'):
        r.add_argument('--' + k.replace('_', '-'), required=True)
    r.add_argument('--result', default='长期方案修复')
    r.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    co = Closeout()

    if a.cmd == 'options':
        print('\n'.join(co.opts(a.key)))
        return
    ident = int(re.search(r'(\d+)$', a.id).group(1))
    _, v, st = co.item(ident)
    print('L4-%d  %s\n  状态 %s' % (ident, v['title'], st))
    if a.cmd == 'show':
        for k, n in F:
            print('  %-24s %s' % (n, co.show_value(k, v['properties'].get(k))[:120]))
        print('  计划合入版本候选：')
        plan_candidates(co)
        return

    sol = a.solution.strip()
    if not re.match(r'\d{4}', sol):
        sol = datetime.date.today().strftime('%m%d') + '，' + sol
    vals = [  # 先把所有选项解析完，对不上就一个都不写
        ('wentiyuanyin', rich(a.cause)), ('jiejuebanfa', rich(sol)),
        ('jihuaherubanben_1', co.oid('jihuaherubanben_1', a.plan)),
        ('pnc', [co.tag_id('pnc', x) for x in re.split(r'[;；]', a.tags) if x.strip()]),
        ('ruanjianbanbenL4kaifa', '<p>%s</p>' % a.ver_dev), ('ruanjianbanbenL4fangzhen', '<p>%s</p>' % a.ver_fix),
        ('ruanjianbanbenL4shicheyanzheng', '<p>%s</p>' % a.ver_fix),
        ('jiejuejieguoL4', co.oid('jiejuejieguoL4', a.result)),
    ]
    if a.dry_run:
        for k, val in vals:
            print('  %-24s %s' % (dict(F)[k], co.show_value(k, val)))
        print('（dry-run，未写入）')
        return
    if v['state_id'] == S_SIM:
        sys.exit('已经是仿真待验证，不重复流转')
    for k, val in vals[:2]:
        co.write(ident, k, val)
    co.state(ident, S_FIX, '问题整改')  # 问题原因没填进不了问题整改
    for k, val in vals[2:]:
        co.write(ident, k, val)
    co.state(ident, S_SIM, '仿真待验证')  # 解决结果没填进不了仿真待验证


if __name__ == '__main__':
    main()

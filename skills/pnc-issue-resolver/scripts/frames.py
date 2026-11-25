#!/usr/bin/env python3
"""planning 日志逐帧一行，先在这张表上找异常帧，再回原始日志看细节。

用法：
  frames.py <log[.gz]> [--from HH:MM:SS] [--to HH:MM:SS] [--grep 名字=正则 ...]
  frames.py <基线 log> --cmp <修改后 log> [...]      两份按 bag 时刻对齐，只列有差别的帧
列：bag 时刻、选中候选（lane#序号 标签）、各候选总代价、拒掉/跑满迭代数、标志（reuse/estop/allfail/nofut）、
输出路径弧长 10/20/40 m 处的车体系 y、|kappa| 最大、1 s/末端速度、MCTO 总耗时；--grep 每帧计数。
"""
import argparse
import gzip
import re

TS = re.compile(r'traj_timestamp: \S+?_(\d+):(\d+):(\d+)\.(\d+)')
CAND = re.compile(r'\[MultiCandiOpt\] candidate: lane=(\S+), label=(?:eudm#\d+_)?([^,]+)')
COST = re.compile(r'lane_id: (\S+), Total cost: (\S+),')
BEST = re.compile(r'Best lane_id: (\S+), cost: \S+, candidate index: (\d+)')
PATH = re.compile(r'Planned Path Point: \d+, s=(\S+): x=(\S+), y=(\S+), theta=\S+, kappa=(\S+)')
SPEED = re.compile(r'Planned Speed Point: \d+, t=(\S+), s=\S+, v=(\S+),')
TOTAL = re.compile(r'\[MultiCandiOpt\] prepare=.*total=(\S+)ms')
FLAGS = [('rej', '-- REJECTED'), ('maxit', 'ADMM reached maximum'), ('reuse', 'reuse last trajectory'),
         ('estop', 'emergency stop'), ('allfail', 'All candidate trajectory optimizations failed'),
         ('nofut', 'no feasible EUDM future')]
SHORT = {'PLATOON_FOLLOWING': 'PF', 'LANE_KEEPING': 'LK', 'LANE_CHANGE_LEFT': 'LCL', 'LANE_CHANGE_RIGHT': 'LCR',
         'MODERATE': 'M', 'CONSERVATIVE': 'C', 'AGGRESSIVE': 'A'}


def frames(path):
    op = gzip.open if path.endswith('.gz') else open
    buf = []
    with op(path, 'rt', errors='ignore') as f:
        for line in f:
            buf.append(line)
            m = TS.search(line)
            if m:
                # 帧末尾才打 traj_timestamp；毫秒不补零，12.60 是 12.060 s
                yield '%s:%s:%02d.%03d' % (m.group(1), m.group(2), int(m.group(3)), int(m.group(4))), ''.join(buf)
                buf = []


def short(label):
    for k, v in SHORT.items():
        label = label.replace(k, v)
    return label


def y_at(path, s):
    for (s0, _, y0, _), (s1, _, y1, _) in zip(path, path[1:]):
        if s0 <= s <= s1 and s1 > s0:
            return y0 + (y1 - y0) * (s - s0) / (s1 - s0)
    return float('nan')


def row(txt, greps):
    r = {}
    cands = CAND.findall(txt)
    b = BEST.search(txt)
    if b:
        i = int(b.group(2))
        r['best'] = '%s#%d %s' % (b.group(1), i, short(cands[i][1]) if i < len(cands) else '?')
    else:
        r['best'] = '-'
    r['cost'] = ' '.join('%s:%.0f' % (l, float(c)) for l, c in COST.findall(txt))
    r['flags'] = ' '.join('%s%d' % (k, txt.count(p)) for k, p in FLAGS if p in txt)
    path = [tuple(map(float, p)) for p in PATH.findall(txt)]
    r['yv'] = [y_at(path, s) for s in (10, 20, 40)] if path else []
    r['y'] = ' '.join('%5.2f' % y for y in r['yv']) if path else '  -     -     -'
    r['k'] = '%.4f' % max(abs(p[3]) for p in path) if path else '-'
    sp = sorted((float(t), float(v)) for t, v in SPEED.findall(txt))
    if sp:
        v1 = min(sp, key=lambda p: abs(p[0] - 1.0))[1]
        r['v'] = '%.1f/%.1f/%.1f' % (sp[0][1], v1, sp[-1][1])
    else:
        r['v'] = '-'
    t = TOTAL.search(txt)
    r['ms'] = '%.1f' % float(t.group(1)) if t else '-'
    r['grep'] = ' '.join('%s%d' % (n, len(p.findall(txt))) for n, p in greps if p.search(txt))
    return r


def fmt(ts, r):
    return '%s  %-22s y10/20/40 %s  k %s  v %-13s %5sms  %s | %s %s' % (
        ts, r['best'], r['y'], r['k'], r['v'], r['ms'], r['flags'], r['cost'], r['grep'])


def load(path, a, greps):
    out = {}
    for ts, txt in frames(path):
        if (a.frm and ts < a.frm) or (a.to and ts > a.to):
            continue
        out[ts] = row(txt, greps)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--from', dest='frm')
    ap.add_argument('--to')
    ap.add_argument('--grep', action='append', default=[])
    ap.add_argument('--cmp')
    a = ap.parse_args()
    greps = [(g.split('=', 1)[0], re.compile(g.split('=', 1)[1])) for g in a.grep]
    base = load(a.log, a, greps)
    if not a.cmp:
        for ts, r in base.items():
            print(fmt(ts, r))
        return
    new = load(a.cmp, a, greps)
    # 两次回放帧时刻有几毫秒抖动，按 50 ms 内最近的配对
    sec = lambda ts: sum(float(x) * k for x, k in zip(ts.split(':'), (3600, 60, 1)))
    nk = sorted(new, key=sec)
    used, pairs = set(), []
    for ts in sorted(base, key=sec):
        m = min((k for k in nk if k not in used and abs(sec(k) - sec(ts)) <= 0.05),
                key=lambda k: abs(sec(k) - sec(ts)), default=None)
        if m:
            used.add(m)
        pairs.append((sec(ts), ts, m))
    pairs += [(sec(k), None, k) for k in nk if k not in used]
    diff = 0
    for _, tb, tn in sorted(pairs):
        b, n = base.get(tb), new.get(tn)
        # 路径差 0.1 m 以内算回放抖动
        if b and n and b['best'] == n['best'] and b['flags'] == n['flags'] and len(b['yv']) == len(n['yv']) and \
                all(abs(x - y) <= 0.1 or x != x or y != y for x, y in zip(b['yv'], n['yv'])):
            continue
        diff += 1
        print('- ' + (fmt(tb, b) if b else '(无对应帧)'))
        print('+ ' + (fmt(tn, n) if n else '(无对应帧)'))
    print('共 %d/%d 帧选中候选、标志或路径有差别' % (diff, len(pairs)))


if __name__ == '__main__':
    main()

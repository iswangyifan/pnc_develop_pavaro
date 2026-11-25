#!/usr/bin/env python3
"""MCTO 求解逐帧明细，查耗时、跑满迭代、墙和种子打架。

用法：
  mcto_solve.py <log[.gz]> [--from HH:MM:SS] [--to HH:MM:SS] [--grep 名字=正则 ...]
  mcto_solve.py <log...> --stat [--from ...] [--to ...]      多份日志汇总对比（基线 vs 改动）
逐帧列：bag 时刻、MCTO 总耗时、EUDM 耗时、各候选 `lane:C迭代/M迭代 求解ms w越墙量@步 cost最终代价`
（C 收敛、M 跑满）。--stat 每份一行：帧数、MCTO 耗时均值/p90/最大、>10ms 帧数、有跑满候选的帧数。
看点：候选并行求解，总耗时由最慢的那个决定；跑满且越墙量最大的步落在墙的最后一步（如 50 = 5 s）、
最终代价比其他候选大一个量级，多半是墙和种子跟踪方向相反。
"""
import argparse
import os
import re

from frames import frames

ADMM = re.compile(r'Lane (\S+), ADMM (?:converged in (\d+) iterations|reached maximum iterations: (\d+)), '
                  r'Primal Residual: \S+, max xy: ([\d.e+-]+)@(\d+), .*?wall: ([\d.e+-]+), road: ([\d.e+-]+)'
                  r'.*Final Cost: ([\d.e+-]+), Solve Time: ([\d.]+) ms')
MCTO = re.compile(r'Cost Time of Task MULTI_CANDI_TRAJ_OPTIMIZER is: ([\d.]+)ms')
EUDM = re.compile(r'Cost Time of Task EUDM is: ([\d.]+)ms')


def short(path):
    return os.path.join(*os.path.normpath(path).split(os.sep)[-2:])


def parse(path, frm, to, greps=()):
    for ts, txt in frames(path):
        if (frm and ts < frm) or (to and ts > to):
            continue
        m, e = MCTO.search(txt), EUDM.search(txt)
        solves = []
        for g in ADMM.finditer(txt):
            lane, conv, maxit, xy, step, wall, road, cost, sec = g.groups()
            solves.append(dict(lane=lane, it=('C' + conv) if conv else ('M' + maxit), maxit=conv is None,
                               xy=float(xy), step=int(step), cost=float(cost), ms=float(sec)))
        yield dict(ts=ts, mcto=float(m.group(1)) if m else None, eudm=float(e.group(1)) if e else None,
                   solves=solves, grep={n: len(re.findall(p, txt)) for n, p in greps})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('logs', nargs='+')
    ap.add_argument('--from', dest='frm')
    ap.add_argument('--to')
    ap.add_argument('--stat', action='store_true')
    ap.add_argument('--grep', action='append', default=[])
    a = ap.parse_args()
    greps = [g.split('=', 1) for g in a.grep]
    if a.stat:
        for path in a.logs:
            rows = list(parse(path, a.frm, a.to))
            ms = sorted(r['mcto'] for r in rows if r['mcto'] is not None)
            if not ms:
                print('%-36s 没有 MCTO 耗时' % short(path))
                continue
            print('%-36s 帧=%3d 均值=%.1f p90=%.1f 最大=%.1f >10ms=%2d 跑满帧=%2d' % (
                short(path), len(ms), sum(ms) / len(ms), ms[int(0.9 * (len(ms) - 1))], ms[-1],
                sum(x > 10 for x in ms), sum(any(s['maxit'] for s in r['solves']) for r in rows)))
        return
    for r in parse(a.logs[0], a.frm, a.to, greps):
        cells = '  '.join('%s:%s %.1fms w%.2f@%d cost%.0f' % (s['lane'], s['it'], s['ms'], s['xy'], s['step'], s['cost'])
                          for s in r['solves'])
        extra = ' '.join('%s=%d' % kv for kv in r['grep'].items() if kv[1])
        print('%s mcto=%-6s eudm=%-6s| %s %s' % (r['ts'], r['mcto'], r['eudm'], cells, extra))


if __name__ == '__main__':
    main()

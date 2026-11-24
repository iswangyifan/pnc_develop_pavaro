#!/usr/bin/env python3
"""评估器逐帧逐候选的代价拆项，查"为什么选了这个候选"、候选来回切。

用法：eval_cost.py <log[.gz]> [--from HH:MM:SS] [--to HH:MM:SS] [--lane 9999 --lane 0]
每个候选一行：bag 时刻、* 表示选中、lane、Total 和各分项（Safety/Progress/Comfort/PlatoonFollow/LatConsist/Eudm/
LeaveLeader，按日志里有的列）。代价越小越好。
看点：让行、减速的候选 Progress 会少几十到上百，不让行的候选只多一个 Eudm 偏好惩罚时就可能反超。
"""
import argparse
import re

from frames import frames

COST = re.compile(r'lane_id: (\S+), Total cost: (\S+?),(.*)')
BEST = re.compile(r'Best lane_id: (\S+), cost: \S+, candidate index: (\d+)')
SHORT = {'Safety': 'safe', 'Progress': 'prog', 'Comfort': 'comf', 'PlatoonFollow': 'plat', 'LatConsist': 'lat',
         'Eudm': 'eudm', 'LeaveLeader': 'leave'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--from', dest='frm')
    ap.add_argument('--to')
    ap.add_argument('--lane', action='append', default=[])
    a = ap.parse_args()
    for ts, txt in frames(a.log):
        if (a.frm and ts < a.frm) or (a.to and ts > a.to):
            continue
        b = BEST.search(txt)
        # candidate index 是本帧第几条代价行
        best = int(b.group(2)) if b else -1
        idx = -1
        for line in txt.splitlines():
            m = COST.search(line)
            if not m:
                continue
            idx += 1
            if a.lane and m.group(1) not in a.lane:
                continue
            parts = re.findall(r'(\w+): (\S+?)(?:,|$)', m.group(3))
            mark = '*' if idx == best else ' '
            print('%s %s lane%-5s tot %8s  %s' % (ts, mark, m.group(1), m.group(2),
                                                 ' '.join('%s %7s' % (SHORT.get(k, k), v) for k, v in parts)))


if __name__ == '__main__':
    main()

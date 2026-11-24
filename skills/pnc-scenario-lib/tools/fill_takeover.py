#!/usr/bin/env python3
"""从 bag 里读接管时刻，写进 cases.json 的 takeover 字段（bag 当天的时分秒）。

用法：tools/fill_takeover.py [--id L4-38099 ...] [--force]
接管 = 回放起点（bag 开始 + s）之后，HNP（/data_interface/chassis/vehicle_body 的 hnp_work_status）第一次
从 3–6（CONTROL、MRM，规划还在出轨迹）跳到其他值。没跳出过写 null；bag 不在本地的跳过。
已有 takeover 字段的用例默认跳过，--force 重读。
"""
import argparse
import datetime
import json
import os
import sys
import subprocess

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib_paths import CASES, PNC, READER  # noqa: E402
AUTO = {3, 4, 5, 6}


def hnp_changes(bag):
    rows, cursor = [], None
    while True:
        cmd = [READER, 'changes', bag, '--topic', '/data_interface/chassis/vehicle_body',
               '--fields', 'hnp_work_status', '--limit', '1000']
        if cursor is not None:
            cmd += ['--cursor', str(cursor)]
        r = json.loads(subprocess.run(cmd, capture_output=True, text=True, check=True).stdout)
        rows += [(int(x[2]), x[4]) for x in r['rows']]
        cursor = r.get('next_cursor')
        if cursor is None:
            return rows


def takeover(c):
    bag = os.path.join(PNC, c['bag'])
    start = datetime.datetime.strptime(c['bag_start'], '%Y-%m-%d %H:%M:%S').timestamp()
    t_from = start + c['s']
    prev = None
    for ns, st in hnp_changes(bag):
        t = ns / 1e9
        if t >= t_from and prev in AUTO and st not in AUTO:
            return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:12]
        prev = st
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', action='append', default=[])
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    path = CASES
    d = json.load(open(path))
    for c in d['cases']:
        if (a.id and c['id'] not in a.id) or not c.get('run') or ('takeover' in c and not a.force):
            continue
        if not os.path.exists(os.path.join(PNC, c['bag'])):
            print('%-12s bag 不在本地，跳过' % c['id'])
            continue
        c['takeover'] = takeover(c)
        print('%-12s 问题 %s  接管 %s' % (c['id'], c['t'], c['takeover']))
        json.dump(d, open(path, 'w'), ensure_ascii=False, indent=1)
        open(path, 'a').write('\n')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""批量回放场景库用例，存日志、算指标。在宿主机执行，回放跑在 x86_dev_pnc_container 里。

用法：
  tools/run.py <tag> --all                 跑全部可仿真用例
  tools/run.py <tag> --cat AVOID --cat LC  按分类
  tools/run.py <tag> --id L4-37073 ...     按问题号
  tools/run.py <tag> --list                只列出将要跑的用例
  tools/run.py <tag> --all --remetric      不回放，用已存日志重算指标（改了指标或 takeover 后用）
  tools/run.py <tag> --id ... --skip-missing   本地缺 bag 的用例跳过（默认缺 bag 就列出来、退出码 4）
结果在 <pnc根>/bags/scenario_lib/results/<tag>/：<id>.log.gz、metrics.json、meta.json（不进 git）。
已有结果的用例默认跳过，--force 重跑。跑之前先编好要测的版本；跑的就是 output/ 里当前的产出。
"""
import argparse
import glob
import gzip
import json
import os
import shutil
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import metrics  # noqa: E402
from lib_paths import CASES, CONTAINER, LOG_DIR, PNC, RESULTS  # noqa: E402


def sh(cmd, check=False):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, check=check)


def pavaro_running():
    return sh('docker exec %s pgrep -x pavaro' % CONTAINER).returncode == 0


def stop_pavaro():
    # 只能用 -x：路径里带 pavaro，-f 会把自己的 shell 也杀掉
    sh('docker exec -u developer %s pkill -x pavaro' % CONTAINER)
    for _ in range(40):
        if sh('docker exec %s bash -c "pgrep -x pavaro || pgrep -f [l]ogsim_web"' % CONTAINER).returncode != 0:
            return
        time.sleep(1)


def logs_since(t0):
    files = [f for f in glob.glob(os.path.join(LOG_DIR, 'pnc.planning_*.log')) if os.path.getmtime(f) >= t0 - 1]
    return sorted(files, key=os.path.getmtime)


def run_case(c, out_dir):
    if pavaro_running():
        raise RuntimeError('已有 pavaro 在跑，先停掉再回归')
    t0 = time.time()
    cmd = ('cd /workspace && nohup bash logsim_web.sh -b "%s" -s %d -p --no-nginx > /tmp/scenario_lib.log 2>&1 &'
           % (c['bag'], c['s']))
    sh("docker exec -u developer %s bash -lc '%s'" % (CONTAINER, cmd), check=True)
    key = 'traj_timestamp: ' + c['stop']
    limit = 120 + 3 * max(10, c['t_rel'] - c['s'])
    status = 'timeout'
    while time.time() - t0 < limit:
        time.sleep(1)
        hit = False
        for f in logs_since(t0):
            if sh('grep -qs "%s" "%s"' % (key, f)).returncode == 0:
                hit = True
                break
        if hit:
            status = 'ok'
            break
        if time.time() - t0 > 40 and not pavaro_running():
            status = 'exited'
            break
    stop_pavaro()
    files = logs_since(t0)
    path = os.path.join(out_dir, c['id'] + '.log.gz')
    with gzip.open(path, 'wb') as g:
        for f in files:
            with open(f, 'rb') as r:
                shutil.copyfileobj(r, g)
    return status, path, round(time.time() - t0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tag')
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--cat', action='append', default=[])
    ap.add_argument('--id', action='append', default=[])
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--remetric', action='store_true')
    ap.add_argument('--skip-missing', action='store_true')
    a = ap.parse_args()
    cases = [c for c in json.load(open(CASES))['cases'] if c['run']]
    if not a.all:
        cases = [c for c in cases if c['cat'] in a.cat or c['id'] in a.id]
    if not cases:
        sys.exit('没有匹配的用例（--all / --cat / --id）')
    if a.list:
        for c in cases:
            print('%-12s %-6s -s %-3d %s  %s' % (c['id'], c['cat'], c['s'], c['t'], c['symptom']))
        return
    missing = [c for c in cases if not os.path.exists(os.path.join(PNC, c['bag']))]
    if missing and not a.remetric:
        print('本地缺 %d 个 bag：' % len(missing))
        for c in missing:
            print('  %-12s %s' % (c['id'], c['bag']))
        if not a.skip_missing:
            print('从 PingCode 数据地址下载：tools/fetch_bags.py %s；或加 --skip-missing 只跑已有的'
                  % ' '.join('--id ' + c['id'] for c in missing))
            sys.exit(4)
        cases = [c for c in cases if c not in missing]
    out_dir = os.path.join(RESULTS, a.tag)
    os.makedirs(out_dir, exist_ok=True)
    mpath = os.path.join(out_dir, 'metrics.json')
    res = json.load(open(mpath)) if os.path.exists(mpath) else {}
    if a.remetric:
        for c in cases:
            log = os.path.join(out_dir, c['id'] + '.log.gz')
            if c['id'] not in res or not os.path.exists(log):
                continue
            m = metrics.compute(log, c['t'], takeover=c.get('takeover'))
            m.update(status=res[c['id']].get('status'), sec=res[c['id']].get('sec'))
            res[c['id']] = m
            print('%-12s frames=%d cut=%s' % (c['id'], m['frames'], m['cut']))
        json.dump(res, open(mpath, 'w'), ensure_ascii=False, indent=1)
        return
    head = sh('git -C %s log -1 --format="%%h %%s"' % PNC).stdout.strip()
    dirty = sh('git -C %s status --short -uno' % PNC).stdout.strip()
    json.dump(dict(tag=a.tag, head=head, dirty=dirty.splitlines(), time=time.strftime('%Y-%m-%d %H:%M')),
              open(os.path.join(out_dir, 'meta.json'), 'w'), ensure_ascii=False, indent=1)
    for i, c in enumerate(cases, 1):
        if c['id'] in res and not a.force:
            print('[%d/%d] %s 已有结果，跳过' % (i, len(cases), c['id']))
            continue
        print('[%d/%d] %s %s -s %d 到 %s ...' % (i, len(cases), c['id'], c['bag'].split('/')[-1], c['s'], c['stop']),
              end='', flush=True)
        status, log, sec = run_case(c, out_dir)
        m = metrics.compute(log, c['t'], takeover=c.get('takeover'))
        m.update(status=status, sec=sec)
        res[c['id']] = m
        json.dump(res, open(mpath, 'w'), ensure_ascii=False, indent=1)
        print(' %s %ds frames=%d reuse=%d estop=%d jump20=%.2f' % (status, sec, m['frames'], m['reuse'], m['estop'],
                                                               m['jump20']))


if __name__ == '__main__':
    main()

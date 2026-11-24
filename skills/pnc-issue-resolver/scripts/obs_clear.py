#!/usr/bin/env python3
"""仿真输出轨迹和某个目标的实车原始预测比距离：并排时最小横向净距、在它后面时最小纵向净距。

用法：obs_clear.py <log[.gz]> <bag> <障碍物 id> --from HH:MM:SS --to HH:MM:SS [--horizon 6] [--every 1]
预测取 bag 里 /perception/em/prediction（实车当时的预测，不是仿真里 EUDM 推演的），按时刻取最近的一帧；
自车位姿用日志里的 truck localization，轨迹用 Planned Path/Speed Point。每帧一行：
  并排最小横向净距 +x m @t s   自车车身纵向范围和它重叠时，车身边到它最近角点的横向距离
  在它后面时最小纵向净距 y m @t s   它整个在自车车头前方时，车头到它车尾
自车轮廓按牵引车算：车头在后轴前 6.52 m（0.5×7.975+2.5335），车尾取后轴后 12 m（含挂车），半宽 1.275 m，
挂车按刚体随牵引车航向，弯道里会有误差。接管之后的帧只能参考。
"""
import argparse
import bisect
import datetime
import json
import math
import os
import re
import subprocess

from frames import frames
from pnc_env import READER

LOC = re.compile(r'truck localization: (\S+) (\S+) (\S+)')
PATH = re.compile(r'Planned Path Point: \d+, s=(\S+): x=(\S+), y=(\S+), theta=(\S+),')
SPEED = re.compile(r'Planned Speed Point: \d+, t=(\S+), s=(\S+), v=')


def tf(P, x, y):
    c, s = math.cos(P[2]), math.sin(P[2])
    return P[0] + c * x - s * y, P[1] + s * x + c * y


def bag_day(bag):
    info = json.loads(subprocess.run([READER, 'info', bag], capture_output=True, text=True, check=True).stdout)
    return datetime.datetime.fromtimestamp(int(info['start_ns']) / 1e9).strftime('%Y-%m-%d ')


def to_ts(day, hms):
    return datetime.datetime.strptime(day + hms, '%Y-%m-%d %H:%M:%S.%f' if '.' in hms else '%Y-%m-%d %H:%M:%S').timestamp()


def load_preds(bag, oid, t0, t1):
    cmd = [READER, 'cat', bag, '--topic', '/perception/em/prediction', '--start-ns', str(int(t0 * 1e9)),
           '--end-ns', str(int(t1 * 1e9)), '--all', '--format', 'ndjson']
    preds = []
    out = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    for ln in out.splitlines():
        d = json.loads(ln)['data']
        l = d['localLocalizeState']
        P = (l['x'], l['y'], l['theta'])
        for o in d.get('predictionObstacle', []):
            po = o['perceptionObstacle']
            if str(po['id']) != oid or not o.get('predictionTrajectory'):
                continue
            pts = [(po['timestamp'] + q.get('relativeTime', 0),
                    *tf(P, q['pathPoint'].get('x', 0), q['pathPoint'].get('y', 0)), P[2] + q['pathPoint'].get('theta', 0))
                   for q in o['predictionTrajectory'][0]['trajectory']]
            preds.append((po['timestamp'], pts, po['length'], po['width']))
    preds.sort(key=lambda p: p[0])
    return preds


def box(pr, t):
    pts = pr[1]
    T = [p[0] for p in pts]
    if len(T) < 2 or t < T[0] or t > T[-1]:
        return None
    i = min(max(bisect.bisect_left(T, t), 1), len(T) - 1)
    a, b = pts[i - 1], pts[i]
    u = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    x, y, th = (a[k] + (b[k] - a[k]) * u for k in (1, 2, 3))
    L, W = pr[2] / 2, pr[3] / 2
    c, s = math.cos(th), math.sin(th)
    return [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in ((L, W), (L, -W), (-L, -W), (-L, W))]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('bag')
    ap.add_argument('obs')
    ap.add_argument('--from', dest='frm', required=True)
    ap.add_argument('--to', required=True)
    ap.add_argument('--horizon', type=float, default=6.0)
    ap.add_argument('--every', type=int, default=1, help='每隔几帧列一行')
    ap.add_argument('--front', type=float, default=6.52)
    ap.add_argument('--rear', type=float, default=-12.0)
    ap.add_argument('--half-width', type=float, default=1.275)
    a = ap.parse_args()
    day = bag_day(a.bag)
    t_from, t_to = to_ts(day, a.frm), to_ts(day, a.to)
    preds = load_preds(a.bag, a.obs, t_from - 1.0, t_to)
    if not preds:
        raise SystemExit('bag 里 %s~%s 没有目标 %s 的预测' % (a.frm, a.to, a.obs))
    PT = [p[0] for p in preds]
    n = 0
    for ts, txt in frames(a.log):
        if ts < a.frm or ts > a.to:
            continue
        n += 1
        if (n - 1) % a.every:
            continue
        base = to_ts(day, ts)
        loc = LOC.search(txt)
        path = [tuple(map(float, m)) for m in PATH.findall(txt)]
        spd = sorted((float(t), float(s)) for t, s in SPEED.findall(txt))
        i = bisect.bisect_right(PT, base) - 1
        if not loc or not path or not spd or i < 0:
            continue
        P = tuple(map(float, loc.groups()))
        pr = preds[i]
        S = [p[0] for p in path]
        lat, lon = (9e9, None), (9e9, None)
        for tt, ss in spd:
            if tt > a.horizon:
                break
            j = min(max(bisect.bisect_left(S, ss), 1), len(S) - 1)
            p0, p1 = path[j - 1], path[j]
            u = (ss - p0[0]) / (p1[0] - p0[0]) if p1[0] > p0[0] else 0.0
            ex, ey = tf(P, p0[1] + (p1[1] - p0[1]) * u, p0[2] + (p1[2] - p0[2]) * u)
            eth = P[2] + p0[3] + (p1[3] - p0[3]) * u
            bx = box(pr, base + tt)
            if not bx:
                continue
            c, s = math.cos(eth), math.sin(eth)
            loc2 = [((x - ex) * c + (y - ey) * s, -(x - ex) * s + (y - ey) * c) for x, y in bx]
            xs, ys = [q[0] for q in loc2], [q[1] for q in loc2]
            if min(xs) < a.front and max(xs) > a.rear:
                yg = min(ys) - a.half_width if min(ys) > 0 else -a.half_width - max(ys)
                if yg < lat[0]:
                    lat = (yg, tt)
            elif min(xs) >= a.front and min(xs) - a.front < lon[0]:
                lon = (min(xs) - a.front, tt)
        print(ts, ('并排最小横向净距 %+.2f m @%.1fs' % lat) if lat[1] is not None else '%.0f s 内不并排         ' % a.horizon,
              ('| 在它后面时最小纵向净距 %.1f m @%.1fs' % lon) if lon[1] is not None else '')


if __name__ == '__main__':
    main()

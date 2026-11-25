#!/usr/bin/env python3
"""从一次回放的 planning 日志里算问题时刻附近的通用指标。

用法：metrics.py <log 或 log.gz> <问题时刻 HH:MM:SS[.f]> [窗口前秒数=8] [窗口后秒数=3] [接管时刻]
也可以 import 后调用 compute(path, t, pre, post, takeover)。
有接管时刻且落在窗口里时，窗口截到接管为止：之后车跟着司机走，开环回放的规划不算数。
"""
import gzip
import json
import math
import re
import sys

TS = re.compile(r'traj_timestamp: \S+?_(\d+):(\d+):(\d+)\.(\d+)')
DIFF = re.compile(r'x_diff_veh, y_diff_veh, heading_diff: (\S+), (\S+), (\S+)')
PATH = re.compile(r'Planned Path Point: \d+, s=\S+: x=(\S+), y=(\S+),')
SPEED = re.compile(r'Planned Speed Point: \d+, t=(\S+), s=\S+, v=(\S+),')
BEST = re.compile(r'Best lane_id: (\S+), cost: \S+, candidate index: (\d+)')
COUNTS = {
    'reuse': 'reuse last trajectory',
    'estop': 'consecutive frames, emergency stop',
    'rejected': '-- REJECTED',
    'allfail': 'All candidate trajectory optimizations failed',
    'novalid': 'No valid candidate',
    'nofuture': 'no feasible EUDM future',
}


def sec_of_day(hms):
    h, m, s = hms.split(':')
    return int(h) * 3600 + int(m) * 60 + float(s)


def frames(path):
    op = gzip.open if path.endswith('.gz') else open
    buf = []
    with op(path, 'rt', errors='ignore') as f:
        for line in f:
            buf.append(line)
            m = TS.search(line)
            if m:
                # 毫秒不补零：12.60 是 12.060 s
                t = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + int(m.group(4)) / 1000.0
                yield t, ''.join(buf)
                buf = []


def at_arc(pts, s_target):
    s = 0.0
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        d = math.hypot(x2 - x1, y2 - y1)
        if s + d >= s_target and d > 1e-9:
            u = (s_target - s) / d
            return x1 + u * (x2 - x1), y1 + u * (y2 - y1)
        s += d
    return None


def signed_dist(poly, q):
    best = None
    for (x1, y1), (x2, y2) in zip(poly, poly[1:]):
        vx, vy = x2 - x1, y2 - y1
        l2 = vx * vx + vy * vy
        if l2 < 1e-9:
            continue
        u = ((q[0] - x1) * vx + (q[1] - y1) * vy) / l2
        if u < 0 or u > 1:
            continue
        px, py = x1 + u * vx, y1 + u * vy
        d = math.hypot(q[0] - px, q[1] - py)
        if best is None or d < best[0]:
            best = (d, 1 if vx * (q[1] - y1) - vy * (q[0] - x1) > 0 else -1)
    return best[0] * best[1] if best else None


def compute(path, t, pre=8.0, post=3.0, takeover=None):
    t0 = sec_of_day(t)
    lo, hi = t0 - pre, t0 + post
    m = {k: 0 for k in COUNTS}
    m.update(frames=0, switches=0, jump10=0.0, jump20=0.0, jump40=0.0, a1min=0.0, v6min=None, last_ts=None,
             cut=None)
    if takeover and lo < sec_of_day(takeover) < hi:
        hi = sec_of_day(takeover)
        m['cut'] = takeover
    X = Y = H = 0.0
    prev_world = None
    prev_best = None
    for ts, txt in frames(path):
        d = DIFF.search(txt)
        if d:
            dx, dy, dp = float(d.group(1)), float(d.group(2)), math.radians(float(d.group(3)))
            X += dx * math.cos(H) - dy * math.sin(H)
            Y += dx * math.sin(H) + dy * math.cos(H)
            H += dp
        pts = [(float(a), float(b)) for a, b in PATH.findall(txt)]
        world = [(X + x * math.cos(H) - y * math.sin(H), Y + x * math.sin(H) + y * math.cos(H)) for x, y in pts]
        m['last_ts'] = ts
        if not lo <= ts <= hi:
            prev_world = world
            continue
        m['frames'] += 1
        for k, key in COUNTS.items():
            m[k] += txt.count(key)
        b = BEST.search(txt)
        cur = (b.group(1), b.group(2)) if b else None
        if cur and prev_best and cur != prev_best:
            m['switches'] += 1
        if cur:
            prev_best = cur
        if prev_world and len(world) > 2 and len(prev_world) > 2:
            # 起点的整体平移是定位与轨迹不同步的假象，只看形状变化
            sd0 = signed_dist(prev_world, world[0])
            for s in (10, 20, 40):
                q = at_arc(world, s)
                sd = signed_dist(prev_world, q) if q else None
                if sd is not None and sd0 is not None:
                    m['jump%d' % s] = max(m['jump%d' % s], abs(sd - sd0))
        sp = sorted((float(a), float(b)) for a, b in SPEED.findall(txt))
        if sp:
            v0 = sp[0][1]
            v1 = min(sp, key=lambda p: abs(p[0] - 1.0))[1]
            m['a1min'] = min(m['a1min'], v1 - v0)
            v6 = sp[-1][1]
            m['v6min'] = v6 if m['v6min'] is None else min(m['v6min'], v6)
        prev_world = world
    for k in ('jump10', 'jump20', 'jump40', 'a1min'):
        m[k] = round(m[k], 2)
    if m['v6min'] is not None:
        m['v6min'] = round(m['v6min'], 2)
    return m


if __name__ == '__main__':
    a = sys.argv
    print(json.dumps(compute(a[1], a[2], *(float(x) for x in a[3:5]), *a[5:6]), ensure_ascii=False))

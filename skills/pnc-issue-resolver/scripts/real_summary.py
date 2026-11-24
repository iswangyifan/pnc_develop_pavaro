#!/usr/bin/env python3
"""实车 bag 问题时刻前后的紧凑时间线（只读 bag，不跑仿真）。宿主机执行。

用法：real_summary.py <bag> --t HH:MM:SS[.f] [--pre 20] [--post 10] [--beat 5] [--max 80] [--control]
      real_summary.py <bag> --from HH:MM:SS --to HH:MM:SS
每行一帧 /pnc/planning，只在关键量变化时打印（--beat 秒内无变化也打一行）：
  stage 场景阶段（30-32 是 MRM）| gear 底盘挡位 | epb 规划 EPB 请求 | v 自车车速 | wheel 前轮转角（度，
  方向盘 rad ÷ 转向比）| fb 前保距领航车 | plan vmax/a0/k0 规划输出 | estop | EUDM 前两个候选 动作 代价 vmax
  --control 追加实车控制 /pnc/control：ctrl a 加速度指令、steer 转向指令（steering 原值）、lerr 横向误差（m）、
            ESTOP/EBRK 控制急停/紧急制动标志
EUDM 候选就是实车 EUDM 的输出；仿真复现时先比这里的代价（一致说明复现了）。
"""
import argparse
import bisect
import datetime
import json
import math
import os
import subprocess
import sys

from pnc_env import READER, STEER_RATIO


def query(bag, topic, fields, t0, t1):
    out = subprocess.run([READER, 'query', bag, '--topic', topic, '--fields', ','.join(fields),
                          '--start-ns', str(t0), '--end-ns', str(t1), '--limit', '20000',
                          '--max-bytes', '400000000', '--format', 'jsonl'],
                         capture_output=True, text=True).stdout
    rows = []
    for line in out.splitlines():
        if line.startswith('{'):
            r = json.loads(line)
            if 'data' in r:
                rows.append((int(r['timestamp_ns']) / 1e9, r['data']))
    return rows


def bag_day(bag):
    out = subprocess.run([READER, 'info', bag, '--format', 'json'], capture_output=True, text=True).stdout
    d = json.loads(out)
    for k in ('start_ns', 'start_time_ns', 'start'):
        if k in d:
            return datetime.datetime.fromtimestamp(int(d[k]) / 1e9).date()
    name = os.path.basename(bag)
    stamp = name.split('record_')[1][:8]
    return datetime.datetime.strptime(stamp, '%Y%m%d').date()


def to_ns(day, hms):
    t = datetime.datetime.strptime(hms, '%H:%M:%S.%f' if '.' in hms else '%H:%M:%S').time()
    return int(datetime.datetime.combine(day, t).timestamp() * 1e9)


def latest(series, t):
    i = bisect.bisect_right(series[0], t) - 1
    return series[1][i] if i >= 0 else {}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--t')
    ap.add_argument('--pre', type=float, default=20)
    ap.add_argument('--post', type=float, default=10)
    ap.add_argument('--from', dest='frm')
    ap.add_argument('--to')
    ap.add_argument('--beat', type=float, default=5)
    ap.add_argument('--max', type=int, default=80)
    ap.add_argument('--control', action='store_true')
    a = ap.parse_args()
    day = bag_day(a.bag)
    if a.t:
        c = to_ns(day, a.t)
        t0, t1 = c - int(a.pre * 1e9), c + int(a.post * 1e9)
    elif a.frm and a.to:
        t0, t1 = to_ns(day, a.frm), to_ns(day, a.to)
    else:
        sys.exit('需要 --t 或 --from/--to')

    plan = query(a.bag, '/pnc/planning', [
        'common_header.timestamp_sec', 'stage_type', 'epb_request', 'estop.is_estop', 'estop.reason',
        'join_platoon_status.front_bumper_distance', 'trajectory_point.v', 'trajectory_point.a',
        'trajectory_point.path_point.kappa', 'candidate_trajectory.cost',
        'candidate_trajectory.action_sequence.main_lat_action',
        'candidate_trajectory.action_sequence.main_lon_action', 'candidate_trajectory.trajectory_point.v'],
        t0, t1)
    chassis = query(a.bag, '/data_interface/chassis/chassis_info',
                    ['speed', 'gearbox_actual', 'steer_angle_actual'], t0, t1)
    ch = ([t for t, _ in chassis], [d for _, d in chassis])
    ctrl = query(a.bag, '/pnc/control', ['acceleration', 'steering', 'debug.mpc_sl_debug.mpc_l_error',
                                         'debug.post_debug.is_estop', 'emergency_brake_flag'],
                 t0, t1) if a.control else []
    co = ([t for t, _ in ctrl], [d for _, d in ctrl])

    last_key, last_t, n = None, -1e18, 0
    for t, d in plan:
        cd = latest(ch, t)
        cc = latest(co, t) if a.control else {}
        v = d.get('trajectory_point.v') or [0.0]
        acc = d.get('trajectory_point.a') or [0.0]
        k = d.get('trajectory_point.path_point.kappa') or [0.0]
        steer = cd.get('steer_angle_actual')
        wheel = math.degrees(steer / STEER_RATIO) if steer is not None else float('nan')
        cands = []
        costs = d.get('candidate_trajectory.cost') or []
        lats = d.get('candidate_trajectory.action_sequence.main_lat_action') or []
        lons = d.get('candidate_trajectory.action_sequence.main_lon_action') or []
        cvs = d.get('candidate_trajectory.trajectory_point.v') or []
        for i in range(min(2, len(costs))):
            lat = (lats[i] if i < len(lats) else '?') or '?'
            lon = (lons[i] if i < len(lons) else '?') or '?'
            cv = cvs[i] if i < len(cvs) and cvs[i] else [0.0]
            cands.append('%s/%s c%.1f v%.1f' % (''.join(w[0] for w in lat.split('_')), lon[:4], costs[i], max(cv)))
        fb = d.get('join_platoon_status.front_bumper_distance') or 0.0
        est = d.get('estop.is_estop')
        # 变化门槛：车速/vmax 1 m/s、曲率 0.02、前轮 5°、fb 5 m、EUDM 首选动作/代价 5/候选 vmax 1 m/s
        top_v = max(cvs[0]) if cvs and cvs[0] else 0.0
        key = (d.get('stage_type'), cd.get('gearbox_actual'), d.get('epb_request'), est,
               round(max(v)), round(k[0] / 0.02), round(cd.get('speed') or 0.0),
               round(wheel / 5) if wheel == wheel else None, round(fb / 5),
               cands[0].split(' c')[0] if cands else None,
               round(costs[0] / 5) if costs else None, round(top_v))
        tail = ''
        if a.control:
            c_a, c_st, c_l = cc.get('acceleration') or 0.0, cc.get('steering') or 0.0, \
                cc.get('debug.mpc_sl_debug.mpc_l_error') or 0.0
            # Change thresholds: acc 0.5, steering 30 deg, lateral error 0.2 m
            key += (round(c_a / 0.5), round(c_st / 30), round(c_l / 0.2),
                    cc.get('debug.post_debug.is_estop'), cc.get('emergency_brake_flag'))
            tail = ' | ctrl a%5.2f steer%6.0f lerr%5.2f%s%s' % (
                c_a, c_st, c_l, ' ESTOP' if cc.get('debug.post_debug.is_estop') else '',
                ' EBRK' if cc.get('emergency_brake_flag') else '')
        if key == last_key and t - last_t < a.beat:
            continue
        ts = datetime.datetime.fromtimestamp(d.get('common_header.timestamp_sec') or t).strftime('%H:%M:%S.%f')[:-4]
        print('%s st%-3s gear%-2s epb%s v%4.1f wheel%6.1f fb%6.1f | plan vmax%4.1f a0%5.2f k0%7.4f%s | %s' % (
            ts, d.get('stage_type'), cd.get('gearbox_actual', '-'), d.get('epb_request'),
            cd.get('speed') or 0.0, wheel, fb, max(v), acc[0], k[0],
            ' ESTOP ' + (d.get('estop.reason') or '')[:30] if est else '', ' ; '.join(cands) or '-') + tail)
        last_key, last_t, n = key, t, n + 1
        if n >= a.max:
            print('... 超过 --max %d 行，缩小时间窗或加大 --beat' % a.max)
            break


if __name__ == '__main__':
    main()

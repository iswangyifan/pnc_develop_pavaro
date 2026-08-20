"""从状态轨迹算行为指标。所有量都在 /api/state 的坐标系里。"""

import math

from geometry import box_clearance

# 认定为一次减速事件的加速度阈值
DECEL_THRESHOLD = -1.0        # m/s^2
# 判"前方有目标"的纵向搜索距离与横向重叠半宽
AHEAD_RANGE = 60.0            # m
LANE_OVERLAP = 2.0            # m
# 横向抖动的死区，低于它的横移不计入过零
LAT_DEADBAND = 0.03           # m
# 判定变道所需的驻留时间。压线避让时最近车道会瞬时翻到邻车道，不加迟滞会被
# 当成一次变道
LANE_HOLD_S = 1.0


def _pct(values, q):
    if not values:
        return 0.0
    v = sorted(values)
    i = min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))
    return v[i]


class Trace:
    """一次运行采到的状态序列。"""

    def __init__(self, samples, road, events):
        self.samples = [s for s in samples if s.get("ego")]
        self.road = road
        self.events = dict(events) if isinstance(events, dict) else {
            name: t for t, name in events}

    def mark_time(self, name, default=0.0):
        return self.events.get(name, default)

    def slice(self, t0=None, t1=None):
        lo = -math.inf if t0 is None else t0
        hi = math.inf if t1 is None else t1
        return Trace([s for s in self.samples
                      if lo <= s.get("elapsed_sec", 0.0) <= hi],
                     self.road, self.events)

    def __len__(self):
        return len(self.samples)


def _nonlead_obstacles(st):
    lead_id = st.get("lead_id", 0)
    return [o for o in st.get("obstacle", [])
            if o.get("id") != lead_id and not o.get("is_lead")]


def _leader(st):
    lead_id = st.get("lead_id", 0)
    for o in st.get("obstacle", []):
        if o.get("id") == lead_id or o.get("is_lead"):
            return o
    return None


def _obstacle_ahead(st, road, ego):
    """本车道前方 AHEAD_RANGE 内有没有目标（含领航车）。"""
    ex, ey, eth = ego.get("x", 0.0), ego.get("y", 0.0), ego.get("theta", 0.0)
    c, s = math.cos(eth), math.sin(eth)
    for o in st.get("obstacle", []):
        dx, dy = o.get("x", 0.0) - ex, o.get("y", 0.0) - ey
        lon = c * dx + s * dy
        lat = -s * dx + c * dy
        if 0.0 < lon < AHEAD_RANGE and abs(lat) < LANE_OVERLAP:
            return True
    return False


def _count_lane_changes(orders, ts):
    changes = 0
    cur = cand = orders[0]
    cand_t = ts[0]
    for i in range(1, len(orders)):
        if orders[i] != cand:
            cand, cand_t = orders[i], ts[i]
        if cand != cur and ts[i] - cand_t >= LANE_HOLD_S:
            changes += 1
            cur = cand
    return changes


def compute(trace):
    """返回指标字典。轨迹为空时返回空字典。"""
    n = len(trace)
    if n < 5:
        return {"samples": n}
    road = trace.road
    ts = [s["elapsed_sec"] for s in trace.samples]
    duration = max(1e-3, ts[-1] - ts[0])

    v, a, lat, gap, clr, clr_lead = [], [], [], [], [], []
    platoon_on = 0
    estop_frames = 0
    lane_orders, decel_events, phantom = [], [], []
    in_decel, decel_start, decel_phantom = False, 0.0, True
    # 横向偏移一律相对测量窗口起点所在的那条车道量：跟着最近车道走的话，
    # 车一压线读数就翻到邻车道，避让量会被截在半个车道宽
    ref_lane = None

    for st in trace.samples:
        ego = st["ego"]
        v.append(ego.get("v", 0.0))
        acc = ego.get("a", 0.0)
        a.append(acc)
        ex, ey = ego.get("x", 0.0), ego.get("y", 0.0)
        found = road.nearest_lane(ex, ey)
        if ref_lane is None and found:
            ref_lane = found[0]
        lat.append(ref_lane.project(ex, ey)[1] if ref_lane else 0.0)
        lane_orders.append(found[0].lane_order if found else 0)
        if st.get("platoon_active"):
            platoon_on += 1
        if ("[ESTOP]" in st.get("planning_info", "")
                or "estop       TRUE" in st.get("control_info", "")):
            estop_frames += 1


        lead = _leader(st)
        if lead is not None:
            gap.append(box_clearance(ego, lead))
            clr_lead.append(gap[-1])
        others = _nonlead_obstacles(st)
        if others:
            clr.append(min(box_clearance(ego, o) for o in others))

        # 减速事件切分：进入时记起点，全程都没有前车才算无端减速
        t = st["elapsed_sec"]
        if acc < DECEL_THRESHOLD:
            if not in_decel:
                in_decel, decel_start, decel_phantom = True, t, True
            if _obstacle_ahead(st, road, ego):
                decel_phantom = False
        elif in_decel:
            in_decel = False
            ev = (decel_start, t, min(a[-30:] or [0.0]))
            decel_events.append(ev)
            if decel_phantom and t - decel_start > 0.3:
                phantom.append(ev)

    jerk = [(a[i] - a[i - 1]) / max(1e-3, ts[i] - ts[i - 1])
            for i in range(1, n)]
    d_lat = [lat[i] - lat[i - 1] for i in range(1, n)]
    tv = sum(abs(d) for d in d_lat)
    sign_changes = 0
    prev_sign = 0
    for d in d_lat:
        if abs(d) < LAT_DEADBAND:
            continue
        sign = 1 if d > 0 else -1
        if prev_sign != 0 and sign != prev_sign:
            sign_changes += 1
        prev_sign = sign

    m = {
        "samples": n,
        "duration_s": duration,
        "v_mean": sum(v) / n,
        "v_min": min(v),
        "v_max": max(v),
        # 收尾 1s 的均速：停车再起步这类工况要看最后停在哪个速度
        "v_end": sum(v[i] for i in range(n) if ts[i] >= ts[-1] - 1.0)
        / max(1, sum(1 for i in range(n) if ts[i] >= ts[-1] - 1.0)),
        "accel_max": max(a),
        "decel_max": min(a),
        "accel_abs_p95": _pct([abs(x) for x in a], 0.95),
        "jerk_abs_p95": _pct([abs(x) for x in jerk], 0.95),
        "lat_offset_max": max(abs(x) for x in lat),
        "lat_offset_mean": sum(lat) / n,
        "lat_tv_per_s": tv / duration,
        "lat_sign_changes_per_10s": sign_changes * 10.0 / duration,
        "platoon_active_ratio": platoon_on / n,
        "estop_frames": estop_frames,
        # ego.lane_id 仿真里没填，用最近车道序号自己判
        "lane_change_count": _count_lane_changes(lane_orders, ts),
        "lat_offset_max_note": "相对测量窗口起点所在车道的中心线；"
                               "有意变道的用例读数就是整条车道宽",
        "decel_event_count": len(decel_events),
        "phantom_brake_count": len(phantom),
        "phantom_brake_detail": [(round(s, 1), round(e, 1), round(x, 2))
                                 for s, e, x in phantom],
    }
    m["min_clearance"] = min(clr) if clr else float("inf")
    m["min_clearance_leader"] = min(clr_lead) if clr_lead else float("inf")
    if gap:
        m["gap_mean"] = sum(gap) / len(gap)
        m["gap_min"] = min(gap)
        m["gap_std"] = math.sqrt(sum((g - m["gap_mean"]) ** 2
                                     for g in gap) / len(gap))
    return m


def merge_log(m, log):
    m["mcto_ms_p50"] = _pct(log["mcto_ms"], 0.50)
    m["mcto_ms_p95"] = _pct(log["mcto_ms"], 0.95)
    m["mcto_ms_max"] = max(log["mcto_ms"]) if log["mcto_ms"] else 0.0
    m["cycle_ms_p95"] = _pct(log["cycle_ms"], 0.95)
    m["cycle_ms_max"] = max(log["cycle_ms"]) if log["cycle_ms"] else 0.0
    m["admm_iter_p95"] = _pct(log["admm_iters"], 0.95)
    m["admm_maxiter_hits"] = log["admm_maxiter_hits"]
    total = max(1, len(log["admm_iters"]))
    m["admm_maxiter_ratio"] = round(log["admm_maxiter_hits"] / total, 4)
    # MCTO 没跑的规划帧占比。它会跳帧，跳多了说明这一段轨迹不是 MCTO 出的
    frames = log.get("frames", 0)
    m["mcto_skip_ratio"] = (round(1.0 - len(log["mcto_ms"]) / frames, 4)
                            if frames else 0.0)
    m["solver_rejected"] = log["rejected"]
    m["solver_boxed_in"] = log["boxed_in"]
    m["penetration_max"] = max(log["penetration"]) if log["penetration"] else 0.0
    m["hard_penetration_max"] = (max(log["hard_penetration"])
                                 if log["hard_penetration"] else 0.0)
    return m

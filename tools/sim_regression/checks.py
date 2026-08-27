"""断言库。每个断言读指标字典，返回是否通过。

分两级：safety / function 是绝对门限，一票否决；quality / solver 是回归门限，
阈值从当前已知良好的 build 标定出来，只保证"不要变差"。
"""


class Result:
    def __init__(self, name, kind, ok, actual, limit, detail=""):
        self.name = name
        self.kind = kind
        self.ok = ok
        self.actual = actual
        self.limit = limit
        self.detail = detail


class Check:
    kind = "quality"
    name = "check"

    def run(self, m):
        raise NotImplementedError

    def _r(self, ok, actual, limit, detail=""):
        return Result(self.name, self.kind, ok, actual, limit, detail)


class NoCollision(Check):
    kind, name = "safety", "无碰撞"

    def __init__(self, margin=0.0):
        self.margin = margin

    def run(self, m):
        d = min(m.get("min_clearance", float("inf")),
                m.get("min_clearance_leader", float("inf")))
        return self._r(d > self.margin, d, "> %.2f m" % self.margin)


class MinClearance(Check):
    kind, name = "safety", "最小净距"

    def __init__(self, limit=0.3, include_leader=False):
        self.limit = limit
        self.include_leader = include_leader

    def run(self, m):
        d = m.get("min_clearance", float("inf"))
        if self.include_leader:
            d = min(d, m.get("min_clearance_leader", float("inf")))
        return self._r(d >= self.limit, d, ">= %.2f m" % self.limit)


class InteractionOccurred(Check):
    """确认场景真的构造出了交互。

    交互类用例如果参数没调好，目标可能全程都离得很远，指标一片干净、断言全过，
    但其实什么都没测到。这条把"目标确实靠近过"变成硬性前提。
    """
    kind, name = "function", "交互已发生"

    def __init__(self, max_clearance=5.0):
        self.max_clearance = max_clearance

    def run(self, m):
        d = m.get("min_clearance", float("inf"))
        return self._r(d <= self.max_clearance, d,
                       "<= %.1f m" % self.max_clearance)


class NoEstop(Check):
    kind, name = "safety", "无 ESTOP"

    def run(self, m):
        n = m.get("estop_frames", 0)
        return self._r(n == 0, n, "== 0")


class SolverHealthy(Check):
    kind, name = "solver", "求解器健康"

    def __init__(self, max_rejected=0, max_boxed=0, max_hard_pen=0.02):
        self.max_rejected = max_rejected
        self.max_boxed = max_boxed
        self.max_hard_pen = max_hard_pen

    def run(self, m):
        rej = m.get("solver_rejected", 0)
        boxed = m.get("solver_boxed_in", 0)
        hard = m.get("hard_penetration_max", 0.0)
        ok = (rej <= self.max_rejected and boxed <= self.max_boxed
              and hard <= self.max_hard_pen)
        return self._r(ok, "rejected=%d boxed=%d hard_pen=%.3f" % (rej, boxed, hard),
                       "<= %d / %d / %.3f" % (self.max_rejected, self.max_boxed,
                                              self.max_hard_pen))


class PlatoonHeld(Check):
    kind, name = "function", "编队保持"

    def __init__(self, ratio=0.98):
        self.ratio = ratio

    def run(self, m):
        r = m.get("platoon_active_ratio", 0.0)
        return self._r(r >= self.ratio, r, ">= %.2f" % self.ratio)


class LateralExcursion(Check):
    """峰值横向偏移的双侧门限。上界防过度避让，下界防该让不让。"""
    kind, name = "quality", "横向让出量"

    def __init__(self, lo=0.0, hi=0.5):
        self.lo = lo
        self.hi = hi

    def run(self, m):
        x = m.get("lat_offset_max", 0.0)
        return self._r(self.lo <= x <= self.hi, x,
                       "[%.2f, %.2f] m" % (self.lo, self.hi))


class LateralSteady(Check):
    kind, name = "quality", "横向平稳"

    def __init__(self, max_tv_per_s=0.25, max_sign_changes_per_10s=6.0):
        self.max_tv = max_tv_per_s
        self.max_sc = max_sign_changes_per_10s

    def run(self, m):
        tv = m.get("lat_tv_per_s", 0.0)
        sc = m.get("lat_sign_changes_per_10s", 0.0)
        ok = tv <= self.max_tv and sc <= self.max_sc
        return self._r(ok, "tv=%.3f m/s  过零=%.1f/10s" % (tv, sc),
                       "<= %.2f / %.1f" % (self.max_tv, self.max_sc))


class NoPhantomBrake(Check):
    kind, name = "quality", "无端减速"

    def __init__(self, max_events=0):
        self.max_events = max_events

    def run(self, m):
        n = m.get("phantom_brake_count", 0)
        return self._r(n <= self.max_events, n, "<= %d" % self.max_events,
                       str(m.get("phantom_brake_detail", "")))


class Comfort(Check):
    kind, name = "quality", "舒适性"

    def __init__(self, max_decel=-3.0, max_jerk_p95=3.0):
        self.max_decel = max_decel
        self.max_jerk_p95 = max_jerk_p95

    def run(self, m):
        d = m.get("decel_max", 0.0)
        j = m.get("jerk_abs_p95", 0.0)
        ok = d >= self.max_decel and j <= self.max_jerk_p95
        return self._r(ok, "decel=%.2f jerk_p95=%.2f" % (d, j),
                       ">= %.1f / <= %.1f" % (self.max_decel, self.max_jerk_p95))


class CameToStop(Check):
    """确认真的停住了，而不是一直低速蠕行。"""
    kind, name = "function", "停稳"

    def __init__(self, v_below=0.3):
        self.v_below = v_below

    def run(self, m):
        v = m.get("v_min", 0.0)
        return self._r(v <= self.v_below, v, "<= %.2f m/s" % self.v_below)


class SpeedAtEnd(Check):
    """收尾速度落在区间内。停车后起没起来、跟没跟上目标速度看它。"""
    kind, name = "function", "收尾速度"

    def __init__(self, lo, hi):
        self.lo = lo
        self.hi = hi

    def run(self, m):
        v = m.get("v_end", 0.0)
        return self._r(self.lo <= v <= self.hi, v,
                       "[%.1f, %.1f] m/s" % (self.lo, self.hi))


class GapStable(Check):
    kind, name = "function", "车距稳定"

    def __init__(self, max_std=4.0, min_gap=3.0):
        self.max_std = max_std
        self.min_gap = min_gap

    def run(self, m):
        std = m.get("gap_std", 0.0)
        gmin = m.get("gap_min", float("inf"))
        ok = std <= self.max_std and gmin >= self.min_gap
        return self._r(ok, "std=%.2f min=%.2f" % (std, gmin),
                       "<= %.1f / >= %.1f m" % (self.max_std, self.min_gap))


class LaneChanges(Check):
    kind, name = "function", "变道次数"

    def __init__(self, lo=0, hi=0):
        self.lo, self.hi = lo, hi

    def run(self, m):
        n = m.get("lane_change_count", 0)
        return self._r(self.lo <= n <= self.hi, n, "[%d, %d]" % (self.lo, self.hi))


class Perf(Check):
    kind, name = "solver", "耗时"

    def __init__(self, mcto_p95=15.0, mcto_max=30.0):
        self.p95, self.max = mcto_p95, mcto_max

    def run(self, m):
        p95, mx = m.get("mcto_ms_p95", 0.0), m.get("mcto_ms_max", 0.0)
        ok = p95 <= self.p95 and mx <= self.max
        return self._r(ok, "p95=%.1f max=%.1f ms" % (p95, mx),
                       "<= %.0f / %.0f ms" % (self.p95, self.max))


def default_checks():
    """每个用例都会加上的基础断言。"""
    return [NoCollision(), NoEstop(), SolverHealthy(), Perf()]

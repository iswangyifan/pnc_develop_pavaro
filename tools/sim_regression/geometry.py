"""道路几何与包围盒计算。坐标系与 /api/map、/api/state 一致（local）。"""

import math


def _cumulative(points):
    s = [0.0]
    for i in range(1, len(points)):
        s.append(s[-1] + math.hypot(points[i][0] - points[i - 1][0],
                                    points[i][1] - points[i - 1][1]))
    return s


class Lane:
    """一条车道中心线。s 沿线累积，环道时首尾相接。"""

    def __init__(self, lane_order, points):
        self.lane_order = lane_order
        self.pts = points
        self.s = _cumulative(points)
        self.length = self.s[-1]
        self.is_loop = math.hypot(points[0][0] - points[-1][0],
                                  points[0][1] - points[-1][1]) < 5.0

    def project(self, x, y):
        """返回 (s, l)。l 为正表示在中心线左侧。"""
        best = (float("inf"), 0.0, 0.0)
        for i in range(len(self.pts) - 1):
            ax, ay = self.pts[i]
            bx, by = self.pts[i + 1]
            ex, ey = bx - ax, by - ay
            seg = ex * ex + ey * ey
            if seg < 1e-12:
                continue
            t = ((x - ax) * ex + (y - ay) * ey) / seg
            t = max(0.0, min(1.0, t))
            px, py = ax + t * ex, ay + t * ey
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best[0]:
                inv = 1.0 / math.sqrt(seg)
                cross = (ex * (y - ay) - ey * (x - ax)) * inv
                best = (d2, self.s[i] + t * math.sqrt(seg), cross)
        return best[1], best[2]

    def point_at(self, s, lateral=0.0):
        """s 处、横向偏移 lateral 的点，返回 (x, y, theta)。"""
        if self.is_loop:
            s = s % self.length
        s = max(0.0, min(self.length, s))
        i = 0
        while i < len(self.s) - 2 and self.s[i + 1] < s:
            i += 1
        ax, ay = self.pts[i]
        bx, by = self.pts[i + 1]
        seg = math.hypot(bx - ax, by - ay)
        t = 0.0 if seg < 1e-9 else (s - self.s[i]) / seg
        theta = math.atan2(by - ay, bx - ax)
        return (ax + t * (bx - ax) - lateral * math.sin(theta),
                ay + t * (by - ay) + lateral * math.cos(theta),
                theta)

    def curvature_at(self, s):
        """s 处的曲率，用前后各 25m 的航向差估。"""
        ds = 25.0
        _, _, t0 = self.point_at(s - ds)
        _, _, t1 = self.point_at(s + ds)
        d = math.atan2(math.sin(t1 - t0), math.cos(t1 - t0))
        return abs(d) / (2.0 * ds)


class RoadMap:
    def __init__(self, map_json):
        self.lane_width = map_json.get("lane_width", 3.75)
        self.lane_num = map_json.get("lane_num", 3)
        self.lanes = {}
        for line in map_json.get("line", []):
            if line.get("kind") != "center":
                continue
            order = line.get("lane_order", 0)
            pts = [(p.get("x", 0.0), p.get("y", 0.0)) for p in line.get("point", [])]
            if order > 0 and len(pts) >= 2:
                self.lanes[order] = Lane(order, pts)

    def nearest_lane(self, x, y):
        """离 (x, y) 最近的车道，返回 (lane, s, l)。"""
        best = None
        for lane in self.lanes.values():
            s, l = lane.project(x, y)
            if best is None or abs(l) < abs(best[2]):
                best = (lane, s, l)
        return best

    def lane_offset(self, x, y):
        """相对最近车道中心线的横向偏移，正值向左。"""
        found = self.nearest_lane(x, y)
        return 0.0 if found is None else found[2]


def box_corners(box):
    """SimBox → 四个角点。box 的 x/y 是几何中心。"""
    cx, cy = box.get("x", 0.0), box.get("y", 0.0)
    th = box.get("theta", 0.0)
    hl, hw = 0.5 * box.get("length", 0.0), 0.5 * box.get("width", 0.0)
    c, s = math.cos(th), math.sin(th)
    return [(cx + c * dx - s * dy, cy + s * dx + c * dy)
            for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def box_clearance(a, b):
    """两个 OBB 的净距，重叠时为负。

    取各分离轴上间隙的最大值：不重叠时是真实距离的下界（最近特征为顶点时偏
    小），重叠时等于最小穿透深度的相反数。偏保守，不会漏报。
    """
    pa, pb = box_corners(a), box_corners(b)
    best = -float("inf")
    for poly in (pa, pb):
        n = len(poly)
        for i in range(n):
            ex = poly[(i + 1) % n][0] - poly[i][0]
            ey = poly[(i + 1) % n][1] - poly[i][1]
            norm = math.hypot(ex, ey)
            if norm < 1e-9:
                continue
            ax, ay = ey / norm, -ex / norm
            amin = min(ax * p[0] + ay * p[1] for p in pa)
            amax = max(ax * p[0] + ay * p[1] for p in pa)
            bmin = min(ax * p[0] + ay * p[1] for p in pb)
            bmax = max(ax * p[0] + ay * p[1] for p in pb)
            best = max(best, max(bmin - amax, amin - bmax))
    return best

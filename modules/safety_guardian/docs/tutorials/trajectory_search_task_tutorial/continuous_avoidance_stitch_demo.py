#!/usr/bin/env python3
"""Continuous avoidance demo: ref_line offset + platoon main-plan collision.

Layout:
  [0,0] Frenet          [0,1] Cartesian
  [1,0] Main-plan vs obs collision (under Frenet)
  [1,1] Cartesian twin for main-plan collision

- Safety plan: quintic offset from ref_line (l=0), stitch @ t+0.1s
- Lead vehicle: time headway 1.5s on ref_line
- Main function plan: quintic connecting ego → lead (follow)
- Collision panel: whether main plan hits the squeezing obstacle

Run:
  python3 continuous_avoidance_stitch_demo.py
  python3 continuous_avoidance_stitch_demo.py --save avoidance.gif
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import animation
from matplotlib.patches import Polygon


# ---------------------------------------------------------------------------
# Vehicle / road geometry
# ---------------------------------------------------------------------------

EGO_LENGTH = 5.0
EGO_WIDTH = 2.2
OBS_LENGTH = 4.8
OBS_WIDTH = 2.0
EGO_LATERAL_INFLATE_M = 0.5  # ego expand ±0.5m in l for collision
LEAD_LENGTH = 5.0
LEAD_WIDTH = 2.2

LANE_HALF = 1.75
ROAD_HALF = 3.7
CURVE_RADIUS_M = 80.0
ROAD_S_MAX = 220.0

DT = 0.1
HORIZON_SEC = 6.0
CYCLE = DT
TIME_HEADWAY_SEC = 1.5

CLEARANCE_M = 0.8
SQUEEZE_RATE_MPS = 0.45
MAX_TARGET_RATE_MPS = 0.20
HARD_REPLAN_LAT_ERR_M = 1.2
# Yellow-box relative pose vs ego: ahead in s, body clear / inflate touching.
OBS_S_OFFSET_M = 3.3
OBS_L_INIT = -2.15
OBS_SQUEEZE_TOTAL_M = 2.0
OBS_L_MAX = OBS_L_INIT + OBS_SQUEEZE_TOTAL_M  # -0.15

RAMP_S_MIN_M = 20.0
RAMP_S_MAX_M = 45.0
RAMP_S_PER_LAT_M = 10.0


def vehicle_corners(x: float, y: float, yaw: float, length: float,
                    width: float) -> np.ndarray:
  half_l_f = length * 0.7
  half_l_r = length * 0.3
  half_w = width * 0.5
  local = np.array([
      [half_l_f, half_w],
      [half_l_f, -half_w],
      [-half_l_r, -half_w],
      [-half_l_r, half_w],
  ])
  c, s = math.cos(yaw), math.sin(yaw)
  rot = np.array([[c, -s], [s, c]])
  return local @ rot.T + np.array([x, y])


def frenet_vehicle_corners(s: float, l: float, length: float,
                           width: float) -> np.ndarray:
  half_l_f = length * 0.7
  half_l_r = length * 0.3
  half_w = width * 0.5
  return np.array([
      [s + half_l_f, l + half_w],
      [s + half_l_f, l - half_w],
      [s - half_l_r, l - half_w],
      [s - half_l_r, l + half_w],
  ])


def aabb_overlap(a: np.ndarray, b: np.ndarray) -> bool:
  """Axis-aligned overlap for Frenet boxes (s,l)."""
  a_min = a.min(axis=0)
  a_max = a.max(axis=0)
  b_min = b.min(axis=0)
  b_max = b.max(axis=0)
  return (a_min[0] <= b_max[0] and a_max[0] >= b_min[0] and
          a_min[1] <= b_max[1] and a_max[1] >= b_min[1])


# ---------------------------------------------------------------------------
# Curved reference line
# ---------------------------------------------------------------------------

@dataclass
class RefPose:
  s: float
  x: float
  y: float
  yaw: float
  nx: float
  ny: float


def ref_pose(s: float, radius: float = CURVE_RADIUS_M) -> RefPose:
  theta = s / radius
  x = radius * math.sin(theta)
  y = radius * (1.0 - math.cos(theta))
  yaw = theta
  nx = -math.sin(theta)
  ny = math.cos(theta)
  return RefPose(s=s, x=x, y=y, yaw=yaw, nx=nx, ny=ny)


def frenet_to_xy(s: float, l: float,
                 radius: float = CURVE_RADIUS_M) -> Tuple[float, float, float]:
  pose = ref_pose(s, radius)
  return pose.x + l * pose.nx, pose.y + l * pose.ny, pose.yaw


def sample_offset_polyline(l: float, s_max: float = ROAD_S_MAX,
                           ds: float = 1.0) -> np.ndarray:
  ss = np.arange(0.0, s_max + ds, ds)
  pts = np.zeros((len(ss), 2))
  for i, s in enumerate(ss):
    x, y, _ = frenet_to_xy(float(s), l)
    pts[i] = (x, y)
  return pts


def sample_ref_line_sl(s0: float, s1: float, ds: float = 1.0) -> np.ndarray:
  """ref_line in Frenet: l ≡ 0."""
  if s1 < s0:
    s0, s1 = s1, s0
  ss = np.arange(s0, s1 + ds, ds)
  return np.column_stack([ss, np.zeros_like(ss)])


# ---------------------------------------------------------------------------
# Quintic helpers
# ---------------------------------------------------------------------------

@dataclass
class TrajPoint:
  t: float
  s: float
  l: float
  x: float
  y: float
  yaw: float
  v: float
  dl_ds: float = 0.0
  ddl_ds2: float = 0.0


@dataclass
class QuinticLateral:
  s0: float
  length: float
  b: Tuple[float, float, float, float, float, float] = (0, 0, 0, 0, 0, 0)
  target_l: float = 0.0


@dataclass
class CommittedPlan:
  points: List[TrajPoint] = field(default_factory=list)
  target_offset_m: float = 0.0
  quintic: Optional[QuinticLateral] = None
  create_time: float = 0.0


def interpolate_at_time(points: List[TrajPoint],
                        query_t: float) -> Optional[TrajPoint]:
  if not points:
    return None
  if query_t <= points[0].t:
    return points[0]
  if query_t >= points[-1].t:
    return points[-1]
  for i in range(1, len(points)):
    a, bpt = points[i - 1], points[i]
    if a.t <= query_t <= bpt.t:
      u = 0.0 if bpt.t <= a.t else (query_t - a.t) / (bpt.t - a.t)
      s = a.s + u * (bpt.s - a.s)
      l = a.l + u * (bpt.l - a.l)
      dl = a.dl_ds + u * (bpt.dl_ds - a.dl_ds)
      ddl = a.ddl_ds2 + u * (bpt.ddl_ds2 - a.ddl_ds2)
      x, y, yaw = frenet_to_xy(s, l)
      return TrajPoint(
          t=query_t, s=s, l=l, x=x, y=y, yaw=yaw,
          v=a.v + u * (bpt.v - a.v), dl_ds=dl, ddl_ds2=ddl)
  return points[-1]


def lateral_ramp_s(delta_l: float) -> float:
  return float(np.clip(abs(delta_l) * RAMP_S_PER_LAT_M + 1e-6,
                       RAMP_S_MIN_M, RAMP_S_MAX_M))


def fit_quintic_lateral(l0: float, dl0: float, ddl0: float,
                        l1: float, dl1: float, ddl1: float,
                        length_s: float) -> QuinticLateral:
  s_len = max(length_s, 1e-3)
  b0 = l0
  b1 = dl0 * s_len
  b2 = 0.5 * ddl0 * s_len * s_len
  rhs0 = l1 - b0 - b1 - b2
  rhs1 = dl1 * s_len - b1 - 2.0 * b2
  rhs2 = ddl1 * s_len * s_len - 2.0 * b2
  mat = np.array([
      [1.0, 1.0, 1.0],
      [3.0, 4.0, 5.0],
      [6.0, 12.0, 20.0],
  ], dtype=float)
  b345 = np.linalg.solve(mat, np.array([rhs0, rhs1, rhs2], dtype=float))
  b = (float(b0), float(b1), float(b2), float(b345[0]), float(b345[1]),
       float(b345[2]))
  return QuinticLateral(s0=0.0, length=s_len, b=b, target_l=l1)


def eval_quintic(seg: QuinticLateral, s: float) -> Tuple[float, float, float]:
  s_len = max(seg.length, 1e-3)
  x = s - seg.s0
  if x <= 0.0:
    b0, b1, b2 = seg.b[0], seg.b[1], seg.b[2]
    return b0, b1 / s_len, 2.0 * b2 / (s_len * s_len)
  if x >= s_len:
    return seg.target_l, 0.0, 0.0
  p = x / s_len
  b0, b1, b2, b3, b4, b5 = seg.b
  l = b0 + b1 * p + b2 * p * p + b3 * p**3 + b4 * p**4 + b5 * p**5
  dl_dp = b1 + 2 * b2 * p + 3 * b3 * p * p + 4 * b4 * p**3 + 5 * b5 * p**4
  d2l_dp2 = 2 * b2 + 6 * b3 * p + 12 * b4 * p * p + 20 * b5 * p**3
  return l, dl_dp / s_len, d2l_dp2 / (s_len * s_len)


def make_quintic_to_offset(s0: float, l0: float, dl0: float, ddl0: float,
                           target_l: float) -> QuinticLateral:
  length = lateral_ramp_s(target_l - l0)
  if abs(target_l - l0) < 1e-3 and abs(dl0) < 1e-3 and abs(ddl0) < 1e-3:
    length = max(RAMP_S_MIN_M * 0.5, 5.0)
  seg = fit_quintic_lateral(l0, dl0, ddl0, target_l, 0.0, 0.0, length)
  seg.s0 = s0
  seg.target_l = target_l
  return seg


def build_plan_from_quintic(start_s: float, start_l: float, start_t: float,
                            speed: float, quintic: QuinticLateral,
                            horizon_sec: float,
                            dt: float) -> List[TrajPoint]:
  n = max(2, int(horizon_sec / dt) + 1)
  pts: List[TrajPoint] = []
  for i in range(n):
    t = start_t + i * dt
    s = start_s + speed * i * dt
    l, dl, ddl = eval_quintic(quintic, s)
    if i == 0:
      l = start_l
    x, y, yaw = frenet_to_xy(s, l)
    pts.append(TrajPoint(t=t, s=s, l=l, x=x, y=y, yaw=yaw, v=speed,
                         dl_ds=dl, ddl_ds2=ddl))
  return pts


def build_curve_path(start_s: float, start_l: float, start_t: float,
                     speed: float, target_l: float, horizon_sec: float,
                     dt: float) -> Tuple[List[TrajPoint], QuinticLateral]:
  quintic = make_quintic_to_offset(start_s, start_l, 0.0, 0.0, target_l)
  pts = build_plan_from_quintic(start_s, start_l, start_t, speed, quintic,
                                horizon_sec, dt)
  return pts, quintic


def required_offset_for_obstacle(ego_l: float, obs_l: float, obs_half_w: float,
                                 ego_half_w: float, clearance: float) -> float:
  raw = obs_l + obs_half_w + clearance + ego_half_w
  return float(np.clip(max(ego_l, raw), -LANE_HALF,
                       ROAD_HALF - ego_half_w - 0.2))


def build_main_function_plan(ego_s: float, ego_l: float, ego_dl: float,
                             ego_ddl: float, ego_t: float, ego_v: float,
                             lead_s: float, lead_l: float,
                             dt: float) -> Tuple[List[TrajPoint], QuinticLateral]:
  """Main function: quintic lateral connect ego → lead on [ego_s, lead_s]."""
  delta_s = max(lead_s - ego_s, 1.0)
  # Use span-to-lead as quintic length (path along ref_line s).
  seg = fit_quintic_lateral(ego_l, ego_dl, ego_ddl, lead_l, 0.0, 0.0, delta_s)
  seg.s0 = ego_s
  seg.target_l = lead_l
  n = max(2, int(delta_s / max(ego_v * dt, 0.5)) + 1)
  n = min(n, 80)
  pts: List[TrajPoint] = []
  for i in range(n):
    u = i / (n - 1)
    s = ego_s + u * delta_s
    l, dl, ddl = eval_quintic(seg, s)
    if i == 0:
      l = ego_l
    x, y, yaw = frenet_to_xy(s, l)
    t = ego_t + (s - ego_s) / max(ego_v, 1e-3)
    pts.append(TrajPoint(t=t, s=s, l=l, x=x, y=y, yaw=yaw, v=ego_v,
                         dl_ds=dl, ddl_ds2=ddl))
  return pts, seg


def ego_collision_width() -> float:
  """Ego width after ±lateral inflate."""
  return EGO_WIDTH + 2.0 * EGO_LATERAL_INFLATE_M


def ego_inflate_hits_obstacle(ego_s: float, ego_l: float,
                              obs_s: float, obs_l: float) -> bool:
  """True if ego ±lateral-inflate AABB overlaps obstacle body."""
  ego_box = frenet_vehicle_corners(
      ego_s, ego_l, EGO_LENGTH, ego_collision_width())
  obs_box = frenet_vehicle_corners(obs_s, obs_l, OBS_LENGTH, OBS_WIDTH)
  return aabb_overlap(ego_box, obs_box)


def collide_main_plan_with_obstacle(
    main_plan: List[TrajPoint],
    t_now: float,
    obs_s_now: float,
    obs_l_now: float,
    obs_v: float,
) -> Tuple[bool, List[Tuple[float, float]], List[Tuple[float, float]]]:
  """Time-synchronized collision along main plan (not vs obstacle's now pose).

  For each plan sample at time t:
    ego pose := plan point (s,l) at t  (with ±0.5m lateral inflate)
    obs pose := constant-velocity predict from (obs_s_now, obs_l_now) to t
  Then AABB-overlap at that same t.
  """
  hit_sl: List[Tuple[float, float]] = []
  hit_xy: List[Tuple[float, float]] = []
  for p in main_plan:
    dt = max(0.0, p.t - t_now)
    obs_s_t = obs_s_now + obs_v * dt
    obs_l_t = obs_l_now  # hold lateral over the horizon
    ego_box = frenet_vehicle_corners(
        p.s, p.l, EGO_LENGTH, ego_collision_width())
    obs_box = frenet_vehicle_corners(
        obs_s_t, obs_l_t, OBS_LENGTH, OBS_WIDTH)
    if aabb_overlap(ego_box, obs_box):
      hit_sl.append((p.s, p.l))
      hit_xy.append((p.x, p.y))
  return len(hit_sl) > 0, hit_sl, hit_xy


# ---------------------------------------------------------------------------
# Scenario
# ---------------------------------------------------------------------------

@dataclass
class WorldState:
  time: float = 0.0
  ego_s: float = 0.0
  ego_l: float = 0.0
  ego_v: float = 12.0
  obs_s: float = OBS_S_OFFSET_M  # yellow-box: ahead of ego rear-axle
  # Body clear of ego, inflate touching at start.
  obs_l: float = OBS_L_INIT
  obs_v: float = 12.0
  lead_s: float = 0.0
  lead_l: float = 0.0
  lead_v: float = 12.0
  committed: CommittedPlan = field(default_factory=CommittedPlan)
  main_plan: List[TrajPoint] = field(default_factory=list)
  collision: bool = False
  collision_sl: List[Tuple[float, float]] = field(default_factory=list)
  collision_xy: List[Tuple[float, float]] = field(default_factory=list)
  history_ego_sl: List[Tuple[float, float]] = field(default_factory=list)
  history_obs_sl: List[Tuple[float, float]] = field(default_factory=list)
  history_ego_xy: List[Tuple[float, float]] = field(default_factory=list)
  history_obs_xy: List[Tuple[float, float]] = field(default_factory=list)

  @property
  def ego_xy_yaw(self) -> Tuple[float, float, float]:
    return frenet_to_xy(self.ego_s, self.ego_l)

  @property
  def obs_xy_yaw(self) -> Tuple[float, float, float]:
    return frenet_to_xy(self.obs_s, self.obs_l)

  @property
  def lead_xy_yaw(self) -> Tuple[float, float, float]:
    return frenet_to_xy(self.lead_s, self.lead_l)


STEP_LEGEND = (
    "Steps (each cycle):\n"
    "  0. ref_line   road centerline l=0 (offset base, not prev plan)\n"
    "  1. Squeeze    obs +l up to +2.0m (scripted)\n"
    "  2. Safety     sticky only rises while ego-inflate hits obs\n"
    "  3. Lead       s_lead = s_ego + v·1.5s (time headway)\n"
    "  4. Main plan  quintic ego→lead; per-time collision vs CV obs\n"
    "  5. Track      ego := safety plan[0] (stitch)"
)


def step_world(state: WorldState) -> str:
  ego_l0 = state.ego_l
  ego_s0 = state.ego_s
  obs_l0 = state.obs_l
  prev_plan = list(state.committed.points)
  prev_target = state.committed.target_offset_m
  prev_quintic = state.committed.quintic

  # 1) Yellow-box station; obs squeezes +l by +2.0m (scripted, not gated).
  state.obs_s = state.ego_s + OBS_S_OFFSET_M
  state.obs_v = state.ego_v
  if state.obs_l < OBS_L_MAX - 1e-9:
    state.obs_l = min(OBS_L_MAX, state.obs_l + SQUEEZE_RATE_MPS * DT)

  ego_half_w = EGO_WIDTH * 0.5
  obs_half_w = OBS_WIDTH * 0.5
  body_gap_before = (state.ego_l - ego_half_w) - (state.obs_l + obs_half_w)
  inflate_hit = ego_inflate_hits_obstacle(
      state.ego_s, state.ego_l, state.obs_s, state.obs_l)

  # 2) Safety sticky: chase clearance target only while ego-inflate hits obs;
  #    once inflate clears, freeze lateral bias (do not keep increasing).
  preview_sec = 12.0 / max(state.ego_v, 1.0)
  pred_obs_l = min(OBS_L_MAX, state.obs_l + SQUEEZE_RATE_MPS * preview_sec)
  raw_target = pred_obs_l + obs_half_w + CLEARANCE_M + ego_half_w
  target_offset = float(np.clip(max(state.ego_l, raw_target), -LANE_HALF,
                                ROAD_HALF - ego_half_w - 0.2))

  # Stitch safety plan @ t+dt
  stitch_t = state.time + CYCLE
  stitch_from_plan = interpolate_at_time(prev_plan, stitch_t)
  hard_replan = False
  if stitch_from_plan is None:
    hard_replan = True
    stitch_mode = "hard replan"
    stitch = TrajPoint(t=state.time, s=state.ego_s, l=state.ego_l,
                       x=0, y=0, yaw=0, v=state.ego_v)
    x, y, yaw = frenet_to_xy(stitch.s, stitch.l)
    stitch.x, stitch.y, stitch.yaw = x, y, yaw
  elif abs(stitch_from_plan.l - state.ego_l) > HARD_REPLAN_LAT_ERR_M:
    hard_replan = True
    stitch_mode = "hard replan (lat err)"
    stitch = TrajPoint(t=state.time, s=state.ego_s, l=state.ego_l,
                       x=0, y=0, yaw=0, v=state.ego_v)
    x, y, yaw = frenet_to_xy(stitch.s, stitch.l)
    stitch.x, stitch.y, stitch.yaw = x, y, yaw
  else:
    stitch = stitch_from_plan
    if prev_quintic is not None:
      _, dl, ddl = eval_quintic(prev_quintic, stitch.s)
      stitch.dl_ds, stitch.ddl_ds2 = dl, ddl
    stitch_mode = f"stitch safety @ t+{CYCLE:.1f}s"

  if inflate_hit:
    catch_up = MAX_TARGET_RATE_MPS
    if body_gap_before < CLEARANCE_M:
      catch_up = max(catch_up, SQUEEZE_RATE_MPS + 0.90)
    if prev_plan:
      max_delta = catch_up * DT
      delta = float(np.clip(target_offset - prev_target, -max_delta, max_delta))
      sticky = prev_target + delta
    else:
      max_delta = 0.0
      delta = target_offset - prev_target
      sticky = target_offset
  else:
    # Inflate clear → stop raising planned lateral offset.
    sticky = prev_target
    max_delta = 0.0
    delta = 0.0

  if hard_replan:
    l0, dl0, ddl0 = stitch.l, 0.0, 0.0
  else:
    l0, dl0, ddl0 = stitch.l, stitch.dl_ds, stitch.ddl_ds2

  # Safety: quintic offset relative to ref_line toward sticky l
  g_quintic = make_quintic_to_offset(stitch.s, l0, dl0, ddl0, sticky)
  g_plan = build_plan_from_quintic(
      stitch.s, stitch.l, stitch.t, state.ego_v, g_quintic, HORIZON_SEC, DT)
  state.committed = CommittedPlan(
      points=g_plan, target_offset_m=sticky, quintic=g_quintic,
      create_time=state.time)

  # Track safety stitch
  follow = g_plan[0]
  state.ego_s = follow.s
  state.ego_l = follow.l
  state.ego_v = follow.v
  state.time = follow.t
  # Keep yellow-box longitudinal offset vs ego.
  state.obs_s = state.ego_s + OBS_S_OFFSET_M
  state.obs_v = state.ego_v

  # 3) Lead vehicle: 1.5s time headway on ref_line
  state.lead_v = state.ego_v
  state.lead_l = 0.0  # on ref_line
  state.lead_s = state.ego_s + state.ego_v * TIME_HEADWAY_SEC

  # 4) Main function plan: quintic ego → lead; collision vs obs
  ego_dl = follow.dl_ds
  ego_ddl = follow.ddl_ds2
  main_plan, main_q = build_main_function_plan(
      state.ego_s, state.ego_l, ego_dl, ego_ddl, state.time, state.ego_v,
      state.lead_s, state.lead_l, DT)
  state.main_plan = main_plan
  hit, hit_sl, hit_xy = collide_main_plan_with_obstacle(
      main_plan, state.time, state.obs_s, state.obs_l, state.obs_v)
  state.collision = hit
  state.collision_sl = hit_sl
  state.collision_xy = hit_xy

  ex, ey, _ = state.ego_xy_yaw
  ox, oy, _ = state.obs_xy_yaw
  state.history_ego_sl.append((state.ego_s, state.ego_l))
  state.history_obs_sl.append((state.obs_s, state.obs_l))
  state.history_ego_xy.append((ex, ey))
  state.history_obs_xy.append((ox, oy))

  body_gap_after = (state.ego_l - ego_half_w) - (state.obs_l + obs_half_w)
  gap_s = state.lead_s - state.ego_s

  calc = (
      f"{STEP_LEGEND}\n"
      f"----------------------------------------------------------------\n"
      f"[0] ref_line  l=0  (safety/main offset base)\n"
      f"[1] squeeze   obs.l {obs_l0:+.3f}→{state.obs_l:+.3f}"
      f"  gap_body={body_gap_after:+.3f}m\n"
      f"[2] safety  sticky={sticky:+.3f} (from ref_line)"
      f"  inflate={'HIT' if inflate_hit else 'clear→freeze'}"
      f"  {stitch_mode}  quintic_len={g_quintic.length:.1f}m\n"
      f"              start (l,l',l'')=({l0:+.3f},{dl0:+.4f},{ddl0:+.4f})"
      f" → (sticky,0,0)\n"
      f"[3] lead      headway={TIME_HEADWAY_SEC:.1f}s"
      f"  s_lead=s_ego+v·τ → {state.lead_s:.1f}"
      f"  Δs={gap_s:.1f}m  l_lead=0\n"
      f"[4] main plan quintic ego→lead over Δs={main_q.length:.1f}m\n"
      f"              ego lateral inflate ±{EGO_LATERAL_INFLATE_M:.1f}m"
      f"  (w={ego_collision_width():.1f}m)\n"
      f"              timed collision (per plan t vs CV obs) = {hit}"
      f"  hit_points={len(hit_sl)}\n"
      f"[5] track     ego ({ego_s0:.1f},{ego_l0:+.3f})"
      f" → ({state.ego_s:.1f},{state.ego_l:+.3f})"
  )
  return calc


# ---------------------------------------------------------------------------
# Animation
# ---------------------------------------------------------------------------

def run_animation(save_path: Optional[str], frames: int, fps: int) -> None:
  state = WorldState()
  init_target = required_offset_for_obstacle(
      state.ego_l, state.obs_l, OBS_WIDTH * 0.5, EGO_WIDTH * 0.5, CLEARANCE_M)
  init_points, init_q = build_curve_path(
      state.ego_s, state.ego_l, 0.0, state.ego_v, init_target, HORIZON_SEC, DT)
  state.committed = CommittedPlan(
      points=init_points, target_offset_m=init_target, quintic=init_q)

  snapshots = []
  for _ in range(frames):
    step_world(state)
    ex, ey, eyaw = state.ego_xy_yaw
    ox, oy, oyaw = state.obs_xy_yaw
    lx, ly, lyaw = state.lead_xy_yaw
    es, ee = state.ego_s, state.lead_s
    ref_sl = sample_ref_line_sl(es - 10.0, ee + 15.0, ds=1.0)
    ref_xy = np.array([frenet_to_xy(float(s), 0.0)[:2] for s in ref_sl[:, 0]])
    snapshots.append({
        "t": state.time,
        "ego_xy": (ex, ey, eyaw),
        "obs_xy": (ox, oy, oyaw),
        "lead_xy": (lx, ly, lyaw),
        "ego_sl": (state.ego_s, state.ego_l),
        "obs_sl": (state.obs_s, state.obs_l),
        "lead_sl": (state.lead_s, state.lead_l),
        "plan_xy": [(p.x, p.y) for p in state.committed.points],
        "plan_sl": [(p.s, p.l) for p in state.committed.points],
        "ref_sl": ref_sl,
        "ref_xy": ref_xy,
        "main_sl": [(p.s, p.l) for p in state.main_plan],
        "main_xy": [(p.x, p.y) for p in state.main_plan],
        "collision": state.collision,
        "hit_sl": list(state.collision_sl),
        "hit_xy": list(state.collision_xy),
        "target": state.committed.target_offset_m,
        "hist_ego_sl": list(state.history_ego_sl),
        "hist_obs_sl": list(state.history_obs_sl),
        "hist_ego_xy": list(state.history_ego_xy),
        "hist_obs_xy": list(state.history_obs_xy),
    })

  fig = plt.figure(figsize=(14, 8.5))
  gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 1.0], hspace=0.30,
                        wspace=0.22)
  ax_f = fig.add_subplot(gs[0, 0])
  ax_c = fig.add_subplot(gs[0, 1])
  ax_m = fig.add_subplot(gs[1, 0])  # below Frenet: main-plan collision
  ax_m2 = fig.add_subplot(gs[1, 1])  # cartesian twin for main-plan collision

  # ----- Frenet -----
  ax_f.set_aspect("equal")
  ax_f.set_title("Frenet  (safety offset from ref_line)")
  ax_f.set_xlabel("s [m]")
  ax_f.set_ylabel("l [m]")
  ax_f.axhline(0.0, color="#888888", lw=1.0, ls=":")
  ax_f.axhline(ROAD_HALF, color="#555555", lw=2)
  ax_f.axhline(-ROAD_HALF, color="#555555", lw=2)
  ax_f.axhline(LANE_HALF, color="#aaaaaa", lw=0.8, ls=":")
  ax_f.axhline(-LANE_HALF, color="#aaaaaa", lw=0.8, ls=":")
  ax_f.fill_between([-20, ROAD_S_MAX + 20], ROAD_HALF, 6, color="#e8e8e8")
  ax_f.fill_between([-20, ROAD_S_MAX + 20], -6, -ROAD_HALF, color="#e8e8e8")
  ax_f.grid(True, alpha=0.25)

  ego_f = Polygon([[0, 0]], closed=True, facecolor="#2f6fed",
                  edgecolor="#103a8c", alpha=0.9, label="ego", zorder=4)
  obs_f = Polygon([[0, 0]], closed=True, facecolor="#e24a3b",
                  edgecolor="#7a1510", alpha=0.9, label="right obs", zorder=4)
  lead_f = Polygon([[0, 0]], closed=True, facecolor="#f0a500",
                   edgecolor="#8a5a00", alpha=0.9, label="lead (τ=1.5s)",
                   zorder=4)
  plan_f, = ax_f.plot([], [], color="#1bbf5c", lw=2.5, label="safety plan",
                      zorder=3)
  ref_f, = ax_f.plot([], [], color="#555555", lw=2.0, ls="--",
                     label="ref_line (l=0)", zorder=2)
  main_f, = ax_f.plot([], [], color="#9b59b6", lw=2.0, label="main plan",
                      zorder=3)
  stitch_f = ax_f.scatter([], [], s=50, c="#ff9900", zorder=5, label="stitch")
  target_f = ax_f.axhline(0.0, color="#1bbf5c", lw=1.0, ls="--", alpha=0.7,
                          label="sticky target_l")
  for p in (ego_f, obs_f, lead_f):
    ax_f.add_patch(p)
  ax_f.legend(loc="upper right", fontsize=7)

  # ----- Cartesian -----
  ax_c.set_aspect("equal")
  ax_c.set_title(f"Cartesian  (R={CURVE_RADIUS_M:.0f}m)")
  ax_c.set_xlabel("x [m]")
  ax_c.set_ylabel("y [m]")
  center = sample_offset_polyline(0.0)
  left_bound = sample_offset_polyline(ROAD_HALF)
  right_bound = sample_offset_polyline(-ROAD_HALF)
  ax_c.plot(center[:, 0], center[:, 1], color="#555555", lw=1.2, ls="--",
            label="ref_line")
  ax_c.plot(left_bound[:, 0], left_bound[:, 1], color="#555555", lw=2)
  ax_c.plot(right_bound[:, 0], right_bound[:, 1], color="#555555", lw=2)
  ax_c.add_patch(Polygon(np.vstack([left_bound, right_bound[::-1]]),
                         closed=True, facecolor="#f0f0f0", edgecolor="none",
                         zorder=0))
  ego_c = Polygon([[0, 0]], closed=True, facecolor="#2f6fed",
                  edgecolor="#103a8c", alpha=0.9, label="ego", zorder=4)
  obs_c = Polygon([[0, 0]], closed=True, facecolor="#e24a3b",
                  edgecolor="#7a1510", alpha=0.9, label="right obs", zorder=4)
  lead_c = Polygon([[0, 0]], closed=True, facecolor="#f0a500",
                   edgecolor="#8a5a00", alpha=0.9, label="lead", zorder=4)
  plan_c, = ax_c.plot([], [], color="#1bbf5c", lw=2.5, label="safety plan",
                      zorder=3)
  main_c, = ax_c.plot([], [], color="#9b59b6", lw=2.0, label="main plan",
                      zorder=3)
  stitch_c = ax_c.scatter([], [], s=50, c="#ff9900", zorder=5)
  for p in (ego_c, obs_c, lead_c):
    ax_c.add_patch(p)
  ax_c.legend(loc="upper left", fontsize=7)

  # ----- Main-plan collision under Frenet (subplot 2,1) -----
  ax_m.set_aspect("equal")
  ax_m.set_title(
      "Main plan vs obs (Frenet) — per-time collision (not current pose)")
  ax_m.set_xlabel("s [m]")
  ax_m.set_ylabel("l [m]")
  ax_m.axhline(0.0, color="#555555", lw=1.5, ls="--", label="ref_line")
  ax_m.axhline(ROAD_HALF, color="#555555", lw=1.5)
  ax_m.axhline(-ROAD_HALF, color="#555555", lw=1.5)
  ax_m.grid(True, alpha=0.25)
  ego_m = Polygon([[0, 0]], closed=True, facecolor="#2f6fed",
                  edgecolor="#103a8c", alpha=0.85, zorder=4)
  ego_m_inf = Polygon([[0, 0]], closed=True, facecolor="none",
                      edgecolor="#2f6fed", linestyle="--", linewidth=1.8,
                      alpha=0.95, zorder=5, label="ego ±0.5m inflate")
  obs_m = Polygon([[0, 0]], closed=True, facecolor="#e24a3b",
                  edgecolor="#7a1510", alpha=0.85, zorder=4)
  lead_m = Polygon([[0, 0]], closed=True, facecolor="#f0a500",
                   edgecolor="#8a5a00", alpha=0.85, zorder=4)
  main_m, = ax_m.plot([], [], color="#9b59b6", lw=2.5, label="main plan",
                      zorder=3)
  hit_m = ax_m.scatter([], [], s=60, c="#c0392b", marker="x", linewidths=2,
                       zorder=6, label="collision point")
  status_m = ax_m.text(0.02, 0.98, "", transform=ax_m.transAxes, va="top",
                       fontsize=10,
                       bbox=dict(boxstyle="round", facecolor="white",
                                 alpha=0.9))
  for p in (ego_m, ego_m_inf, obs_m, lead_m):
    ax_m.add_patch(p)
  ax_m.legend(loc="lower right", fontsize=7)

  ax_m2.set_aspect("equal")
  ax_m2.set_title("Main plan vs obs (Cartesian) — per-time collision")
  ax_m2.set_xlabel("x [m]")
  ax_m2.set_ylabel("y [m]")
  ax_m2.plot(center[:, 0], center[:, 1], color="#555555", lw=1.0, ls="--")
  ego_m2 = Polygon([[0, 0]], closed=True, facecolor="#2f6fed",
                   edgecolor="#103a8c", alpha=0.85, zorder=4)
  ego_m2_inf = Polygon([[0, 0]], closed=True, facecolor="none",
                       edgecolor="#2f6fed", linestyle="--", linewidth=1.8,
                       alpha=0.95, zorder=5, label="ego ±0.5m inflate")
  obs_m2 = Polygon([[0, 0]], closed=True, facecolor="#e24a3b",
                   edgecolor="#7a1510", alpha=0.85, zorder=4)
  lead_m2 = Polygon([[0, 0]], closed=True, facecolor="#f0a500",
                    edgecolor="#8a5a00", alpha=0.85, zorder=4)
  main_m2, = ax_m2.plot([], [], color="#9b59b6", lw=2.5, label="main plan")
  hit_m2 = ax_m2.scatter([], [], s=60, c="#c0392b", marker="x", linewidths=2,
                         zorder=6, label="collision point")
  for p in (ego_m2, ego_m2_inf, obs_m2, lead_m2):
    ax_m2.add_patch(p)
  ax_m2.legend(loc="upper left", fontsize=7)

  view_span = 55.0

  def update(i: int):
    snap = snapshots[i]
    es, el = snap["ego_sl"]
    os_, ol = snap["obs_sl"]
    ls, ll = snap["lead_sl"]
    ex, ey, eyaw = snap["ego_xy"]
    ox, oy, oyaw = snap["obs_xy"]
    lx, ly, lyaw = snap["lead_xy"]

    # Frenet top
    ego_f.set_xy(frenet_vehicle_corners(es, el, EGO_LENGTH, EGO_WIDTH))
    obs_f.set_xy(frenet_vehicle_corners(os_, ol, OBS_LENGTH, OBS_WIDTH))
    lead_f.set_xy(frenet_vehicle_corners(ls, ll, LEAD_LENGTH, LEAD_WIDTH))
    plan_sl = np.asarray(snap["plan_sl"])
    ref_sl = np.asarray(snap["ref_sl"])
    main_sl = np.asarray(snap["main_sl"])
    if len(plan_sl):
      plan_f.set_data(plan_sl[:, 0], plan_sl[:, 1])
      stitch_f.set_offsets([plan_sl[0]])
    if len(ref_sl):
      ref_f.set_data(ref_sl[:, 0], ref_sl[:, 1])
    if len(main_sl):
      main_f.set_data(main_sl[:, 0], main_sl[:, 1])
    target_f.set_ydata([snap["target"], snap["target"]])
    l_half = ROAD_HALF + 2.0
    s_span = 70.0
    ax_f.set_xlim(es - 0.2 * s_span, es + 0.8 * s_span)
    ax_f.set_ylim(-l_half, l_half)

    # Cartesian top
    ego_c.set_xy(vehicle_corners(ex, ey, eyaw, EGO_LENGTH, EGO_WIDTH))
    obs_c.set_xy(vehicle_corners(ox, oy, oyaw, OBS_LENGTH, OBS_WIDTH))
    lead_c.set_xy(vehicle_corners(lx, ly, lyaw, LEAD_LENGTH, LEAD_WIDTH))
    plan_xy = np.asarray(snap["plan_xy"])
    main_xy = np.asarray(snap["main_xy"])
    if len(plan_xy):
      plan_c.set_data(plan_xy[:, 0], plan_xy[:, 1])
      stitch_c.set_offsets([plan_xy[0]])
    if len(main_xy):
      main_c.set_data(main_xy[:, 0], main_xy[:, 1])
    c, s = math.cos(eyaw), math.sin(eyaw)
    ahead, behind, lateral = 0.55 * view_span, 0.25 * view_span, 18.0
    corners = np.array([
        [ex - behind * c - lateral * s, ey - behind * s + lateral * c],
        [ex - behind * c + lateral * s, ey - behind * s - lateral * c],
        [ex + ahead * c - lateral * s, ey + ahead * s + lateral * c],
        [ex + ahead * c + lateral * s, ey + ahead * s - lateral * c],
    ])
    ax_c.set_xlim(corners[:, 0].min(), corners[:, 0].max())
    ax_c.set_ylim(corners[:, 1].min(), corners[:, 1].max())

    # Main-plan collision panel (2,1)
    ego_m.set_xy(frenet_vehicle_corners(es, el, EGO_LENGTH, EGO_WIDTH))
    ego_m_inf.set_xy(frenet_vehicle_corners(
        es, el, EGO_LENGTH, ego_collision_width()))
    obs_m.set_xy(frenet_vehicle_corners(os_, ol, OBS_LENGTH, OBS_WIDTH))
    lead_m.set_xy(frenet_vehicle_corners(ls, ll, LEAD_LENGTH, LEAD_WIDTH))
    if len(main_sl):
      main_m.set_data(main_sl[:, 0], main_sl[:, 1])
    hits = np.asarray(snap["hit_sl"])
    if len(hits):
      hit_m.set_offsets(hits)
    else:
      hit_m.set_offsets(np.zeros((0, 2)))
    if snap["collision"]:
      status_m.set_text("COLLISION: timed ego@plan(t) ∩ obs(t)")
      status_m.set_color("#c0392b")
    else:
      status_m.set_text("OK: no timed collision along main plan")
      status_m.set_color("#1a7f37")
    ax_m.set_xlim(es - 5, max(ls + 10, es + 40))
    ax_m.set_ylim(-l_half, l_half)

    ego_m2.set_xy(vehicle_corners(ex, ey, eyaw, EGO_LENGTH, EGO_WIDTH))
    ego_m2_inf.set_xy(vehicle_corners(
        ex, ey, eyaw, EGO_LENGTH, ego_collision_width()))
    obs_m2.set_xy(vehicle_corners(ox, oy, oyaw, OBS_LENGTH, OBS_WIDTH))
    lead_m2.set_xy(vehicle_corners(lx, ly, lyaw, LEAD_LENGTH, LEAD_WIDTH))
    if len(main_xy):
      main_m2.set_data(main_xy[:, 0], main_xy[:, 1])
    hits_xy = np.asarray(snap["hit_xy"])
    if len(hits_xy):
      hit_m2.set_offsets(hits_xy)
    else:
      hit_m2.set_offsets(np.zeros((0, 2)))
    ax_m2.set_xlim(corners[:, 0].min(), corners[:, 0].max())
    ax_m2.set_ylim(corners[:, 1].min(), corners[:, 1].max())

    return ()

  anim = animation.FuncAnimation(
      fig, update, frames=len(snapshots), interval=1000 // fps, blit=False)

  if save_path:
    print(f"Saving {save_path} ...")
    if save_path.endswith(".gif"):
      anim.save(save_path, writer=animation.PillowWriter(fps=fps))
    else:
      anim.save(save_path, fps=fps)
    print("done.")
  else:
    plt.tight_layout()
    plt.show()


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--save", type=str, default="")
  parser.add_argument("--frames", type=int, default=90)
  parser.add_argument("--fps", type=int, default=10)
  args = parser.parse_args()
  run_animation(args.save or None, args.frames, args.fps)


if __name__ == "__main__":
  main()

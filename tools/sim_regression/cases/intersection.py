"""路口低速转弯：正常转弯，以及转弯中避让动静态障碍物。

intersection_turns 是开放路，自车从 s=50 起共 444m；6m/s 下约 74s 跑完，
用例时长要留在这个预算内。两个弯都是 R=30，转弯段 s∈[120,167] 与 [247,294]。
"""

from checks import (Comfort, GapStable, InteractionOccurred, LaneChanges,
                    LateralExcursion, LateralSteady, MinClearance,
                    NoPhantomBrake, PlatoonHeld)
from . import case, settle

SCEN = "intersection_turns"
KPH = 21.6
LEADER = 6.0
# 判在不在弯里。R=30 曲率 0.0333，直道 0
IN_CURVE = 0.020
OUT_CURVE = 0.005


def _enter_curve(s, timeout=60):
    s.wait_until(lambda st: s.ego_curvature() > IN_CURVE, timeout=timeout,
                 what="进入弯道")


def _exit_curve(s, timeout=60):
    s.wait_until(lambda st: s.ego_curvature() < OUT_CURVE, timeout=timeout,
                 what="驶出弯道")


def _spawn_at(s, road_s, **kw):
    """按道路绝对 s 放置。低速场景车距只有 20 多米，用相对自车的距离很容易
    正好落在领航车身上。"""
    _, ego_s, _ = s.ego_sl()
    return s.spawn(s_rel=road_s - ego_s, **kw)


def _wait_s(s, road_s, timeout=60):
    s.wait_until(lambda st: s.ego_sl()[1] > road_s, timeout=timeout,
                 what="行驶到 s=%.0f" % road_s)


@case("intersection_turn", tier="P0", scenario=SCEN,
      desc="路口低速转弯：右转 90° + 左转 90°（R=30）")
def intersection_turn(s):
    settle(s, kph=KPH, leader_mps=LEADER, settle_s=3.0)
    s.mark("measure")
    _enter_curve(s)
    _exit_curve(s)
    _enter_curve(s)
    _exit_curve(s)
    s.wait(5)
    # R=30 弯里横向偏移本来就大（空载实测 1.4m），而该指标相对最近车道中心线
    # 算、上限只有半个车道宽，弯道里接近饱和。这里主要靠净距和平稳度判。
    return [PlatoonHeld(), LaneChanges(0, 0), GapStable(max_std=5.0),
            LateralExcursion(0.0, 1.75), LateralSteady(max_tv_per_s=0.45),
            Comfort(max_decel=-2.5), MinClearance(0.5)]


@case("intersection_turn_static", tier="P0", scenario=SCEN,
      desc="转弯中避让静态障碍物")
def intersection_turn_static(s):
    settle(s, kph=KPH, leader_mps=LEADER, settle_s=3.0)
    # 趁还在进弯前放好：第一个弯是 s∈[120,167]，障碍物摆在弯中。车道 3.75m
    # 而卡车含硬间距占 2.95m，障碍物必须主要落在邻车道，否则不可通行。
    _wait_s(s, 55.0)
    s.mark("measure")
    _spawn_at(s, 145.0, lane_order=2, speed=0.0, obs_type="car",
              use_idm=False, lateral_offset=2.6)
    _enter_curve(s)
    _exit_curve(s)
    s.wait(8)
    # 紧弯里避让静态障碍时两个横向指标都没有分辨力：横向偏移顶到半车道宽的
    # 上限，变道计数量的是车身中心而编队只约束参考点不越线，压线避让会被算成
    # 变道。这里只用净距、平稳度和舒适性判。
    return [MinClearance(0.25),
            LateralSteady(max_tv_per_s=0.75),
            Comfort(max_decel=-4.5, max_jerk_p95=4.0),
            PlatoonHeld(ratio=0.9)]


@case("intersection_turn_dynamic", tier="P0", scenario=SCEN,
      desc="转弯中避让动态障碍物")
def intersection_turn_dynamic(s):
    settle(s, kph=KPH, leader_mps=LEADER, settle_s=3.0)
    _enter_curve(s)
    s.mark("measure")
    # 侧前方一辆同速车贴向自车这一侧，自车要在弯里让开它。转弯本身有内轮差，
    # 叠加横向挤压最容易出问题。放 6m（1 秒车距）再切入就不是避让而是必然冲突
    # 了，那种构型测不出东西，切入另有 cut_in / curve_cut_in 覆盖。
    side = s.spawn(lane_order=3, s_rel=12, speed=LEADER, use_idm=False)
    s.wait(1)
    s.set_offset(side, -1)
    _exit_curve(s)
    s.wait(8)
    return [InteractionOccurred(4.0), MinClearance(0.25),
            LateralExcursion(0.0, 1.85),
            LateralSteady(max_tv_per_s=0.60), NoPhantomBrake(max_events=1),
            Comfort(max_decel=-4.5, max_jerk_p95=4.5), PlatoonHeld(ratio=0.9)]

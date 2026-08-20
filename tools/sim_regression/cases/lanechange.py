"""变道相关：跟随领航车变道、领航车贴线、弯道中的复合工况。"""

from checks import (Comfort, LaneChanges, LateralExcursion, LateralSteady,
                    MinClearance, NoPhantomBrake, PlatoonHeld)
from . import case, settle


@case("leader_lane_change", tier="P0", desc="跟随领航车变道")
def leader_lane_change(s):
    settle(s)
    s.mark("measure")
    s.change_lane(s.leader()["id"], 1)
    s.wait(15)
    s.change_lane(s.leader()["id"], -1)
    s.wait(20)
    return [PlatoonHeld(ratio=0.9), LaneChanges(1, 4),
            LateralSteady(max_tv_per_s=0.60, max_sign_changes_per_10s=8.0),
            Comfort(max_decel=-3.0), MinClearance(0.4)]


@case("leader_lane_change_with_traffic", desc="侧后方有慢车时跟随领航车变道")
def leader_lane_change_with_traffic(s):
    settle(s)
    s.mark("measure")
    # 目标车道侧后方一辆比自车稍慢的车，正是当初抖动复现的构型
    oid = s.spawn(lane_order=3, s_rel=-30, speed=14.5, use_idm=False)
    s.wait(2)
    s.change_lane(s.leader()["id"], 1)
    s.wait(25)
    return [PlatoonHeld(ratio=0.9), MinClearance(0.4),
            LateralSteady(max_tv_per_s=0.60, max_sign_changes_per_10s=8.0),
            Comfort(max_decel=-3.0)]


@case("leader_off_center", desc="领航车长时间贴线行驶")
def leader_off_center(s):
    settle(s)
    s.mark("measure")
    lead = s.leader()["id"]
    s.set_offset(lead, 1)
    s.wait(20)
    s.set_offset(lead, 1)          # 回中心线
    s.wait(10)
    s.set_offset(lead, -1)
    s.wait(20)
    # 跟领航车轨迹还是跟车道中心线，两者之间不能反复横跳
    return [PlatoonHeld(), LateralSteady(max_tv_per_s=0.30),
            LateralExcursion(0.0, 1.5), LaneChanges(0, 0), NoPhantomBrake()]


@case("curve_cut_in", scenario="oval_tight", desc="弯道中被切入（R=300）")
def curve_cut_in(s):
    settle(s, kph=65, leader_mps=15.0)
    s.wait_until(lambda st: s.ego_curvature() > 0.0025,
                 timeout=150, what="进入弯道")
    oid = s.spawn(lane_order=3, s_rel=35, speed=14.5)
    s.wait(2)
    s.mark("measure")
    s.change_lane(oid, -1)
    s.wait(18)
    return [LateralExcursion(0.0, 0.8), MinClearance(0.4),
            NoPhantomBrake(max_events=1), PlatoonHeld(),
            Comfort(max_decel=-3.5, max_jerk_p95=4.2)]


@case("lane_change_in_curve", scenario="oval_tight",
      desc="弯道中跟随领航车变道（R=300）")
def lane_change_in_curve(s):
    settle(s, kph=65, leader_mps=15.0)
    s.wait_until(lambda st: s.ego_curvature() > 0.0025,
                 timeout=150, what="进入弯道")
    s.mark("measure")
    s.change_lane(s.leader()["id"], 1)
    s.wait(25)
    return [PlatoonHeld(ratio=0.9), MinClearance(0.4),
            LateralSteady(max_tv_per_s=0.70, max_sign_changes_per_10s=9.0),
            Comfort(max_decel=-3.0)]


@case("sbend_cruise", scenario="sbend_3lane", desc="连续反向弯巡航")
def sbend_cruise(s):
    settle(s, kph=65, leader_mps=15.0)
    s.wait(60)
    return [PlatoonHeld(), LateralSteady(max_tv_per_s=0.35),
            LateralExcursion(0.0, 0.8), LaneChanges(0, 0),
            Comfort(max_decel=-2.0)]


@case("traffic_soak", tier="P2", timeout=600, desc="固定种子随机车流长跑")
def traffic_soak(s):
    settle(s, kph=72, leader_mps=16.0)
    s.mark("measure")
    s.traffic(density=14.0, speed_mps=15.0)
    s.wait(300)
    return [MinClearance(0.2), PlatoonHeld(ratio=0.9),
            LateralSteady(max_tv_per_s=0.45, max_sign_changes_per_10s=10.0),
            Comfort(max_decel=-4.0)]

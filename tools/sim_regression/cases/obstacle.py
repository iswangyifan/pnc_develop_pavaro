"""静态障碍与绕行：贴让、阻断、邻车道占用、路沿挤压。"""

from checks import (Comfort, LateralExcursion, LateralSteady, MinClearance,
                    NoPhantomBrake, PlatoonHeld)
from . import case, settle


@case("static_nudge", desc="静态车压线停在本车道边缘")
def static_nudge(s):
    settle(s)
    s.mark("measure")
    # 停在左邻车道、右侧探进本车道 0.3m。车道宽 3.75 而卡车要占 2.95，
    # 障碍物再往里一点本车道就物理不可通行了，那测的是停车不是贴让。
    s.spawn(lane_order=2, s_rel=80, speed=0.0, obs_type="car",
            use_idm=False, lateral_offset=2.6)
    s.wait(30)
    return [MinClearance(0.25), LateralExcursion(0.1, 1.8),
            Comfort(max_decel=-3.5), LateralSteady(max_tv_per_s=0.35)]


@case("static_blocking", desc="OCC 横断本车道，需变道或停车")
def static_blocking(s):
    settle(s, kph=60, leader_mps=13.0)
    s.mark("measure")
    s.occ_ahead(90.0)
    s.wait(30)
    # 变道或停下都算过，只要不撞、不失控
    return [MinClearance(0.3), LateralSteady(max_tv_per_s=0.40)]


@case("nudge_with_neighbor", tier="P0", desc="本车道有障碍且邻车道被占")
def nudge_with_neighbor(s):
    settle(s)
    s.mark("measure")
    s.spawn(lane_order=2, s_rel=80, speed=0.0, obs_type="car",
            use_idm=False, lateral_offset=2.6)
    blocker = s.spawn(lane_order=3, s_rel=10, speed=16.0, use_idm=False)
    s.wait(1)
    s.set_offset(blocker, -1)
    s.wait(32)
    # 必须贴让但不能借道：横向让出量有上界
    return [MinClearance(0.25), LateralExcursion(0.05, 1.6),
            LateralSteady(max_tv_per_s=0.35), Comfort(max_decel=-3.5)]


@case("roadside_squeeze", desc="最右车道被障碍往路沿挤")
def roadside_squeeze(s):
    settle(s)
    s.mark("measure")
    # 自车在中间车道，右车道放贴左线的车，把自车往左推
    oid = s.spawn(lane_order=1, s_rel=0, speed=16.0, use_idm=False)
    s.wait(1)
    s.set_offset(oid, 1)
    s.wait(30)
    return [MinClearance(0.25), LateralExcursion(0.0, 1.2),
            LateralSteady(), NoPhantomBrake(), PlatoonHeld()]


@case("adjacent_static_worksite", desc="邻车道静态障碍，自车不应反应过度")
def adjacent_static_worksite(s):
    settle(s)
    s.mark("measure")
    for rel in (70, 85, 100):
        s.spawn(lane_order=3, s_rel=rel, speed=0.0, obs_type="car",
                use_idm=False, lateral_offset=-1.0)
    s.wait(30)
    # 障碍物边缘压在车道线上，按 lat_safety_margin 算就该让出约 1m
    return [LateralExcursion(0.0, 1.2), NoPhantomBrake(), LateralSteady(),
            MinClearance(0.3), PlatoonHeld()]

"""编队基础工况：巡航、加速、减速、目标车速变化。"""

from checks import (CameToStop, Comfort, GapStable, LaneChanges,
                    LateralExcursion, LateralSteady, MinClearance,
                    PlatoonHeld, SpeedAtEnd)
from . import case, settle


@case("platoon_cruise", tier="P0", desc="稳态跟随（含 R=500 弯道）")
def platoon_cruise(s):
    settle(s)
    s.wait(40)
    return [PlatoonHeld(), GapStable(max_std=5.0), LateralSteady(),
            LateralExcursion(0.0, 0.35), Comfort(max_decel=-1.5),
            LaneChanges(0, 0)]


@case("platoon_accel", desc="领航车 5→20 m/s 加速")
def platoon_accel(s):
    s.set_platoon_speed(80)
    s.leader_speed(5.0)
    s.wait(8)
    s.mark("measure")
    s.leader_speed(20.0)
    s.wait(35)
    return [PlatoonHeld(), GapStable(max_std=12.0, min_gap=5.0),
            LateralSteady(), Comfort(max_decel=-2.0)]


@case("platoon_decel", desc="领航车 20→8 m/s 减速")
def platoon_decel(s):
    settle(s, kph=80, leader_mps=20.0)
    s.leader_speed(8.0)
    s.wait(30)
    return [PlatoonHeld(), MinClearance(0.5, include_leader=True),
            GapStable(max_std=14.0, min_gap=3.0), LateralSteady(),
            Comfort(max_decel=-3.5)]


@case("platoon_hard_decel", desc="领航车 20→5 m/s 急减速")
def platoon_hard_decel(s):
    settle(s, kph=80, leader_mps=20.0)
    s.leader_speed(5.0)
    s.wait(30)
    return [MinClearance(0.5, include_leader=True), PlatoonHeld(ratio=0.95),
            LateralSteady(max_tv_per_s=0.35)]


@case("platoon_speed_change", desc="运行中改队列目标车速")
def platoon_speed_change(s):
    settle(s)
    s.set_platoon_speed(50)
    s.leader_speed(11.0)
    s.wait(20)
    s.set_platoon_speed(80)
    s.leader_speed(20.0)
    s.wait(25)
    return [PlatoonHeld(), LateralSteady(), Comfort(max_decel=-3.0),
            LaneChanges(0, 0)]


@case("platoon_stop_and_go", tier="P0", timeout=300,
      desc="领航车 20m/s 减速到停，再起步到 10m/s")
def platoon_stop_and_go(s):
    settle(s, kph=80, leader_mps=20.0)
    # 等车距收完再开始，否则减速段起点速度不是 20
    s.wait_until(lambda st: abs(st["ego"]["v"] - 20.0) < 0.3, timeout=60,
                 what="稳定到 20 m/s")
    s.mark("measure")
    # 仿真里领航车按 -3m/s² 减速，自车有 30m 车距，不该刹得比它更狠
    s.leader_speed(0.0)
    s.wait(30)  # 减速到停，再停一会儿
    s.leader_speed(10.0)
    s.wait(25)
    return [PlatoonHeld(), CameToStop(), SpeedAtEnd(9.0, 11.0),
            MinClearance(0.5, include_leader=True), Comfort(max_decel=-3.5),
            LateralExcursion(0.0, 0.35), LateralSteady(), LaneChanges(0, 0)]

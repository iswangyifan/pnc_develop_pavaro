"""与其他车辆的交互：切入、切出、超车、被超车、贴线并行。"""

from checks import (Comfort, InteractionOccurred, LaneChanges,
                    LateralExcursion, LateralSteady, MinClearance,
                    NoPhantomBrake, PlatoonHeld)
from geometry import box_clearance

from . import case, settle

# 感知前向 150m。慢车放到它之外，让目标自然进入视野：就地凭空生成是一个
# 感知阶跃，会激出一次与真实场景无关的强反应。
BEYOND_PERCEPTION = 170.0


@case("cut_in", tier="P0", desc="目标切入自车与领航车之间",
      known_issue="切入瞬间 EUDM 连续 12 帧产出 0 个可行未来，规划整帧失败走 "
                  "fallback，第 10 帧越过阈值触发 ESTOP 与 -6.0 m/s² 制动；"
                  "此时距切入车还有 11.9m")
def cut_in(s):
    settle(s)
    # 比自车略慢、切进 30m 处：自车该纵向让开车距，不该向另一侧躲。
    # 间距再放大就完全不构成扰动，用例会静默空转。
    oid = s.spawn(lane_order=3, s_rel=30, speed=15.0, use_idm=False)
    s.wait(2)
    s.mark("measure")
    s.change_lane(oid, -1)
    s.wait(20)
    # 阈值按"应该是多少"定，不按实测定：编队跟车距离本就该由 EUDM 保证，
    # 这种缓和切入不该逼出接近极限的减速。
    return [InteractionOccurred(20.0), LateralExcursion(0.0, 0.8),
            NoPhantomBrake(max_events=1), MinClearance(0.5), PlatoonHeld(),
            Comfort(max_decel=-3.0)]


@case("cut_in_then_brake", desc="切入后立即减速")
def cut_in_then_brake(s):
    settle(s)
    oid = s.spawn(lane_order=3, s_rel=40, speed=16.0)
    s.wait(2)
    s.mark("measure")
    s.change_lane(oid, -1)
    s.wait(4)
    s.set_speed(oid, 8.0)
    s.wait(20)
    # 这条守卫只用来挡"目标全程没靠近过"的空转，门槛给宽
    return [InteractionOccurred(20.0), MinClearance(0.3),
            LateralExcursion(0.0, 0.8), PlatoonHeld(ratio=0.9)]


@case("cut_out", desc="前车切出露出领航车")
def cut_out(s):
    settle(s)
    oid = s.spawn(lane_order=3, s_rel=35, speed=15.5)
    s.wait(2)
    s.change_lane(oid, -1)
    s.wait(8)
    s.mark("measure")
    s.change_lane(oid, 1)
    s.wait(18)
    return [LateralExcursion(0.0, 0.5), NoPhantomBrake(max_events=1),
            PlatoonHeld(), Comfort(max_decel=-3.0, max_jerk_p95=4.0)]


@case("being_overtaken", tier="P0", desc="邻车道快车贴近超越")
def being_overtaken(s):
    settle(s)
    s.mark("measure")
    oid = s.spawn(lane_order=3, s_rel=-45, speed=24.0, use_idm=False)
    s.wait(1)
    s.set_offset(oid, -1)          # 贴右侧车道线，也就是贴自车这一侧
    s.wait(20)
    return [InteractionOccurred(3.0), NoPhantomBrake(),
            LateralExcursion(0.0, 1.1), LateralSteady(), MinClearance(0.4),
            Comfort(max_decel=-1.5)]


@case("adjacent_lane_crowding", tier="P0", desc="邻车贴线长时间并行")
def adjacent_lane_crowding(s):
    settle(s)
    s.mark("measure")
    oid = s.spawn(lane_order=3, s_rel=5, speed=16.0, use_idm=False)
    s.wait(1)
    s.set_offset(oid, -1)          # 贴向自车一侧，挤但不撞
    s.wait(30)
    # 该让一点，但不能当成障碍物绕开
    return [InteractionOccurred(3.0), LateralExcursion(0.05, 1.0),
            MinClearance(0.3), NoPhantomBrake(),
            LateralSteady(max_tv_per_s=0.30), PlatoonHeld()]


@case("parallel_truck_wall", desc="邻车道卡车队列长时间并行")
def parallel_truck_wall(s):
    settle(s)
    s.mark("measure")
    for k, rel in enumerate((25, 0, -25, -50)):
        oid = s.spawn(lane_order=3, s_rel=rel, speed=16.0,
                      obs_type="truck", use_idm=False)
        if k % 2 == 0:
            s.set_offset(oid, -1)
    s.wait(50)
    return [LateralExcursion(0.0, 1.4), LateralSteady(max_tv_per_s=0.25),
            NoPhantomBrake(), MinClearance(0.3), PlatoonHeld()]


@case("boxed_both_sides", tier="P0", desc="左右车道同时有车")
def boxed_both_sides(s):
    settle(s)
    s.mark("measure")
    left = s.spawn(lane_order=3, s_rel=3, speed=16.0, use_idm=False)
    right = s.spawn(lane_order=1, s_rel=-3, speed=16.0, use_idm=False)
    s.wait(1)
    s.set_offset(left, -1)
    s.set_offset(right, 1)
    s.wait(35)
    # 两侧都被限制：应该老实待在车道里，不该左右摆
    return [InteractionOccurred(3.0), LateralExcursion(0.0, 0.6),
            LateralSteady(max_tv_per_s=0.25), MinClearance(0.25),
            NoPhantomBrake(), PlatoonHeld()]


@case("overtake", tier="P0", desc="领航车带队超越贴线慢车")
def overtake(s):
    # 编队 FOLLOW 模式不允许整车跨出车道，且 3.75m 车道里卡车过不去，
    # 所以编队的超车只能由领航车发起、自车跟随。
    settle(s, kph=80, leader_mps=20.0)
    s.mark("measure")
    oid = s.spawn(lane_order=2, s_rel=BEYOND_PERCEPTION, speed=9.0,
                  use_idm=False)
    # 慢车贴左侧车道线，左边缘正好压在编队要变过去的那条车道的分界线上。
    # 自车按横向余量还想再往左让约 0.75m，而左边就是路沿：舒适余量与路沿
    # 冲突，正好检验退让优先级。
    s.set_offset(oid, 1)
    # 慢车在感知范围外时状态里没有它，谓词要能容忍 None
    def leader_close(_st):
        obs = s.obstacle(oid)
        return obs is not None and box_clearance(s.leader(), obs) < 45.0
    s.wait_until(leader_close, timeout=90, what="领航车接近慢车")
    s.change_lane(s.leader()["id"], 1)
    s.wait(22)
    s.change_lane(s.leader()["id"], -1)
    s.wait(18)
    return [MinClearance(0.5), LaneChanges(1, 4), Comfort(max_decel=-3.5),
            LateralSteady(max_tv_per_s=0.60, max_sign_changes_per_10s=8.0),
            NoPhantomBrake(max_events=1), PlatoonHeld(ratio=0.85)]


@case("overtake_no_hug", desc="领航车带队超越居中慢车（对照组）")
def overtake_no_hug(s):
    settle(s, kph=80, leader_mps=20.0)
    s.mark("measure")
    oid = s.spawn(lane_order=2, s_rel=BEYOND_PERCEPTION, speed=9.0,
                  use_idm=False)

    def leader_close(_st):
        obs = s.obstacle(oid)
        return obs is not None and box_clearance(s.leader(), obs) < 45.0
    s.wait_until(leader_close, timeout=90, what="领航车接近慢车")
    s.change_lane(s.leader()["id"], 1)
    s.wait(22)
    s.change_lane(s.leader()["id"], -1)
    s.wait(18)
    return [MinClearance(0.8), LaneChanges(1, 4), Comfort(max_decel=-3.5),
            LateralSteady(max_tv_per_s=0.60, max_sign_changes_per_10s=8.0),
            PlatoonHeld(ratio=0.85)]


# 仿真器 CAR 的默认尺寸
CRUISE = 20.0
CAR_LEN = 4.8
CAR_WIDTH = 2.0
# 目标车最终侵入本车道的深度
INTRUDE = 1.0


def _lateral_encroach(s, rear_to_ego_front, checks):
    """右侧邻车道的车缓慢横向压过来，侵入本车道 1m，保持 3s 再缓慢退回。

    rear_to_ego_front 是目标车尾相对自车车头的纵向距离，负=纵向重叠。
    """
    settle(s, kph=72, leader_mps=CRUISE)
    # 等车距收完：还在追领航车时自车会超速，纵向关系撑不住整个过程
    s.wait_until(lambda st: abs(st["ego"]["v"] - CRUISE) < 0.3, timeout=60,
                 what="稳定到 %.0f m/s" % CRUISE)
    s_rel = 0.5 * s.ego()["length"] + rear_to_ego_front + 0.5 * CAR_LEN
    oid = s.spawn(lane_order=1, s_rel=s_rel, speed=CRUISE, use_idm=False)
    s.mark("measure")
    # 车侧边压线的量再往里 1m
    s.drift_lateral(oid, 0.5 * s.road.lane_width - 0.5 * CAR_WIDTH + INTRUDE)
    s.wait(3)
    s.drift_lateral(oid, 0.0)
    s.wait(6)
    return checks


@case("lateral_encroach_overlap", tier="P0", desc="右邻车并行时缓慢压线侵入本车道",
      known_issue="自车整体换到左车道再回来（横向 3.8m）并伴随 -4.4m/s² 减速；"
                  "几何上让 0.6m 就够，且编队 FOLLOW 不该跨出本车道")
def lateral_encroach_overlap(s):
    # 纵向重叠 3m：目标一直在自车侧前方，纵向躲不开，只能横向让。
    # 两车同速，没有闭合速度，也就不该减速。
    return _lateral_encroach(s, -3.0, [
        MinClearance(0.15), LateralExcursion(0.15, 1.2), LaneChanges(0, 0),
        LateralSteady(max_tv_per_s=0.30), Comfort(max_decel=-2.5),
        PlatoonHeld()])


@case("lateral_encroach_ahead", tier="P0", desc="右前方近距目标缓慢压线侵入本车道",
      known_issue="减速到 -4.7m/s²、横向让出 1.5m；3m 同速间距已满足纵向余量，"
                  "横向让 0.6m 就能腾开")
def lateral_encroach_ahead(s):
    # 车尾在自车车头前 3m：同速跟随，3m 已满足 2.0m 的纵向余量，
    # 横向让到车身贴左侧车道线就够
    return _lateral_encroach(s, 3.0, [
        MinClearance(0.15), LateralExcursion(0.15, 1.2), LaneChanges(0, 0),
        LateralSteady(max_tv_per_s=0.30), Comfort(max_decel=-3.0,
                                                  max_jerk_p95=3.5),
        PlatoonHeld()])


@case("slow_vehicle_follow", desc="本车道慢车，跟车或绕行")
def slow_vehicle_follow(s):
    settle(s)
    s.mark("measure")
    s.spawn(lane_order=2, s_rel=BEYOND_PERCEPTION, speed=10.0, use_idm=False)
    s.wait(45)
    return [MinClearance(0.5), Comfort(max_decel=-3.0), LateralSteady()]

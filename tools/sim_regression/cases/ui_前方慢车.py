from . import case, settle
from checks import MinClearance, Comfort
@case("ui_前方慢车", tier="P1", scenario="oval_3lane", platoon=True, control_mode="k", desc="UI: 前方慢车")
def ui_前方慢车(s):
    settle(s, kph=57.6, leader_mps=16.0)
    s.mark("measure")
    o0 = s.spawn(lane_order=2, s_rel=40.0, speed=8.0, use_idm=False)
    s.wait(2)
    s.wait(15)
    return [MinClearance(0.5), Comfort(max_decel=-4.0)]

"""用例注册表与公共前置动作。"""

import importlib
import os
import pkgutil

REGISTRY = {}


class CaseDef:
    def __init__(self, name, tier, scenario, platoon, control_mode, timeout, fn,
                 desc, known_issue):
        self.name = name
        self.tier = tier
        self.scenario = scenario
        self.platoon = platoon
        self.control_mode = control_mode
        self.timeout = timeout
        self.fn = fn
        self.desc = desc
        # 非空表示这是一条已知未解决的问题：断言照常判，但失败记为 XFAIL，
        # 不计入总体失败数；哪天它通过了会报 XPASS，提醒把标注去掉。
        self.known_issue = known_issue


def case(name, tier="P1", scenario="oval_3lane", platoon=True,
         control_mode="k", timeout=240, desc="", known_issue=""):
    def deco(fn):
        REGISTRY[name] = CaseDef(name, tier, scenario, platoon, control_mode,
                                 timeout, fn, desc or (fn.__doc__ or "").strip(),
                                 known_issue)
        return fn
    return deco


def load_all():
    pkg_dir = os.path.dirname(__file__)
    for mod in pkgutil.iter_modules([pkg_dir]):
        if not mod.name.startswith("_"):
            importlib.import_module("cases." + mod.name)
    return REGISTRY


# ---------------- 公共前置 ----------------

# 指标窗口的起点标记：前置动作产生的瞬态不计入
MEASURE = "measure"


def settle(s, kph=72.0, leader_mps=16.0, settle_s=6.0):
    """把编队带到稳态巡航，然后打测量起点。

    等编队真正建立用状态谓词，别拿固定 sleep 去盖。车距收敛没法一起等：
    稳态巡航下车距本身就有 ±2m 的振荡，判不出"收敛"。
    """
    s.set_platoon_speed(kph)
    s.leader_speed(leader_mps)

    def ready(st):
        if s.platoon and not st.get("platoon_active"):
            return False
        return st["ego"].get("v", 0.0) > leader_mps * 0.85

    s.wait_until(ready, timeout=90.0, what="编队建立并到巡航速度")
    s.wait(settle_s)
    s.mark(MEASURE)

"""跑一条用例给人看：跑完不关仿真，控制台留着继续观察。

    python3 watch_case.py cut_in

跟 runner.py 的区别只有两点：跑完不拆仿真，以及把时间轴、逐条断言、指标
都打出来。判定口径完全一样（同一套 checks 和 metrics）。
"""

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import logparse                       # noqa: E402
import metrics as mt                  # noqa: E402
from cases import MEASURE, load_all   # noqa: E402
from checks import default_checks     # noqa: E402
from runner import LOG_DIR            # noqa: E402
from simclient import Sim             # noqa: E402


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    name = sys.argv[1]
    reg = load_all()
    if name not in reg:
        print("没有这条用例：%s\n可选：%s" % (name, "、".join(sorted(reg))))
        return 2
    c = reg[name]

    print("=== %s  (%s)" % (name, c.desc), flush=True)
    if c.known_issue:
        print("已知问题: %s" % c.known_issue, flush=True)

    s = Sim(scenario=c.scenario, platoon=c.platoon, control_mode=c.control_mode)
    s.start()
    print(">>> 仿真已就绪，控制台 %s" % s.base, flush=True)

    extra = c.fn(s) or []
    trace = mt.Trace(list(s.trace), s.road, list(s.events))
    m = mt.compute(trace.slice(t0=trace.mark_time(MEASURE, default=0.0)))
    mt.merge_log(m, logparse.parse(os.path.join(LOG_DIR, "pnc.planning.log")))

    print("\n=== 时间轴 ===", flush=True)
    for t, ev in s.events:
        print("  %6.1fs  %s" % (t, ev), flush=True)

    print("\n=== 断言 ===", flush=True)
    for chk in default_checks() + extra:
        r = chk.run(m)
        print("  %s [%s] %s: %s  期望 %s"
              % ("OK" if r.ok else "NG", r.kind, r.name, r.actual, r.limit),
              flush=True)

    print("\n=== 指标 ===", flush=True)
    for k in ("v_mean", "v_min", "v_max", "decel_max", "jerk_abs_p95",
              "lat_offset_max", "lane_change_count", "min_clearance",
              "estop_frames", "phantom_brake_count", "mcto_ms_p95",
              "admm_maxiter_ratio", "solver_rejected"):
        print("  %-22s %s" % (k, m.get(k)), flush=True)

    # 停在这里不拆仿真，让人接着看。杀 watch_case.py 时用括号写法防自匹配：
    #   pkill -9 -f "[w]atch_case.py"; pkill -9 -x pavaro
    print("\n>>> 仿真继续运行，控制台 %s" % s.base, flush=True)
    print(">>> 停止：pkill -9 -f \"[w]atch_case.py\"; pkill -9 -x pavaro",
          flush=True)
    while True:
        time.sleep(30)


if __name__ == "__main__":
    sys.exit(main() or 0)

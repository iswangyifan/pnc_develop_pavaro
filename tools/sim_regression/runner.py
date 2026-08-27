#!/usr/bin/env python3
"""场景仿真回归测试入口。

  python3 runner.py --tier P0
  python3 runner.py --case cut_in --repeat 3 --verbose
  python3 runner.py --tier P1 --baseline baseline.json
"""

import argparse
import json
import os
import statistics
import sys
import time
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import checks as chk               # noqa: E402
import logparse                    # noqa: E402
import metrics as mt               # noqa: E402
from cases import MEASURE, load_all  # noqa: E402
from simclient import LOG_DIR, Sim, SimError  # noqa: E402

# 规划周期抖动超过它就判本轮无效：机器负载污染了指标，不是算法问题
CYCLE_INVALID_MS = 400.0

PASS, FAIL, INVALID, ERROR = "PASS", "FAIL", "INVALID", "ERROR"
# 已知问题：断言失败记 XFAIL 不计入失败；意外通过记 XPASS
XFAIL, XPASS = "XFAIL", "XPASS"


def run_once(case, verbose=False, _retry=True):
    """跑一遍用例，返回 (状态, 指标, 断言结果列表, 说明)。"""
    extra = []
    started = time.monotonic()
    try:
        with Sim(scenario=case.scenario, platoon=case.platoon,
                 control_mode=case.control_mode, verbose=verbose) as s:
            extra = case.fn(s) or []
            trace = mt.Trace(list(s.trace), s.road, list(s.events))
    except SimError as e:
        # 起步阶段就挂多半是上一个仿真没释放干净，重试一次再判
        if _retry and time.monotonic() - started < 20.0:
            time.sleep(3.0)
            return run_once(case, verbose, _retry=False)
        return ERROR, {}, [], str(e)
    except Exception as e:
        return ERROR, {}, [], "%s: %s" % (type(e).__name__, e)

    t0 = trace.mark_time(MEASURE, default=0.0)
    m = mt.compute(trace.slice(t0=t0))
    if not m or m.get("samples", 0) < 20:
        return INVALID, m, [], "采样点太少（%d）" % m.get("samples", 0)
    mt.merge_log(m, logparse.parse(os.path.join(LOG_DIR, "pnc.planning.log")))

    if m.get("cycle_ms_max", 0.0) > CYCLE_INVALID_MS:
        return INVALID, m, [], ("规划周期抖动 %.0fms，机器负载污染了本轮"
                                % m["cycle_ms_max"])

    results = [c.run(m) for c in (chk.default_checks() + list(extra))]
    hard_fail = any(not r.ok and r.kind in ("safety", "function")
                    for r in results)
    soft_fail = any(not r.ok for r in results)
    return (FAIL if (hard_fail or soft_fail) else PASS), m, results, ""


def run_case(case, repeat, verbose):
    runs = []
    for i in range(repeat):
        t = time.monotonic()
        status, m, results, note = run_once(case, verbose)
        m["_wall_s"] = round(time.monotonic() - t, 1)
        runs.append({"status": status, "metrics": m, "note": note,
                     "results": [(r.name, r.kind, r.ok, str(r.actual),
                                  str(r.limit), r.detail) for r in results]})
        if verbose:
            print("    第 %d 轮: %s %s" % (i + 1, status, note))
    valid = [r for r in runs if r["status"] in (PASS, FAIL)]
    if not valid:
        return runs[-1]["status"], runs, runs[-1]["note"]
    # 多轮取最差：质量指标允许波动，但只要有一轮真的越线就要看见
    status = FAIL if any(r["status"] == FAIL for r in valid) else PASS
    if case.known_issue:
        status = XFAIL if status == FAIL else XPASS
        return status, runs, case.known_issue
    return status, runs, ""


def summarize(name, status, runs):
    valid = [r for r in runs if r["status"] in (PASS, FAIL)]
    if not valid:
        return {}
    keys = set()
    for r in valid:
        keys |= {k for k, v in r["metrics"].items()
                 if isinstance(v, (int, float)) and not k.startswith("_")}
    out = {}
    for k in sorted(keys):
        vals = [r["metrics"][k] for r in valid if k in r["metrics"]]
        vals = [v for v in vals if isinstance(v, (int, float))]
        if vals:
            out[k] = round(statistics.median(vals), 4)
    return out


def print_report(rows):
    width = max(len(r["case"]) for r in rows) + 2
    print("\n" + "=" * 78)
    print("回归测试结果")
    print("=" * 78)
    icon = {PASS: "✓", FAIL: "✗", INVALID: "~", ERROR: "!",
            XFAIL: "×", XPASS: "!"}
    for r in rows:
        print("%s %-*s %-8s %5.0fs  %s"
              % (icon.get(r["status"], "?"), width, r["case"], r["status"],
                 r["wall_s"], r.get("note", "")))
        for name, kind, ok, actual, limit, detail in r["failed"]:
            print("      ✗ [%s] %s: %s  期望 %s %s"
                  % (kind, name, actual, limit, detail))
    n_pass = sum(1 for r in rows if r["status"] == PASS)
    n_xfail = sum(1 for r in rows if r["status"] == XFAIL)
    n_xpass = sum(1 for r in rows if r["status"] == XPASS)
    print("-" * 78)
    print("通过 %d / %d，失败 %d，已知问题 %d，无效 %d，错误 %d"
          % (n_pass, len(rows),
             sum(1 for r in rows if r["status"] == FAIL), n_xfail,
             sum(1 for r in rows if r["status"] == INVALID),
             sum(1 for r in rows if r["status"] == ERROR)))
    if n_xpass:
        print("有 %d 个标了已知问题的用例通过了，确认修好后把 known_issue 去掉"
              % n_xpass)


def compare_baseline(rows, baseline_path):
    if not os.path.exists(baseline_path):
        print("\n（没有基线文件 %s，跳过对比；用 --save-baseline 生成）"
              % baseline_path)
        return
    base = json.load(open(baseline_path))
    print("\n" + "=" * 78)
    print("与基线对比（只列变化超过 20% 且绝对差有意义的项）")
    print("=" * 78)
    watch = ["lat_offset_max", "lat_tv_per_s", "lat_sign_changes_per_10s",
             "decel_max", "jerk_abs_p95", "min_clearance", "gap_std",
             "mcto_ms_p95", "admm_iter_p95", "phantom_brake_count"]
    any_line = False
    for r in rows:
        b = base.get(r["case"], {})
        for k in watch:
            if k not in b or k not in r["summary"]:
                continue
            old, new = b[k], r["summary"][k]
            if abs(old) < 1e-6 and abs(new) < 1e-6:
                continue
            denom = max(abs(old), 1e-6)
            if abs(new - old) / denom > 0.20 and abs(new - old) > 0.02:
                print("  %-22s %-26s %8.3f → %8.3f  (%+.0f%%)"
                      % (r["case"], k, old, new, 100.0 * (new - old) / denom))
                any_line = True
    if not any_line:
        print("  无显著变化")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tier", default=None, help="P0 / P1 / P2")
    ap.add_argument("--case", action="append", default=None)
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--baseline", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "baseline.json"))
    ap.add_argument("--save-baseline", action="store_true")
    ap.add_argument("--out", default=None, help="把完整结果写成 JSON")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    registry = load_all()
    if args.list:
        for name in sorted(registry):
            c = registry[name]
            print("%-24s %-4s %-14s %s" % (name, c.tier, c.scenario, c.desc))
        return 0

    order = {"P0": 0, "P1": 1, "P2": 2}
    if args.case:
        selected = [registry[n] for n in args.case if n in registry]
        missing = [n for n in args.case if n not in registry]
        if missing:
            print("未知用例: %s" % ", ".join(missing))
            return 2
    elif args.tier:
        limit = order.get(args.tier, 1)
        selected = [c for c in registry.values() if order.get(c.tier, 1) <= limit]
    else:
        selected = [c for c in registry.values() if c.tier == "P0"]
    selected.sort(key=lambda c: (order.get(c.tier, 1), c.name))

    print("将运行 %d 个用例，每个 %d 轮" % (len(selected), args.repeat))
    rows = []
    for c in selected:
        print("\n>>> %s  (%s)" % (c.name, c.desc or c.scenario))
        t = time.monotonic()
        try:
            status, runs, note = run_case(c, args.repeat, args.verbose)
        except Exception:
            traceback.print_exc()
            status, runs, note = ERROR, [], "运行器异常"
        failed = []
        for r in runs:
            for item in r.get("results", []):
                if not item[2] and item[:2] not in [f[:2] for f in failed]:
                    failed.append(item)
        rows.append({"case": c.name, "status": status, "note": note,
                     "wall_s": time.monotonic() - t, "failed": failed,
                     "summary": summarize(c.name, status, runs), "runs": runs})
        print("    %s  %.0fs %s" % (status, time.monotonic() - t, note))

    print_report(rows)
    compare_baseline(rows, args.baseline)

    if args.out:
        json.dump(rows, open(args.out, "w"), ensure_ascii=False, indent=2)
        print("\n完整结果: %s" % args.out)
    if args.save_baseline:
        # 合并而非覆盖：跑单个用例时不能把别的用例的基线冲掉
        base = {}
        if os.path.exists(args.baseline):
            base = json.load(open(args.baseline))
        updated = [r["case"] for r in rows if r["summary"]]
        base.update({r["case"]: r["summary"] for r in rows if r["summary"]})
        json.dump(base, open(args.baseline, "w"), ensure_ascii=False, indent=2,
                  sort_keys=True)
        print("基线已更新 %d 项，共 %d 项: %s"
              % (len(updated), len(base), args.baseline))
    return 0 if all(r["status"] in (PASS, XFAIL, XPASS)
                    for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())

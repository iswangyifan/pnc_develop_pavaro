"""从 pnc.planning.log 提取求解器健康度。"""

import os
import re

RE_MCTO = re.compile(
    r"Cost Time of Task MULTI_CANDI_TRAJ_OPTIMIZER is: ([\d.]+)ms")
# 规划周期用它算，不要用 MCTO：MCTO 会跳帧（跳 15/20 帧也见过），
# 拿它的时间差当周期会把跳帧读成秒级卡顿。参考线每帧必跑一次。
RE_FRAME = re.compile(
    r"^(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+).*"
    r"Cost Time of Reference Line Provider is:")
RE_CONVERGED = re.compile(r"ADMM converged in (\d+) iterations.*?pen: ([\d.eE+-]+)")
RE_MAXITER = re.compile(r"ADMM reached maximum iterations: (\d+).*?pen: ([\d.eE+-]+)")
RE_PEN = re.compile(
    r"ADMM finished with penetration ([\d.eE+-]+)m \(hard ([\d.eE+-]+)m\).*?"
    r"infeasible_steps=(\d+)/([\d.eE+-]+)m(.*)$")
RE_BOXED = re.compile(r"boxed in: no feasible evade side")


def _secs(stamp):
    hms = stamp.split(" ")[1]
    h, m, s = hms.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)


def _run_chunks(log_path):
    """glog 按大小切片，符号链接只指向最后一片。取同一次启动的全部分片。

    文件名形如 pnc.planning_<序号>_<起>_<止>_<片号>.log，序号每次启动加一，
    按文件名排序就是时间顺序。
    """
    real = os.path.realpath(log_path)
    m = re.match(r"(pnc\.\w+_\d+)_", os.path.basename(real))
    if not m:
        return [real] if os.path.exists(real) else []
    folder = os.path.dirname(real)
    return sorted(os.path.join(folder, f) for f in os.listdir(folder)
                  if f.startswith(m.group(1) + "_") and f.endswith(".log"))


def _scan(line, out, prev_t):
    """吃一行，返回新的 prev_t（只有规划帧标记会更新它）。"""
    m = RE_FRAME.search(line)
    if m:
        out["frames"] += 1
        t = _secs(m.group(1))
        if prev_t is not None and 0.0 < t - prev_t < 5.0:
            out["cycle_ms"].append((t - prev_t) * 1000.0)
        return t
    m = RE_MCTO.search(line)
    if m:
        out["mcto_ms"].append(float(m.group(1)))
        return prev_t
    m = RE_CONVERGED.search(line)
    if m:
        out["admm_iters"].append(int(m.group(1)))
        return prev_t
    m = RE_MAXITER.search(line)
    if m:
        out["admm_iters"].append(int(m.group(1)))
        out["admm_maxiter_hits"] += 1
        return prev_t
    m = RE_PEN.search(line)
    if m:
        out["penetration"].append(float(m.group(1)))
        out["hard_penetration"].append(float(m.group(2)))
        out["infeasible_steps"].append(int(m.group(3)))
        if "REJECTED" in m.group(5):
            out["rejected"] += 1
        return prev_t
    if RE_BOXED.search(line):
        out["boxed_in"] += 1
    return prev_t


def parse(log_path):
    out = {
        "mcto_ms": [], "cycle_ms": [], "admm_iters": [],
        "admm_maxiter_hits": 0, "penetration": [], "hard_penetration": [],
        "rejected": 0, "boxed_in": 0, "infeasible_steps": [],
        "frames": 0, "log_found": False,
    }
    chunks = _run_chunks(log_path)
    if not chunks:
        return out
    out["log_found"] = True
    prev_t = None
    for chunk in chunks:
        with open(chunk, "r", errors="replace") as f:
            for line in f:
                prev_t = _scan(line, out, prev_t)
    return out

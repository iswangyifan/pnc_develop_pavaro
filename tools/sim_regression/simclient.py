"""场景仿真的启停与控制。只依赖标准库。"""

import json
import os
import signal
import subprocess
import threading
import time
import urllib.error
import urllib.request

from geometry import RoadMap

PNC_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
LOG_DIR = os.path.join(PNC_ROOT, "output/acu-linux-x86_64/debug/pnc/log")

# 命令类型名，与 sim_control.proto 的 SimCommand.Type 一致
SPAWN_OBSTACLE = "SPAWN_OBSTACLE"
REMOVE_OBSTACLE = "REMOVE_OBSTACLE"
SET_OBSTACLE_SPEED = "SET_OBSTACLE_SPEED"
CHANGE_OBSTACLE_LANE = "CHANGE_OBSTACLE_LANE"
CLEAR_OBSTACLES = "CLEAR_OBSTACLES"
SET_PLATOON_SPEED = "SET_PLATOON_SPEED"
SET_OBSTACLE_OFFSET = "SET_OBSTACLE_OFFSET"
ADD_OCC_AHEAD = "ADD_OCC_AHEAD"
SET_TRAFFIC_DENSITY = "SET_TRAFFIC_DENSITY"
SET_TRAFFIC_SPEED = "SET_TRAFFIC_SPEED"
SET_OBSTACLE_LATERAL = "SET_OBSTACLE_LATERAL"


def _wait_pavaro_gone(timeout=15.0):
    """确认 pavaro 真的退干净了。连续跑用例时，上一个还没释放共享内存和端口
    就起下一个，新进程会起不来。"""
    subprocess.run(["pkill", "-9", "-x", "pavaro"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        r = subprocess.run(["pgrep", "-x", "pavaro"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if r.returncode != 0:
            break
        time.sleep(0.3)
    for pattern in ("/dev/shm/fastrtps_*", "/dev/shm/sem.fastrtps_*",
                    "/dev/shm/pavaro_inter", "/dev/shm/sem.pavaro_inter*"):
        subprocess.run("rm -f %s" % pattern, shell=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)


class SimError(RuntimeError):
    pass


class SimTimeout(SimError):
    pass


class Sim:
    """一次仿真运行。用 with 语句保证进程被收掉。"""

    def __init__(self, scenario="oval_3lane", platoon=True, control_mode="k",
                 trailer=False, port=8090, poll_hz=20.0, verbose=False):
        self.scenario = scenario
        self.platoon = platoon
        self.control_mode = control_mode
        self.trailer = trailer
        self.base = "http://127.0.0.1:%d" % port
        self.poll_dt = 1.0 / poll_hz
        self.verbose = verbose
        self.proc = None
        self.trace = []
        self.road = None
        self._lateral = {}
        self.events = []          # (elapsed_sec, 描述)，报告里做时间轴
        self._last = None
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()

    # ---------- 生命周期 ----------

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *exc):
        self.stop()
        return False

    def start(self, ready_timeout=90.0):
        cmd = ["bash", "sim.sh", "-S", self.scenario, "-p", "-c", "--no-viz"]
        if self.platoon:
            cmd.append("-platoon")
        if self.trailer:
            cmd.append("--trailer")
        cmd += ["-m", self.control_mode]
        # 先确保端口是死的，否则会连上上一次残留的仿真。
        self._kill_stale()
        out = None if self.verbose else subprocess.DEVNULL
        self.proc = subprocess.Popen(cmd, cwd=PNC_ROOT, stdin=subprocess.DEVNULL,
                                     stdout=out, stderr=out)
        self._await_http(ready_timeout)
        self.road = RoadMap(self._get("/api/map"))
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()
        self._await_ready(ready_timeout)

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        # 先让 sim.sh 走它自己的 trap：那里会杀 pavaro 并清共享内存
        if self.proc is not None and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
            try:
                self.proc.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        _wait_pavaro_gone()

    def _kill_stale(self):
        _wait_pavaro_gone()
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            try:
                self._get("/api/state")
            except Exception:
                return
            time.sleep(0.3)
        raise SimError("端口 %s 一直有人占着" % self.base)

    def _await_http(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise SimError("pavaro 启动即退出，exit=%s" % self.proc.returncode)
            try:
                self._get("/api/state")
                return
            except Exception:
                time.sleep(0.3)
        raise SimTimeout("等不到 HTTP 控制台，%.0fs" % timeout)

    def _await_ready(self, timeout):
        def ready(st):
            if not st.get("ego"):
                return False
            if "等待" in st.get("planning_info", ""):
                return False
            return st.get("platoon_active", False) if self.platoon else True
        self.wait_until(ready, timeout=timeout, what="仿真就绪")

    # ---------- HTTP ----------

    def _get(self, path):
        with urllib.request.urlopen(self.base + path, timeout=3.0) as r:
            return json.loads(r.read().decode("utf-8"))

    def _post(self, path, payload):
        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(self.base + path, data=data,
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=3.0) as r:
            return json.loads(r.read().decode("utf-8"))

    def cmd(self, type_name, **kw):
        payload = {"type": type_name}
        payload.update(kw)
        resp = self._post("/api/cmd", payload)
        if not resp.get("ok", False):
            raise SimError("命令 %s 失败: %s" % (type_name, resp.get("message")))
        return resp

    # ---------- 状态 ----------

    def _poll_loop(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                st = self._get("/api/state")
                st["_wall"] = t0
                with self._lock:
                    self._last = st
                    self.trace.append(st)
            except Exception:
                pass
            time.sleep(max(0.0, self.poll_dt - (time.monotonic() - t0)))

    def state(self):
        with self._lock:
            if self._last is None:
                raise SimError("还没有拿到状态")
            return self._last

    def elapsed(self):
        return self.state().get("elapsed_sec", 0.0)

    def mark(self, text):
        """在时间轴上打一个事件标记，指标按它切窗口。"""
        t = self.elapsed()
        self.events.append((t, text))
        return t

    # ---------- 等待 ----------

    def wait(self, seconds):
        target = self.elapsed() + seconds
        self.wait_until(lambda st: st.get("elapsed_sec", 0.0) >= target,
                        timeout=seconds + 30.0, what="等待 %.1fs" % seconds)

    def wait_until(self, pred, timeout=30.0, what="条件"):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.proc is not None and self.proc.poll() is not None:
                raise SimError("仿真进程已退出")
            try:
                st = self.state()
            except SimError:
                time.sleep(0.05)
                continue
            if pred(st):
                return st
            time.sleep(0.05)
        raise SimTimeout("超时未满足：%s（%.0fs）" % (what, timeout))

    # ---------- 场景元素 ----------

    def ego(self):
        return self.state().get("ego", {})

    def leader(self):
        st = self.state()
        lead_id = st.get("lead_id", 0)
        for o in st.get("obstacle", []):
            if o.get("id") == lead_id or o.get("is_lead"):
                return o
        return None

    def obstacle(self, obs_id):
        for o in self.state().get("obstacle", []):
            if o.get("id") == obs_id:
                return o
        return None

    def ego_sl(self):
        e = self.ego()
        lane, s, l = self.road.nearest_lane(e.get("x", 0.0), e.get("y", 0.0))
        return lane, s, l

    def ego_curvature(self):
        """自车所在位置的道路曲率 1/m。判"是否在弯道里"用，别拿 theta 判：
        环道上第二段直道的 theta 是 pi，绝对值一样大。"""
        lane, s, _ = self.ego_sl()
        return lane.curvature_at(s)

    def spawn(self, lane_order, s_rel, speed, obs_type="car", use_idm=True,
              lateral_offset=0.0, path_type="lane"):
        """在指定车道、与自车纵向错开 s_rel 米处放一辆车，返回 id。

        s_rel 沿自车所在车道量，再投影到目标车道：弯道上内外车道弧长不同，
        直接把自车的 s 用在别的车道会前后错开。
        """
        ego_lane, ego_s, _ = self.ego_sl()
        ax, ay, _ = ego_lane.point_at(ego_s + s_rel)
        target = self.road.lanes[lane_order]
        s, _ = target.project(ax, ay)
        cfg = {"type": obs_type, "path_type": path_type, "target_speed": speed,
               "use_idm": use_idm, "lane_order": lane_order, "s": s,
               "lateral_offset": lateral_offset}
        resp = self.cmd(SPAWN_OBSTACLE, obstacle=cfg)
        return resp.get("id", 0)

    def set_speed(self, obs_id, mps):
        self.cmd(SET_OBSTACLE_SPEED, id=obs_id, value=mps)

    def change_lane(self, obs_id, direction):
        """direction: 1=左 -1=右"""
        self.cmd(CHANGE_OBSTACLE_LANE, id=obs_id, direction=direction)

    def set_offset(self, obs_id, direction):
        """贴线行驶。direction: 1=贴左侧车道线 -1=贴右侧 再次同向即回中心"""
        self.cmd(SET_OBSTACLE_OFFSET, id=obs_id, direction=direction)

    def set_lateral(self, obs_id, offset_m):
        """横向偏移量，正=左。可以超出车道线。"""
        self.cmd(SET_OBSTACLE_LATERAL, id=obs_id, value=offset_m)

    def drift_lateral(self, obs_id, target_m, rate=0.25, step_s=0.2):
        """把横向偏移量按 rate m/s 匀速推到 target_m，期间保持世界步进。

        一次给到位的话纯跟踪会立刻打方向，那是急切入而不是缓慢挤入。
        """
        start = self._lateral.get(obs_id, 0.0)
        span = target_m - start
        n = max(1, int(round(abs(span) / max(rate * step_s, 1e-6))))
        for k in range(1, n + 1):
            self.set_lateral(obs_id, start + span * k / n)
            self.wait(step_s)
        self._lateral[obs_id] = target_m

    def remove(self, obs_id):
        self.cmd(REMOVE_OBSTACLE, id=obs_id)

    def set_platoon_speed(self, kph):
        self.cmd(SET_PLATOON_SPEED, value=kph)

    def occ_ahead(self, dist):
        self.cmd(ADD_OCC_AHEAD, value=dist)

    def traffic(self, density, speed_mps):
        self.cmd(SET_TRAFFIC_SPEED, value=speed_mps)
        self.cmd(SET_TRAFFIC_DENSITY, value=density)

    def leader_speed(self, mps):
        lead = self.leader()
        if lead is None:
            raise SimError("没有领航车")
        self.set_speed(lead["id"], mps)

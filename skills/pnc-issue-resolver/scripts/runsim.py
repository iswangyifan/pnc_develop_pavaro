#!/usr/bin/env python3
"""回放一个 bag 到指定 bag 时刻后自动停，各模块日志按段去重拼成文件。宿主机执行。

用法：runsim.py <bag(相对 pnc 根)> <-s 秒> <停止时刻 YYYY-MM-DD_HH:MM:SS> <输出 log> [选项] [logsim 额外参数...]
例：  runsim.py bags/20261011/pnc_..._20261011111157.ebag 20 2026-10-11_11:10:46 $SP/base.log --mcto
选项：
  --eudm / --mcto   本次打开 EUDM / MCTO 调试打印（改 output 下 planning.conf，跑完自动改回）
  --control         加载控制（-c），control.module 临时调成 DEBUG，控制日志存到 <输出>.control.log
  --safety          加载 safety + safety_monitor（-safe），日志存到 <输出>.safety.log / .safety_monitor.log
  --no-planning     不加载 planning，控制吃 bag 里的实车规划（要配合 --control，按控制日志里的 planning timestamp 停）
其他参数原样传给 logsim_web.sh（如 --slave、--loop false）。
第 3 个参数是 bag 时刻，不是秒数。容器没起会先 docker start。跑的是 output/ 里当前的产出。
退出码：0 到点，2 超时，3 pavaro 提前退出，1 已有 pavaro 在跑或参数错。
"""
import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

from pnc_env import CONTAINER as C, LOG_DIR, OUT

CONF = os.path.join(OUT, 'conf/pnc/planning/planning.conf')
CONTROL_MODULE = os.path.join(OUT, 'module/control.module')
DEBUG_FLAGS = {'--eudm': 'enable_eudm_debug_print', '--mcto': 'enable_mcto_debug_print'}
OWN_ARGS = set(DEBUG_FLAGS) | {'--control', '--safety', '--no-planning'}
# pnc.<logger>_<pid>_<seg start>_<seg end|0000-00-00_00-00-00>_<n>.log; renamed with end time once full
D = r'(\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d)'
SEG = re.compile(r'pnc\.(\w+?)_(\d+)_%s_%s_(\d+)\.log$' % (D, D))


def sh(cmd):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True)


def running():
    return sh('docker exec %s pgrep -x pavaro' % C).returncode == 0


def snapshot(parts, since, loggers):
    """Copy changed segments of the wanted loggers (old ones get deleted); return newly copied files."""
    new = []
    for f in glob.glob(os.path.join(LOG_DIR, 'pnc.*_*.log')):
        m = SEG.search(f)
        if not m or m.group(1) not in loggers:
            continue
        try:  # segments rotate fast with debug prints on and may vanish
            st = os.stat(f)
            if st.st_mtime < since - 1:
                continue
            dst = os.path.join(parts, os.path.basename(f))
            if not os.path.exists(dst) or os.path.getsize(dst) != st.st_size:
                shutil.copy2(f, dst)
                new.append(dst)
        except FileNotFoundError:
            continue
    return new


def merge(parts, logger, out):
    # Keep only the renamed final copy when both the live and final copy of a segment exist
    segs = {}
    for f in os.listdir(parts):
        m = SEG.match(f)
        if not m or m.group(1) != logger:
            continue
        key = (m.group(2), m.group(3), int(m.group(5)))
        final = not m.group(4).startswith('0000-00-00')
        if key not in segs or final:
            segs[key] = f
    with open(out, 'wb') as w:
        for key in sorted(segs):
            with open(os.path.join(parts, segs[key]), 'rb') as r:
                shutil.copyfileobj(r, w)


def set_flags(flags, value):
    """Set planning.conf flags to value; return the original text (None if untouched)."""
    if not flags:
        return None
    text = open(CONF, newline='').read()  # keep CRLF as is
    new = text
    for f in flags:
        pat = re.compile(r'^--%s=\w+' % f, re.M)
        if not pat.search(new):
            # Unknown to this build; adding it would make gflags abort
            print('当前产出的 planning.conf 没有 --%s，跳过（这个版本不支持）' % f)
            continue
        new = pat.sub('--%s=%s' % (f, value), new)
    open(CONF, 'w', newline='').write(new)
    return text


def set_control_debug():
    text = open(CONTROL_MODULE, newline='').read()
    open(CONTROL_MODULE, 'w', newline='').write(re.sub(r'level\s*:\s*INFO', 'level : DEBUG', text, count=1))
    return text


def side_log(out, logger):
    base, ext = os.path.splitext(out)
    return '%s.%s%s' % (base, logger, ext or '.log')


def main():
    if len(sys.argv) < 5:
        sys.exit(__doc__)
    bag, start, stop, out = sys.argv[1:5]
    opts = sys.argv[5:]
    if not re.match(r'\d{4}-\d\d-\d\d_\d\d:\d\d:\d\d', stop):
        sys.exit('第 3 个参数要是停止时刻 YYYY-MM-DD_HH:MM:SS，不是秒数')
    planning = '--no-planning' not in opts
    control = '--control' in opts
    if not planning and not control:
        print('--no-planning 要配合 --control（没有 planning 时按控制日志停）')
        return 1
    flags = [DEBUG_FLAGS[a] for a in opts if a in DEBUG_FLAGS]
    sim = (['-p'] if planning else []) + (['-c'] if control else []) + (['-safe'] if '--safety' in opts else [])
    sim += [a for a in opts if a not in OWN_ARGS]
    loggers = (['planning'] if planning else []) + (['control'] if control else [])
    if '--safety' in opts:
        loggers += ['safety', 'safety_monitor']
    if sh('docker ps -q -f name=^%s$' % C).stdout.strip() == '':
        print('容器 %s 没起，docker start' % C)
        sh('docker start %s' % C)
        time.sleep(3)
    if running():
        print('已有 pavaro 在跑，先 docker exec -u developer %s pkill -x pavaro' % C)
        return 1
    saved = set_flags(flags, 'true')
    saved_ctrl = set_control_debug() if control else None
    try:
        return run(bag, start, stop, out, ' '.join(sim), loggers)
    finally:
        if saved is not None:
            open(CONF, 'w', newline='').write(saved)
        if saved_ctrl is not None:
            open(CONTROL_MODULE, 'w', newline='').write(saved_ctrl)


def run(bag, start, stop, out, sim, loggers):
    parts = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(out)))
    t0 = time.time()
    sh("docker exec -u developer %s bash -lc 'cd /workspace && nohup bash logsim_web.sh -b \"%s\" -s %s "
       "--no-nginx %s > /tmp/runsim.log 2>&1 &'" % (C, bag, start, sim))
    # planning prints traj_timestamp per frame; control (DEBUG) prints the planning timestamp it consumes
    clock = 'planning' if 'planning' in loggers else 'control'
    key = (('traj_timestamp: ' if clock == 'planning' else 'planning timestamp: ') + stop).encode()
    rc, limit = 2, 600
    while time.time() - t0 < limit:
        time.sleep(1)
        new = [f for f in snapshot(parts, t0, loggers) if SEG.search(f).group(1) == clock]
        if any(key in open(f, 'rb').read() for f in new):
            rc = 0
            break
        if time.time() - t0 > 40 and not running():
            rc = 3
            break
    sh('docker exec -u developer %s pkill -x pavaro' % C)  # -x only; -f also kills this shell
    for _ in range(30):
        if not running():
            break
        time.sleep(1)
    time.sleep(1)
    snapshot(parts, t0, loggers)
    outs = {lg: (out if lg == clock else side_log(out, lg)) for lg in loggers}
    for lg, path in outs.items():
        merge(parts, lg, path)
    shutil.rmtree(parts)
    pat = rb'traj_timestamp: (\S+)' if clock == 'planning' else rb'planning timestamp: (\S+)'
    ts = re.findall(pat, open(out, 'rb').read())
    print('%s %ds  %s -> %s  %s' % ({0: 'ok', 2: 'timeout', 3: 'exited'}[rc], time.time() - t0,
                                    ts[0].decode() if ts else '-', ts[-1].decode() if ts else '-',
                                    '  '.join(outs.values())))
    if rc == 3:
        print(sh('docker exec %s tail -5 /tmp/runsim.log' % C).stdout)
    return rc


if __name__ == '__main__':
    sys.exit(main())

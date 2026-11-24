#!/usr/bin/env python3
"""MCTO 对某个目标逐帧怎么判：切入/让行/拥挤/横穿/挤压车/并行，加各候选穿透量和输出速度剖面。

用法：obs_decision.py <log[.gz]> <障碍物 id> [--from HH:MM:SS] [--to HH:MM:SS] [--all]
每帧一行：bag 时刻、本帧对它的判定（各候选去重）、各候选 ADMM 结束时的穿透量、输出 0/2/4/6 s 车速。
--all 连没有判定的帧也列。判定缩写：
  切入纵向+gap / 切入太近gap   IsCutInAhead：刹车留出的车距（负值 = 刹不住）
  让左/让右                    切入改 kYield，守这一侧、退到它后面
  挤X@k(n)                     安全余量拥挤 X m，从第 k 步起 n 步；丢弃 = 步数不够被丢
  并行/超它/无线忽略            不在自车前方时：只留并排净距 / 自车在超它 / 无车道线不让
  撞@k                         车身冲突；横穿 yield/刹不住；挤压车；无空间→让左/右；守侧n
  devX / 入线@k                EUDM 推演预测偏原始预测 X m（让行时换原始预测）/ 进参考线但夹角小不算横穿
同一帧几个候选各判一次，判定混在一起时用 mcto_solve.py 看是哪条候选跑满。
"""
import argparse
import re

from frames import frames

PEN = re.compile(r'Lane (\S+), ADMM finished with penetration (\S+?)m')
SPEED = re.compile(r'Planned Speed Point: \d+, t=(\S+), s=\S+, v=(\S+),')
RULES = [
    (r'cuts into the reference at step \d+: .*min gap braking=(\S+?)m -> (\w+)',
     lambda m: ('切入纵向%+.1f' if m.group(2) == 'longitudinal' else '切入太近%+.1f') % float(m.group(1))),
    (r'cuts in, yield on the (\w+)', lambda m: '让' + ('左' if m.group(1) == 'left' else '右')),
    (r'not ahead, crowds the margin by \S+ from step \d+.*-> (.*)',
     lambda m: {'parallel margin': '并行', 'ego overtakes, push out': '超它'}.get(m.group(1).strip(), '无线忽略')),
    (r'crowds the margin by (\S+?)m from step (\d+) \((\d+) steps\)(.*)',
     lambda m: '挤%.2f@%s(%s)%s' % (float(m.group(1)), m.group(2), m.group(3), '丢弃' if 'dropped' in m.group(4) else '')),
    (r'conflicts with reference at step (\d+)', lambda m: '撞@' + m.group(1)),
    (r'crosses the reference at step \d+, .*-> (\w+)', lambda m: '横穿' + m.group(1)),
    (r'squeezes ego', lambda m: '挤压车'),
    (r'no room within avoid cap.*yield on the (\w+)', lambda m: '无空间→让' + ('左' if m.group(1) == 'left' else '右')),
    (r'eudm-vs-raw max_dev=(\S+?)m', lambda m: 'dev%.1f' % float(m.group(1))),
    (r'enters the reference at step (\d+), .*not crossing', lambda m: '入线@' + m.group(1)),
    (r'side guard on (\d+) steps', lambda m: '守侧' + m.group(1)),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('obs')
    ap.add_argument('--from', dest='frm')
    ap.add_argument('--to')
    ap.add_argument('--all', action='store_true')
    a = ap.parse_args()
    key = re.compile(r'\[MultiCandiOpt\] obst %s (.*)' % re.escape(a.obs))
    rules = [(re.compile(p), f) for p, f in RULES]
    for ts, txt in frames(a.log):
        if (a.frm and ts < a.frm) or (a.to and ts > a.to):
            continue
        tags = []
        for line in key.findall(txt):
            tag = next((f(m) for r, f in rules for m in [r.search(line)] if m), line[:30])
            if tag not in tags:
                tags.append(tag)
        if not tags and not a.all:
            continue
        pen = ' '.join('%s:%.2f' % (l, float(p)) for l, p in PEN.findall(txt))
        sp = sorted((float(t), float(v)) for t, v in SPEED.findall(txt))
        v = '/'.join('%.1f' % min(sp, key=lambda p: abs(p[0] - t))[1] for t in (0, 2, 4, 6)) if sp else '-'
        print('%s %-34s | pen %-24s | v 0/2/4/6s %s' % (ts, ' '.join(tags) or '-', pen or '-', v))


if __name__ == '__main__':
    main()

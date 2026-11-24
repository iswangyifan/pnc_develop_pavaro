#!/usr/bin/env python3
"""从 PingCode 问题的"数据地址(L4)"下载场景库用例缺的 bag，放到 cases.json 里写的路径。宿主机执行。

用法：tools/fetch_bags.py --id L4-37073 [--id ...]      只下指定用例
      tools/fetch_bags.py --missing [--cat AVOID]       下所有本地缺的（可按分类）
      加 --dry-run 只列出要下什么，不下载
只下 [PNC] 段的 pnc_*.ebag（约 200–600 MB/个），串行下载、断点续传。数据地址里的文件名和用例 bag 名
对不上（用例 bag 是按车号+时刻匹配来的）就跳过并提示。403 = 签名过期，要从网页"点击下载"拿新链接。
PingCode 账号配置见 skills/pingcode-bag-download/SKILL.md。
"""
import argparse
import json
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from lib_paths import CASES, FETCH_ISSUE, PNC  # noqa: E402


def local(c):
    path = os.path.join(PNC, c['bag'])
    name = os.path.basename(path)
    alt = os.path.join(os.path.dirname(path), name[:-len('.ebag')], name)  # early downloads used a subdir
    return path if os.path.exists(path) else alt if os.path.exists(alt) else None


def pnc_url(issue):
    r = subprocess.run([sys.executable, FETCH_ISSUE, issue], capture_output=True, text=True)
    if r.returncode != 0:
        return None, '取问题失败：' + (r.stderr.strip().splitlines() or ['?'])[-1]
    q = (json.loads(r.stdout).get('qiepianhuju') or {}).get('pnc')
    if not q or not q.get('url'):
        return None, '数据地址(L4) 没有 [PNC] 段（数据组还没上传）'
    return q['url'], None


def download(url, dst):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    rc = subprocess.run(['curl', '-fsS', '-L', '--retry', '5', '--retry-delay', '3', '-C', '-', '-o', dst, url]).returncode
    if rc == 22:
        return 'HTTP 错误（多半是 403 签名过期，从网页"点击下载"复制新链接手动下）'
    if rc != 0:
        return 'curl 退出码 %d，同一命令重跑可续传' % rc
    with open(dst, 'rb') as f:
        if f.read(8) != b'#ROSBAG ':
            return '文件头不是 #ROSBAG，下载内容不对'
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', action='append', default=[])
    ap.add_argument('--missing', action='store_true')
    ap.add_argument('--cat', action='append', default=[])
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    cases = json.load(open(CASES))['cases']
    if a.id:
        cases = [c for c in cases if c['id'] in a.id]
    elif a.missing:
        cases = [c for c in cases if not a.cat or c['cat'] in a.cat]
    else:
        sys.exit('需要 --id 或 --missing')
    todo = [c for c in cases if not local(c)]
    print('%d 个用例，本地缺 %d 个 bag' % (len(cases), len(todo)))
    failed = 0
    for i, c in enumerate(todo, 1):
        name = os.path.basename(c['bag'])
        print('[%d/%d] %s %s' % (i, len(todo), c['id'], name))
        url, err = None, None
        for issue in c.get('issues') or [c['id']]:
            if not issue.startswith('L4-'):
                err = '没有 PingCode 问题号'
                continue
            url, err = pnc_url(issue)
            if url and os.path.basename(url.split('?')[0]) != name:
                err = '%s 数据地址里是 %s，和用例 bag 对不上' % (issue, os.path.basename(url.split('?')[0]))
                url = None
            if url:
                break
        if url and not a.dry_run:
            err = download(url, os.path.join(PNC, c['bag']))
        if err:
            failed += 1
            print('    跳过：' + err)
        else:
            print('    %s' % ('可下载' if a.dry_run else '完成'))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())

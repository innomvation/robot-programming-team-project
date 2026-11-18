#!/usr/bin/env python3
"""run_scen_batch.sh 결과 -> 표. usage: summarize_scen.py OUTROOT..."""
import glob
import os
import re
import sys

print('| 조건 | 주차 성공 (1 cm·2도, 정답 기준) | 주차 오차 최대 | 물체 지도 갱신 | 지도 자세 오차 | 놓기 성공 (정답 식탁 기준) | 세팅 시간 | 멈춤 |')
print('|---|---|---|---|---|---|---|---|')
for root in sys.argv[1:]:
    summ = {}
    if os.path.exists(os.path.join(root, 'summary.txt')):
        for line in open(os.path.join(root, 'summary.txt')):
            p = line.split()
            if p:
                summ[p[0]] = p[1]
    for d in sorted(glob.glob(os.path.join(root, '[0-9]*')), key=lambda x: int(os.path.basename(x))):
        f = os.path.join(d, 'result.txt')
        cond = summ.get(os.path.basename(d), '?')
        if not os.path.exists(f):
            log = open(os.path.join(d, 'runner.log')).read() if os.path.exists(os.path.join(d, 'runner.log')) else ''
            print('| %s | (결과 없음: %s) | | | | | | |' % (cond, 'controllers not ready' if 'not ready' in log else '?'))
            continue
        t = open(f).read()
        parks = re.findall(r'([\d.]+)cm/([\d.]+)deg', t)
        ok = sum(float(a) <= 1.0 and float(b) <= 2.0 for a, b in parks)
        mx = max(((float(a), float(b)) for a, b in parks), default=(0, 0))
        ev = re.findall(r"SEMMAP event \[([\d.]+), '(\w+)', 'update', \[[^\]]*\], \[([^\]]*)\]\]", t)
        truth = re.search(r'SEMMAP truth SUMMARY (\d+)/(\d+)', t)
        st = re.search(r'setting total \(start -> last place\) ([\d.]+)', t)
        stop = re.search(r'STOPPED: (.*)', t)
        objs = re.findall(r'SEMMAP object (\w+) pose \[([^\]]*)\]', t)
        print('| %s | %d/%d | %.1f cm / %.1f도 | %s | %s | %s | %s | %s |' % (
            cond, ok, len(parks), mx[0], mx[1], ', '.join('%s@%.0fs' % (n, float(tt)) for tt, n, _ in ev) or '-',
            '; '.join('%s %s' % (n, p) for n, p in objs if any(n == e[1] for e in ev)) or '-',
            ('%s/%s' % truth.groups()) if truth else '?', st.group(1) if st else '-', stop.group(1) if stop else '-'))

#!/usr/bin/env python3
"""[시뮬 전용, 분석] 위치 추정 오차 요약: loc_err_report.py <결과 폴더>
loc_err.jsonl (loc_err_rec.py) + bt.log 의 도킹 끝 줄 ('Dock[...]: 끝 (라이다 기준)' 또는 'Dock[...] 실패') 시각에서 오차.
bt.log 시각은 벽시계, loc_err 는 시뮬 시각: 'wall' 칸이 있으면 그것으로, 없으면 /ts/phase 첫 drive 로 맞춘다."""
import json
import re
import sys

R = sys.argv[1]
L = [json.loads(l) for l in open(R + '/loc_err.jsonl')]
bt = open(R + '/bt.log').read().splitlines()
ts = lambda l: float(re.search(r'\[(\d+\.\d+)\]', l).group(1))
if 'wall' in L[0]:
    key = lambda d: d['wall']
else:
    w0 = ts(next(l for l in bt if '/ts/phase: drive' in l))
    s0 = next(d['t'] for d in L if d['phase'] == 'drive')
    key = lambda d: d['t'] - s0 + w0
e = [d['err_m'] for d in L]
a = [abs(d['err_deg']) for d in L]
mv = [d for d in L if d['phase'] in ('drive', 'arm')]
print('전체 %d 개: 위치 오차 평균 %.3f m, 최대 %.3f m / 방향 평균 %.1f°, 최대 %.1f°' % (len(L), sum(e) / len(e), max(e), sum(a) / len(a), max(a)))
src = {}
for d in L:
    src[d['loc_src']] = src.get(d['loc_src'], 0) + 1
print('추정 출처 (개수):', src)
big = [d for d in L if d['err_m'] > 0.10]
print('0.10 m 넘은 비율: %.0f %%' % (100.0 * len(big) / len(L)))
print('도킹 끝 시각의 오차:')
for l in bt:
    if re.search(r'Dock\[\w+\]: 끝 \(라이다 기준\)|Dock\[\w+\] 실패', l):
        t = ts(l)
        d = min(L, key=lambda d: abs(key(d) - t))
        print('  %-70s -> 오차 %.3f m, %.1f° (출처 %s)' % (l.split(']: ', 1)[1][:70], d['err_m'], d['err_deg'], d['loc_src']))

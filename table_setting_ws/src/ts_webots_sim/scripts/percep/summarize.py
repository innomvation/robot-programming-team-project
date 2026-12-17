#!/usr/bin/env python3
"""percep_trials.py 결과(jsonl 여러 개) -> 마크다운 표: 옮긴 거리별 성공률, 위치 추정 오차, 걸린 시간, 실패 이유.
usage: summarize.py A.jsonl [B.jsonl ...]"""
import collections
import json
import sys

import numpy as np

R = [json.loads(l) for f in sys.argv[1:] for l in open(f)]
M = [('fixed', '(a) 정해진 관절값'), ('percep-sim', '(b) 인식+계산, 카메라 값 = 시뮬 정답'), ('percep-real', '(b) 인식+계산, 카메라 값 = 실물 추정')]
OBJS = [o for o in ['cup1', 'cup2', 'plate1', 'plate2', 'spoon1', 'chopsticks1'] if any('%s%d' % (r['item'], r['k'] + 1) == o for r in R)]
DIST = [0, 1, 2, 3, 5]


def mk(r):
    return r['method'] + ('' if r['method'] == 'fixed' else '-' + r['cam'])


def obj(r):
    return '%s%d' % (r['item'], r['k'] + 1)


def pct(rs):
    rs = [r for r in rs if not r.get('skip')]
    return ('%d%% (%d/%d)' % (round(100 * sum(r['ok'] for r in rs) / len(rs)), sum(r['ok'] for r in rs), len(rs))) if rs else '-'


print('### 옮긴 거리별 성공률 (%s 합, 앞뒤·좌우 모두)\n' % '·'.join(OBJS))
print('| 방법 | ' + ' | '.join('%d cm' % d for d in DIST) + ' |')
print('|---|' + '---|' * len(DIST))
for m, name in M:
    print('| %s | ' % name + ' | '.join(pct([r for r in R if mk(r) == m and abs(r['off_cm']) == d]) for d in DIST) + ' |')
print('\n### 물건별 성공률 (모든 거리)\n')
print('| 방법 | ' + ' | '.join(OBJS) + ' |')
print('|---|' + '---|' * len(OBJS))
for m, name in M:
    print('| %s | ' % name + ' | '.join(pct([r for r in R if mk(r) == m and obj(r) == o]) for o in OBJS) + ' |')
print('\n### 물건 x 거리 성공률 (성공/시험, 앞뒤·좌우·부호 합)\n')
for o in OBJS:
    print('| %s | ' % o + ' | '.join('%d cm' % d for d in DIST) + ' |')
    print('|---|' + '---|' * len(DIST))
    for m, name in M:
        cells = []
        for d in DIST:
            rs = [r for r in R if mk(r) == m and obj(r) == o and abs(r['off_cm']) == d and not r.get('skip')]
            cells.append('%d/%d' % (sum(r['ok'] for r in rs), len(rs)) if rs else '-')
        print('| %s | ' % name + ' | '.join(cells) + ' |')
    print()
print('### 위치 추정 오차 (첫 시도의 잰 위치 - 정답, cm)\n')
print('| 카메라 값 | 물건 | 평균 | 중앙 | 90% | 최대 | 인식 실패 |')
print('|---|---|---|---|---|---|---|')
for m, name in M[1:]:
    for o in sorted(set(r['item'] for r in R)):
        rs = [r for r in R if mk(r) == m and r['item'] == o and not r.get('skip')]
        e = np.array([r['err_cm'][0] for r in rs if r.get('err_cm')])
        nf = sum(1 for r in rs if r['reason'].startswith('인식 실패'))
        if len(e):
            print('| %s | %s | %.2f | %.2f | %.2f | %.2f | %d/%d |' % (name.split('= ')[1], o, e.mean(), np.median(e), np.percentile(e, 90), e.max(), nf, len(rs)))
if any('lean' in r for r in R):
    print('\n### 수저 기울기별 성공률 (처음 기울인 각, 물리로 통에 기댄 뒤 실제 기울기는 0~25도)\n')
    print('| 방법 | 물건 | 기울기 0 | 기울기 10 |')
    print('|---|---|---|---|')
    for m, name in M:
        for o in [o for o in OBJS if o.startswith(('spoon', 'chop'))]:
            print('| %s | %s | %s | %s |' % (name, o, pct([r for r in R if mk(r) == m and obj(r) == o and r.get('lean') == 0]),
                                           pct([r for r in R if mk(r) == m and obj(r) == o and r.get('lean') == 10])))
print('\n### 걸린 시간 (시뮬 초, 접은 자세 출발 ~ 들어 올림, 성공한 시험만)\n')
ITEMS = sorted(set(r['item'] for r in R))
print('| 방법 | ' + ' | '.join('%s 평균' % i for i in ITEMS) + ' | 한 번에 성공 비율 | 본 횟수 평균 |')
print('|---|' + '---|' * (len(ITEMS) + 2))
for m, name in M:
    rs = [r for r in R if mk(r) == m and r['ok']]
    ts = ['%.1f' % np.mean([r['t'] for r in rs if r['item'] == i]) if any(r['item'] == i for r in rs) else '-' for i in ITEMS]
    one = sum(r['tries'] == 1 for r in rs)
    print('| %s | %s | %d/%d | %.1f |' % (name, ' | '.join(ts), one, len(rs), np.mean([r['looks'] for r in rs]) if rs else 0))
print('\n### 실패 이유\n')
for m, name in M:
    c = collections.Counter(r['reason'].split(':')[0] if not r['reason'].startswith('그리퍼') else r['reason']
                            for r in R if mk(r) == m and not r['ok'] and not r.get('skip'))
    print('- %s: %s' % (name, ', '.join('%s %d' % kv for kv in c.most_common()) or '없음'))
    for o in OBJS:
        c = collections.Counter(r['reason'].split(':')[0] for r in R if mk(r) == m and obj(r) == o and not r['ok'] and not r.get('skip'))
        if c:
            print('  - %s: %s' % (o, ', '.join('%s %d' % kv for kv in c.most_common())))
sk = collections.Counter(obj(r) + ' ' + r['axis'] + '%+d' % r['off_cm'] for r in R if r.get('skip'))
print('- 시험 불가 (옮긴 자리가 판 밖이라 물건이 떨어짐, 표에서 뺌): %s' % ', '.join(sorted(sk)))

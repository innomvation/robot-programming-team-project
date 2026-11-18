#!/usr/bin/env python3
"""trial_runner.py 결과(json 줄) -> 요약 표. usage: summarize.py loc|obj FILE..."""
import json
import sys
from collections import defaultdict

import numpy as np


def load(files):
    out = []
    for f in files:
        for line in open(f):
            if line.strip():
                out.append(json.loads(line))
    return out


def loc(rows):
    by = defaultdict(list)
    for r in rows:
        by[r['method']].append(r)
    print('| 방법 | 시험 | 성공 | 잘못 수렴 | 수렴 시간 중앙/최대 (s) | 위치 오차 중앙/최대 (cm) | 방향 오차 최대 (도) | 2번째 시도 |')
    print('|---|---|---|---|---|---|---|---|')
    for m, rs in by.items():
        ok = [r for r in rs if r['ok']]
        t = [r['time'] for r in ok]
        e = [r['err_cm'] for r in ok]
        print('| %s | %d | %d (%.0f %%) | %d | %.1f / %.1f | %.1f / %.1f | %.1f | %d |' % (
            m, len(rs), len(ok), 100.0 * len(ok) / len(rs), sum(r.get('false_converged', False) for r in rs),
            np.median(t) if t else 0, max(t) if t else 0, np.median(e) if e else 0, max(e) if e else 0,
            max([r['err_deg'] for r in ok]) if ok else 0, sum((r.get('attempt') or 1) > 1 for r in rs)))


def obj(rows):
    by = defaultdict(list)
    for r in rows:
        by[(r.get('tag', ''), r['cond'])].append(r)
    print('| 센서 | 조건 | 시험 | 갱신 | 갱신까지 (s, 위치 찾은 뒤) | 지도 오차 최대 (cm / 도) | 측정 오차 중앙 (cm) | 잘못 갱신 |')
    print('|---|---|---|---|---|---|---|---|')
    for (tag, c), rs in by.items():
        moved = c != 'none'
        upd = [r for r in rs if r['updated']]
        tu = [r['t_update'] for r in upd]
        me = [r['map_err_cm'] for r in rs if r['map_err_cm'] is not None]
        my = [r['map_err_deg'] for r in rs if r['map_err_deg'] is not None]
        mm = [r['meas_err_cm_med'] for r in rs if r['meas_err_cm_med'] is not None]
        fu = sum(len(r['false_updates']) for r in rs)
        print('| %s | %s | %d | %s | %s | %.1f / %.1f | %s | %d |' % (
            tag or '-', c, len(rs), ('%d' % len(upd)) if moved else '-',
            ('%.1f / %.1f' % (np.median(tu), max(tu))) if tu else '-', max(me) if me else -1, max(my) if my else -1,
            ('%.1f' % np.median(mm)) if mm else '-', fu))


if __name__ == '__main__':
    rows = load(sys.argv[2:])
    {'loc': loc, 'obj': obj}[sys.argv[1]](rows)

#!/usr/bin/env python3
"""시험용 시범의 기록 관절값 -> pose_render.py 작업 목록.
에피소드마다 LIMO 를 옮겨서, 그 에피소드가 쥔 컵(시범 FK 의 쥔 손끝 = 컵 축)이 시뮬 식기함의 같은 컵 위에 오게 한다.
usage: make_jobs.py STATES.json OUTDIR JOBS.json [ITEM] [STRIDE]
  STATES.json = real_states.json (state/action/ep/fi), ITEM = cup|plate, STRIDE = 몇 프레임마다 (기본 1)"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import omx_ik  # noqa: E402
import scenario_layout as L  # noqa: E402

st, outdir, jobsf = sys.argv[1:4]
item = sys.argv[4] if len(sys.argv) > 4 else 'cup'
stride = int(sys.argv[5]) if len(sys.argv) > 5 else 1
s = json.load(open(st))
S, A, ep = np.array(s['state']), np.array(s['action']), np.array(s['ep'])
os.makedirs(outdir, exist_ok=True)
jobs, info = [], {}
for e in sorted(set(ep.tolist())):
    idx = np.where(ep == e)[0]
    c = idx[np.where(A[idx, 5] < 0.2)[0][0]]                # 시범이 닫은 프레임
    g = np.array(omx_ik.fk(S[c + 10][:5]))                  # 닫고 10 프레임 뒤 (손가락이 컵에 닿은 뒤) 손끝 = 물건 축
    if item == 'plate':   # 접시는 테두리(가까운 쪽)를 쥔다 -> 접시 중심 = 손끝에서 joint1 반대쪽으로 반지름 - 6 mm
        d = g[:2] - np.array([omx_ik.J1[0], omx_ik.J1_Y])
        g[:2] += d / np.linalg.norm(d) * (L.PLATE_R - 0.006)
    objs = L.ITEMS[item]
    # 시범 손끝과 가장 가까운 시뮬 물건 (LIMO 쪽에서 본 x 위치로 고름: 컵 1 = -0.26, 컵 2 = -0.15)
    st_xy = L.STATIONS[L.ITEM_STATION[item]]
    rel = [np.array(o['xy']) - np.array(st_xy[:2]) for o in objs]
    k = int(np.argmin([abs(r[0] - g[0]) for r in rel]))
    limo = (np.array(objs[k]['xy']) - g[:2]).tolist() + [0.0]
    info[int(e)] = {'close': int(c), 'grasp_fk': g.round(4).tolist(), 'obj': '%s%d' % (item, k + 1), 'limo': limo}
    for i in idx[::stride]:
        jobs.append({'q': S[i].tolist(), 'limo': limo, 'out': os.path.join(os.path.abspath(outdir), '%04d.jpg' % i)})
json.dump(jobs, open(jobsf, 'w'))
print(json.dumps(info))

#!/usr/bin/env python3
"""화면 맞추기용 traj 요청(JSON)을 만든다. 찍힌 문자열을 ROS MCP publish_once(/ts/arm/traj) 의 data 에 넣는다. ROS 없이 돈다.
usage:
  visual_req.py look  <id> <dx 옮긴 양> <joint1 돌린 양>          기준 high 에서 그만큼 옮긴 자세로 가서 5 s 멈췄다 돌아옴 (wrist_snap.py 가 찍음)
  visual_req.py grasp <id> <preset> <dx> <joint1 보정> [put|lift] [되놓을 dx=0.03] [되놓을 joint1 보정=0]
        보정을 넣어 잡기 (put = 들고 3 s 뒤 정해진 자리에 되놓기, lift = 든 채 6 s 멈춤)
"""
import copy
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_traj  # noqa: E402

HIGH = {'tag': 'high', 'q': [-1.2226, 0.0848, 0.2957, 0.6779, -1.3668]}      # plate_1 의 high (기준 사진을 찍은 자세)
PRE = [{"q": [0.0, -0.798, 0.983, 0.939, 0.0], "tag": "raise"}, {"q": [-0.6113, -0.798, 0.983, 0.939, -0.6834], "tag": "rot_mid"},
       {"q": [-1.2226, -0.798, 0.983, 0.939, -1.3668], "tag": "rot"}]
TOL = [0.12, 0.15, 0.12, 0.2, 0.15]


def look(rid, dx, dj1, wait=5.0, speed=0.7, chain=None):
    """chain: None = 가서 wait 초 보고 든 자세로 돌아옴. 'first' = 든 자세에서 가서 3 s 안에 다음 traj 를 기다림 (데몬의 chain).
    'next' = 이미 high 근처에 있음 → 그 자리에서 조금만 옮김 (앞 traj 의 hold 창에 보낸다)."""
    q = [round(float(x), 4) for x in arm_traj.apply_offsets([dict(HIGH)], dx, 0.0, tags=('high',))[0]['q']]
    q[0] = round(q[0] + dj1, 4)
    hi = {"q": q, "tag": "high_c", "g": 0.55}
    if chain is None:
        return {"id": rid, "waypoints": PRE + [dict(hi, wait=wait)], "speed_scale": speed, "end": "fold", "object": "plate", "tol": TOL, "timeout_s": 60}
    return {"id": rid, "waypoints": (PRE if chain == 'first' else []) + [hi], "speed_scale": speed, "end": "hold", "hold_s": 3.0, "chain": True,
            "object": "plate", "tol": TOL, "timeout_s": 60}


def grasp(rid, name, dx, dj1, mode='lift', put_dx=0.03, put_dj1=0.0, from_high=False):
    W = arm_traj.load_preset(name)['waypoints']
    k = next(i for i, w in enumerate(W) if w.get('tag') == 'lift')
    seq = copy.deepcopy(W[:k + 1])
    seq = arm_traj.apply_offsets(seq, dx, 0.0)
    for w in seq:
        if w.get('tag') in ('high', 'pre', 'grasp', 'lift'):
            w['q'] = list(w['q']); w['q'][0] += dj1          # joint5 는 그대로 → 그리퍼가 팔과 같이 돈다
    if mode == 'put':        # 되놓기는 잡은 자리가 아니라 정해진 자리(put_dx, put_dj1)에: 잡은 자리에 놓으면 접시가 매번 바깥으로 밀려난다 (11/18 실물)
        P = {w['tag']: w for w in W if w.get('part') == 'putback'}
        seq[-1]['wait'] = 3.0
        back = arm_traj.apply_offsets(copy.deepcopy([P['lift'], P['putback'], P['high']]), put_dx, 0.0)
        for w in back:
            w['q'] = list(w['q']); w['q'][0] += put_dj1
        seq += back + copy.deepcopy([P['rot'], P['raise_mid'], P['raise']])
    out = []
    for w in seq:
        o = {'q': [round(float(v), 4) for v in w['q']], 'tag': w.get('tag')}
        o.update({key: w[key] for key in ('g', 't', 'grip_t', 'wait', 'check') if key in w})
        out.append(o)
    if from_high:        # 이미 high 근처 (보기 뒤 hold 창에 이어 보냄) → 든 자세에서 가는 앞부분을 뺀다
        k = next(i for i, o in enumerate(out) if o['tag'] == 'pre')
        out = out[k:]
    req = {'id': rid, 'waypoints': out, 'speed_scale': 0.5, 'object': 'plate', 'tol': TOL, 'timeout_s': 70}
    req.update({'end': 'hold', 'hold_s': 6} if mode == 'lift' else {'end': 'fold'})
    return req


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) >= 4 and a[0] == 'look':
        print(json.dumps(look(a[1], float(a[2]), float(a[3]))))
    elif len(a) >= 5 and a[0] == 'grasp':
        print(json.dumps(grasp(a[1], a[2], float(a[3]), float(a[4]), a[5] if len(a) > 5 else 'lift', *[float(v) for v in a[6:8]])))
    else:
        print(__doc__); sys.exit(2)

#!/usr/bin/env python3
"""화면 맞추기용 traj 요청(JSON)을 만든다. 찍힌 문자열을 ROS MCP publish_once(/ts/arm/traj) 의 data 에 넣는다. ROS 없이 돈다.
usage:
  visual_req.py look  <id> <dx 옮긴 양> <joint1 돌린 양>          기준 high 에서 그만큼 옮긴 자세로 가서 5 s 멈췄다 돌아옴 (wrist_snap.py 가 찍음)
  visual_req.py place <id> <left|right> <x> <y> [z_top=0.162]     쥔 물건을 그 점에 놓는 traj (x, y = base_link 기준 물건 가운데)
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


def subdivide(wps, max_step=1.0):
    """이웃한 웨이포인트 사이에서 어느 관절이든 max_step rad 넘게 움직이면 가운데 점을 넣는다 (데몬의 '최대 점프' 1.30 rad 검사에 안 걸리게).
    11/18 실물: carry 의 high → rot 에서 joint2 가 1.44 rad 라 거부됐다 (dx 가 크면 high 자세가 많이 뻗는다)."""
    out = []
    for w in wps:
        if out:
            a, b = out[-1]['q'], w['q']
            n = int(max(abs(x - y) for x, y in zip(a, b)) / max_step) + 1
            for k in range(1, n):
                out.append({'q': [round(x + (y - x) * k / n, 4) for x, y in zip(a, b)], 'tag': '%s_sub%d' % (w.get('tag') or 'wp', k)})
        out.append(w)
    return out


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
    if mode == 'carry':      # 되놓지 않고 쥔 채 든 기본 자세로: 들고 1 s (그리퍼 값 판정) → 위로 → 든 높이에서 앞으로 돌림 (접는 쪽으로 내리지 않는다)
        P = {w['tag']: w for w in W if w.get('part') == 'putback'}
        seq[-1]['wait'] = 1.0
        up = arm_traj.apply_offsets(copy.deepcopy([P['high']]), dx, 0.0, tags=('high',))
        up[0]['q'] = list(up[0]['q']); up[0]['q'][0] += dj1
        seq += up + copy.deepcopy([P['rot'], P['raise_mid'], P['raise']])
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
    req = {'id': rid, 'waypoints': subdivide(out), 'speed_scale': 0.5, 'object': 'plate', 'tol': TOL, 'timeout_s': 70}
    req.update({'end': 'hold', 'hold_s': 6} if mode == 'lift' else {'end': 'fold'})
    return req


def place(rid, side, x, y, z_top=0.162, name='plate_1', radius=0.07, at='center', speed=0.5):
    """쥔 물건을 놓는다: 든 기본 자세 → 든 높이에서 그쪽으로 돌림 → 놓을 점 위 8 cm → 천천히 내림 → 그리퍼 열기 → 위로 → 든 기본 자세.
    side 'left'|'right' (y 부호와 맞아야 함). x, y = LIMO base_link 기준 m (x 앞, y 왼쪽). z_top = 놓을 면의 바닥에서 높이 m.
    at 'center' = (x, y) 가 물건 가운데 → 손끝은 joint1 쪽으로 radius 만큼 안쪽 (접시는 로봇 쪽 테두리를 쥐고 있어 가운데가 바깥에 있다. 11/18 가정, 확인 필요).
    at 'tip' = (x, y) 가 손끝. 손목 굴림(joint5)과 숙임은 잡을 때 값 그대로 → 물건이 잡을 때처럼 수평."""
    import math
    import omx_ik
    if side not in ('left', 'right') or (y > 0) != (side == 'left'):
        raise ValueError('side %r 와 y %.3f 의 방향이 안 맞음 (왼쪽 = y +)' % (side, y))
    W = arm_traj.load_preset(name)['waypoints']
    T = {w['tag']: w for w in W if not w.get('part')}
    pb = next(w for w in W if w.get('tag') == 'putback')
    q5 = float(T['grasp']['q'][4]); pitch = sum(float(v) for v in pb['q'][1:4])
    dz_put = omx_ik.fk([float(v) for v in pb['q']])[2] - omx_ik.fk([float(v) for v in T['grasp']['q']])[2]    # 놓을 때 잡을 때보다 얼마나 위에서 여나
    z_grasp_over_top = omx_ik.fk([float(v) for v in T['grasp']['q']])[2] - (0.16 - 0.145)                    # 식기함 판(16 cm) 위에서 잡은 높이
    z = (z_top - 0.145) + z_grasp_over_top + dz_put
    if at == 'center':
        jx, jy = omx_ik.J1[0], omx_ik.J1_Y
        d = math.hypot(x - jx, y - jy)
        x, y = x - radius * (x - jx) / d, y - radius * (y - jy) / d
    qp = [round(float(v), 4) for v in omx_ik.ik_q5(x, y, z, q5, pitch)]
    qh = [round(float(v), 4) for v in omx_ik.ik_q5(x, y, z + 0.08, q5, pitch)]
    up = [float(v) for v in T['raise']['q'][1:4]]                      # 든 높이의 팔 모양
    side_q = [qp[0]] + up + [q5]; mid_q = [round(qp[0] / 2, 4)] + up + [round(q5 / 2, 4)]
    wps = [{'q': T['raise']['q'], 'tag': 'raise'}, {'q': mid_q, 'tag': 'turn_mid'}, {'q': side_q, 'tag': 'turn'}, {'q': qh, 'tag': 'place_high'},
           {'q': qp, 'tag': 'place', 't': 2.0, 'g': 0.55, 'grip_t': 0.8}, {'q': qh, 'tag': 'place_high'}, {'q': side_q, 'tag': 'turn'},
           {'q': mid_q, 'tag': 'turn_mid'}, {'q': T['raise']['q'], 'tag': 'raise'}]
    return {'id': rid, 'waypoints': subdivide(wps), 'speed_scale': speed, 'end': 'fold', 'object': 'plate', 'tol': TOL, 'timeout_s': 70,
            'place': {'tip_xy': [round(x, 4), round(y, 4)], 'tip_z': round(z, 4), 'side': side}}


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) >= 4 and a[0] == 'look':
        print(json.dumps(look(a[1], float(a[2]), float(a[3]))))
    elif len(a) >= 5 and a[0] == 'grasp':
        print(json.dumps(grasp(a[1], a[2], float(a[3]), float(a[4]), a[5] if len(a) > 5 else 'lift', *[float(v) for v in a[6:8]])))
    elif len(a) >= 5 and a[0] == 'place':
        print(json.dumps(place(a[1], a[2], float(a[3]), float(a[4]), *[float(v) for v in a[5:6]])))
    else:
        print(__doc__); sys.exit(2)

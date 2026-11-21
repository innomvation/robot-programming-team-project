#!/usr/bin/env python3
"""화면 맞추기·집기·놓기용 traj 요청(JSON)을 만든다. ROS 없이 돈다 (손목 카메라 노드 wrist_vision_node.py 와 데스크탑이 같이 쓴다).
미리 만든 잡기 순서(config/grasp_seqs/<preset>.json)의 웨이포인트를 그대로 쓰되, 보정값(dx, joint1)을 넣고 순서를 다시 엮는다.
usage:
  visual_req.py look  <id> <dx 옮긴 양> <joint1 돌린 양> [preset=plate_1]   그 물체의 high 자세에서 그만큼 옮긴 자세로 가서 5 s 멈췄다 돌아옴
  visual_req.py grasp <id> <preset> <dx> <joint1 보정> [put|lift|carry]       보정을 넣어 잡기 (put = 들고 되놓기, lift = 든 채 6 s, carry = 쥔 채 든 기본 자세)
  visual_req.py place <id> <left|right> <x> <y> [z_top=0.162]              쥔 물건을 그 점에 놓는 traj (x, y = base_link 기준 물건 가운데)
물체마다 웨이포인트 수가 다르다 (rot_mid, high_mid 가 여러 개이거나 없음). 그래서 이름으로 찾지 않고 순서로 자른다:
  접근 = 처음 ~ 마지막 'high', 그다음 pre → grasp → lift. 돌아오는 길 = 접근을 거꾸로.
"""
import copy
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_traj  # noqa: E402

TOL = [0.12, 0.15, 0.12, 0.2, 0.15]
# 회전할 때의 팔 모양 (joint2, joint3, joint4). 11/18 리드가 모터 힘을 빼고 손으로 잡아 준 자세 [0.207, -1.755, 1.063, 0.531, 0.037] 에서 읽었다:
# 어깨(12번)를 뒤로 끝까지 젖히고 팔꿈치(13번)를 접은 채로 11번을 돌린다. 14번은 이 자세에서 자유 (읽은 값을 쓴다).
# joint2 는 읽은 값 -1.755 가 코드 한계(-1.68)를 넘어 한계 안쪽 -1.62 를 쓴다 (약 8도 덜 젖힘: -1.66 은 팔이 처져 실제 값이 한계에 걸쳤다, 확인 필요).
TURN = [-1.62, 1.063, 0.531]
# 꺾인 곳 둥글게 하는 비율 (arm_traj.blend_corners). '모양 바꾸기 → 회전 → 모양 바꾸기' 처럼 관절이 차례로 움직이는 옮기는 길에만 준다.
# 물체 쪽으로 내려가는 high·pre·down·grasp 는 사람이 정한 길 그대로 지나가야 해서 주지 않는다 (11/18: 뒤로 덜 빠져 컵을 쳤다).
BLEND = 0.3


def subdivide(wps, max_step=1.0):
    """이웃한 웨이포인트 사이에서 어느 관절이든 max_step rad 넘게 움직이면 가운데 점을 넣는다 (데몬의 '최대 점프' 1.30 rad 검사에 안 걸리게).
    11/18 실물: carry 의 high → rot 에서 joint2 가 1.44 rad 라 거부됐다 (dx 가 크면 high 자세가 많이 뻗는다)."""
    out = []
    for w in wps:
        prev = next((o for o in reversed(out) if 'q' in o), None)
        if prev is not None and 'q' in w:
            a, b = prev['q'], w['q']
            n = int(max(abs(x - y) for x, y in zip(a, b)) / max_step) + 1
            for k in range(1, n):
                out.append({'q': [round(x + (y - x) * k / n, 4) for x, y in zip(a, b)], 'tag': '%s_sub%d' % (w.get('tag') or 'wp', k)})
        out.append(w)
    return out


def elbow_first(wps, min_dq2=0.3, eps=0.02, lead=0.3, tail=0.85):
    """12번 모터(joint2, 어깨)보다 13번(joint3, 팔꿈치)이 먼저 움직이게 한다 (11/18 리드 지시: ID12 과부하 이력 + 낮게 뻗은 채 어깨를 돌리면 주변 물건을 친다).
    이웃한 두 자세 a → b 에서 joint2 가 min_dq2 넘게 움직이면 중간 점을 넣는다:
      ① 팔꿈치는 둘 중 더 올라간 값(joint3 가 작은 쪽)까지 다 올리고, 그동안 나머지 관절은 lead (30 %) 만큼만 간다
      ② (내려가야 하면) 팔꿈치는 올린 채로 나머지 관절이 tail (85 %) 까지 간다  ③ b 에서 팔꿈치를 내림.
    처음에는 한 모터씩 다 끝난 뒤 다음이 시작하게 나눴더니 점마다 멈춰 뚝뚝 끊겼다 (11/18 리드: "왜 뚝뚝 끊기냐").
    어깨가 중간 점들을 같은 방향으로 지나가게 하면 궤적(arm_traj.Smooth)이 그 점에서 멈추지 않고 이어 간다 → 순서는 지키면서 연속으로 움직인다."""
    out = []
    for w in wps:
        prev = next((o for o in reversed(out) if 'q' in o), None)
        if prev is not None and 'q' in w:
            a, b = prev['q'], w['q']
            if abs(b[1] - a[1]) > min_dq2:
                up = min(a[2], b[2])
                mix = lambda f: [x + (y - x) * f for x, y in zip(a, b)]  # noqa: E731
                if a[2] - up > eps:
                    q = mix(lead); q[2] = up
                    out.append({'q': [round(v, 4) for v in q], 'tag': '%s_elbow_up' % (w.get('tag') or 'wp')})
                if b[2] - up > eps:
                    q = mix(tail); q[2] = up
                    out.append({'q': [round(v, 4) for v in q], 'tag': '%s_shoulder' % (w.get('tag') or 'wp')})
        out.append(w)
    return out


def parts(name):
    """preset → (preset 전체, 접근 웨이포인트 [.. high], pre, grasp, lift, putback). 접근의 마지막이 그 물체를 내려다보는 high 자세."""
    p = arm_traj.load_preset(name)
    W = p['waypoints']
    main = [w for w in W if not w.get('part')]
    kh = max(i for i, w in enumerate(main) if w.get('tag') == 'high')
    one = lambda tag: next(w for w in main[kh:] if w.get('tag') == tag)  # noqa: E731
    pb = next(w for w in W if w.get('tag') == 'putback')
    return p, _turn_shape(main[:kh + 1]), one('pre'), one('grasp'), one('lift'), pb


def _turn_shape(wps):
    """든 높이에서 도는 구간 (preset 의 raise·rot_mid·rot: 팔 모양이 든 기본 자세와 같은 점들) 의 팔 모양을 TURN 으로 바꾼다.
    그래서 순서가 '든 기본 자세 → 그 자리에서 TURN 모양 → TURN 모양으로 회전 → 물체 쪽으로 내림' 이 된다."""
    first = wps[0]['q']
    out = []
    for w in wps:
        q = [float(v) for v in w['q']]
        if all(abs(q[k] - float(first[k])) < 0.06 for k in (1, 2, 3)):
            w = dict(w, q=[q[0]] + TURN + [q[4]])
        out.append(w)
    return out


def _bare(w, tag=None):
    return {'q': [float(v) for v in w['q']], 'tag': tag or w.get('tag')}


def _via(w, tag=None):
    """옮기는 길의 점: 멈추지 않고 둥글게 지나간다 (11/19 리드 '조금 가다 멈추고')."""
    return dict(_bare(w, tag), blend=BLEND)


def _back(approach):
    """접근을 거꾸로 (high 는 빼고): 든 높이로 올라와 든 기본 자세까지."""
    return [_via(w) for w in reversed(approach[:-1])]


def _shift(wps, dx, dj1, tags):
    """tags 의 웨이포인트를 손끝 기준 dx (팔 축에서 바깥 +) 만큼, joint1 을 dj1 만큼 옮긴다. joint5 는 그대로 → 그리퍼가 팔과 같이 돈다."""
    out = arm_traj.apply_offsets(copy.deepcopy(wps), dx, 0.0, tags=tags)
    for w in out:
        if w.get('tag') in tags:
            w['q'] = [float(v) for v in w['q']]
            w['q'][0] += dj1
    return out


def _clean(wps):
    out = []
    for w in wps:
        o = {'q': [round(float(v), 4) for v in w['q']], 'tag': w.get('tag')}
        o.update({k: w[k] for k in ('g', 't', 'grip_t', 'wait', 'check', 'g_move', 'blend') if k in w})
        out.append(o)
    return subdivide(elbow_first(out))


def look(rid, dx, dj1, wait=5.0, speed=0.7, chain=None, name='plate_1', dq3=0.0, open_g=0.55, ref_u=None):
    """chain: None = 가서 wait 초 보고 든 자세로 돌아옴. 'first' = 든 자세에서 가서 3 s 안에 다음 traj 를 기다림 (데몬의 chain).
    'next' = 이미 high 근처에 있음 → 그 자리에서 조금만 옮김 (앞 traj 의 hold 창에 보낸다).
    dq3: 보는 자세에서 팔꿈치(joint3)를 더 올리는 양 (음수 = 올림). 컵은 high 에서 너무 가까워 화면 절반을 채워서 -0.5 로 올려 컵 전체를 본다 (11/18).
    open_g: 내려가기 전에 벌려 둘 그리퍼 값.
    ref_u: dq3 를 쓸 때의 기준 (dx, dj1). 보는 자세 = 기준에서 dq3 만큼 올린 자세를 손끝 높이·숙임·손목 굴림은 그대로 둔 채 수평으로만 옮긴 것.
      처음에는 dx 를 준 high 에 dq3 를 더했더니 dx 마다 카메라 높이·기울기가 달라져, 화면에서 맞춘 자리가 실제로는 다른 자리였다
      (11/18 컵: 화면 오차 2 px 까지 맞췄는데 컵이 20 % 작게 보였고 빈손). 수평으로만 옮기면 화면에서 맞으면 실제로도 맞는다."""
    p, approach, _, _, _, _ = parts(name)
    hi = _shift([_bare(approach[-1], 'high')], dx, dj1, ('high',))[0]
    q = list(hi['q']); q[2] += dq3
    if dq3 and ref_u is not None:
        import omx_ik
        r0 = _shift([_bare(approach[-1], 'high')], float(ref_u[0]), float(ref_u[1]), ('high',))[0]['q']
        qr = list(r0); qr[2] += dq3
        x, y, z = omx_ik.fk(qr); pitch = qr[1] + qr[2] + qr[3]
        jx, jy = omx_ik.J1[0], omx_ik.J1_Y
        rr, aa = math.hypot(x - jx, y - jy) + (dx - float(ref_u[0])), math.atan2(y - jy, x - jx) + (dj1 - float(ref_u[1]))
        q = list(omx_ik.ik_q5(jx + rr * math.cos(aa), jy + rr * math.sin(aa), z, qr[4], pitch))
    hi = {'q': q, 'tag': 'high_c', 'g': open_g, 'g_move': True}   # 빈손: 가는 동안 그리퍼를 연다 (따로 멈춰 열지 않음)
    pre = [_via(w) for w in approach[:-1]]
    base = {'id': rid, 'speed_scale': speed, 'object': p.get('object', 'plate'), 'tol': TOL, 'timeout_s': 60}
    if chain is None:
        return dict(base, waypoints=_clean(pre + [dict(hi, wait=wait)]), end='fold')
    return dict(base, waypoints=_clean((pre if chain == 'first' else []) + [hi]), end='hold', hold_s=3.0, chain=True)


def grasp(rid, name, dx, dj1, mode='lift', put_dx=None, put_dj1=None, from_high=False, open_g=None):
    """mode put: 들고 3 s 뒤 되놓기 (put_dx, put_dj1 자리에. 안 주면 잡은 자리). 접시는 잡은 자리에 놓으면 매번 바깥으로 밀려나 고정 자리(0.03, 0)를 준다 (11/18).
    mode carry: 되놓지 않고 쥔 채 든 기본 자세로 (접는 쪽으로 내리지 않는다). mode lift: 든 채 6 s 멈춤.
    from_high: 이미 high 근처 (보기 뒤 hold 창에 이어 보냄) → 든 자세에서 가는 앞부분을 뺀다.
    open_g: 내려가기 전과 놓을 때 그리퍼를 벌리는 값 (기본 preset 의 0.55, 최대 0.70). 컵은 쥔 값이 0.38~0.45 라 0.55 로는 여유가 거의 없다 (11/18 빈손 5번)."""
    p, approach, pre, gr, lift, pb = parts(name)
    put_dx = dx if put_dx is None else put_dx
    put_dj1 = dj1 if put_dj1 is None else put_dj1
    hi = approach[-1]
    og = 0.55 if open_g is None else float(open_g)
    seq = [] if from_high else [_via(w) for w in approach[:-1]] + _shift([dict(_bare(hi), g=og, g_move=True)], 0.0, dj1, ('high',))
    seq += _shift([copy.deepcopy(pre), copy.deepcopy(gr), copy.deepcopy(lift)], dx, dj1, ('pre', 'grasp', 'lift'))
    if mode == 'put':
        seq[-1]['wait'] = 3.0
        seq += _shift([_bare(lift), dict(copy.deepcopy(pb), g=og)], put_dx, put_dj1, ('lift', 'putback'))
        seq += _shift([_bare(hi)], 0.0, put_dj1, ('high',)) + _back(approach)
    elif mode == 'carry':
        seq[-1]['wait'] = 1.0
        seq += _shift([_bare(hi)], dx, dj1, ('high',)) + _back(approach)
    req = {'id': rid, 'waypoints': _clean(seq), 'speed_scale': 0.5, 'object': p.get('object', 'plate'), 'tol': TOL, 'timeout_s': 70}
    req.update({'end': 'hold', 'hold_s': 6} if mode == 'lift' else {'end': 'fold'})
    return req


def place(rid, side, x, y, z_top=0.162, name='plate_1', radius=0.07, at='center', speed=0.5):
    """쥔 물건을 놓는다: 든 기본 자세 → 든 높이에서 그쪽으로 돌림 → 놓을 점 위 8 cm → 천천히 내림 → 그리퍼 열기 → 위로 → 든 기본 자세.
    side 'left'|'right' (y 부호와 맞아야 함). x, y = LIMO base_link 기준 m (x 앞, y 왼쪽). z_top = 놓을 면의 바닥에서 높이 m.
    at 'center' = (x, y) 가 물건 가운데 → 손끝은 joint1 쪽으로 radius 만큼 안쪽 (접시는 로봇 쪽 테두리를 쥐고 있어 가운데가 바깥에 있다. 11/18 가정, 확인 필요).
    at 'tip' = (x, y) 가 손끝. 손목 굴림(joint5)과 숙임은 잡을 때 값 그대로 → 물건이 잡을 때처럼 수평."""
    import omx_ik
    if side not in ('left', 'right') or (y > 0) != (side == 'left'):
        raise ValueError('side %r 와 y %.3f 의 방향이 안 맞음 (왼쪽 = y +)' % (side, y))
    p, approach, _, gr, _, pb = parts(name)
    raise_q = [float(v) for v in approach[0]['q']]          # 회전 모양 (TURN), joint1 = 0
    q5 = float(gr['q'][4]); pitch = sum(float(v) for v in pb['q'][1:4])
    zg = omx_ik.fk([float(v) for v in gr['q']])[2]
    dz_put = omx_ik.fk([float(v) for v in pb['q']])[2] - zg                 # 놓을 때 잡을 때보다 얼마나 위에서 여나
    z = (z_top - 0.145) + (zg - (0.16 - 0.145)) + dz_put                    # 잡을 때 식기함 판(16 cm) 위 높이를 그대로
    if at == 'center':
        jx, jy = omx_ik.J1[0], omx_ik.J1_Y
        d = math.hypot(x - jx, y - jy)
        x, y = x - radius * (x - jx) / d, y - radius * (y - jy) / d
    qp = [float(v) for v in omx_ik.ik_q5(x, y, z, q5, pitch)]
    qh = [float(v) for v in omx_ik.ik_q5(x, y, z + 0.08, q5, pitch)]
    side_q = [qp[0]] + raise_q[1:4] + [q5]
    mid_q = [qp[0] / 2] + raise_q[1:4] + [q5 / 2]
    wps = [{'q': raise_q, 'tag': 'raise', 'blend': BLEND}, {'q': mid_q, 'tag': 'turn_mid'}, {'q': side_q, 'tag': 'turn', 'blend': BLEND}, {'q': qh, 'tag': 'place_high'},
           {'q': qp, 'tag': 'place', 't': 2.0, 'g': 0.55, 'grip_t': 0.8}, {'q': qh, 'tag': 'place_high'}, {'q': side_q, 'tag': 'turn', 'blend': BLEND},
           {'q': mid_q, 'tag': 'turn_mid'}, {'q': raise_q, 'tag': 'raise'}]   # 놓기(쥔 뒤 열기)는 팔을 세운 채로
    return {'id': rid, 'waypoints': _clean(wps), 'speed_scale': speed, 'end': 'fold', 'object': p.get('object', 'plate'), 'tol': TOL, 'timeout_s': 70,
            'place': {'tip_xy': [round(x, 4), round(y, 4)], 'tip_z': round(z, 4), 'side': side}}



def cup_axis(name, dx, dj1):
    """위에서 잡는 preset 의 grasp 자세에 (dx, dj1) 을 준 손끝 = 물체의 축 (x, y) — 위에서 잡을 때 손끝이 물체 가운데에 온다."""
    import omx_ik
    _, _, _, gr, _, _ = parts(name)
    q = _shift([copy.deepcopy(gr)], dx, dj1, ('grasp',))[0]['q']
    x, y, _ = omx_ik.fk([float(v) for v in q])
    return x, y


def side(rid, x, y, mode='put', h=0.07, pitch=0.15, back=0.07, z_board=0.16, open_g=0.70, speed=0.5, name='cup_2', from_see=None):
    """옆에서 잡기 (11/18 리드: 위에서 아래가 아니라 옆 부분을 잡자). 그리퍼를 거의 수평(숙임 pitch rad)으로 눕혀
    LIMO 쪽에서 물체 축 (x, y) 을 향해 back 만큼 뒤에서 수평으로 밀고 들어가 판 위 h 높이의 몸통을 쥔다. 손목 굴림 0 (손가락이 좌우로 닫힘).
    위에서 잡을 때는 손가락 사이에 물체 가운데가 와야 했지만, 옆에서는 몸통 지름 전체가 손가락 사이에 들어가 오차에 덜 민감하다.
    순서: 든 기본 자세 → 회전 모양(TURN)으로 그쪽까지 돌림 → 뒤·위 → 뒤 → 앞으로 밀어 넣기 → 쥠 → 들기 →
      put: 내려놓고 열고 뒤로 빼기 / carry: 쥔 채로 → 위로 → 회전 모양 → 든 기본 자세. from_see: 보는 자세에서 이어 갈 때 그 자세 (앞부분 생략)."""
    import omx_ik
    jx, jy = omx_ik.J1[0], omx_ik.J1_Y
    r, a = math.hypot(x - jx, y - jy), math.atan2(y - jy, x - jx)
    z = z_board + h - 0.145
    at = lambda rr, zz: [round(float(v), 4) for v in omx_ik.ik_q5(jx + rr * math.cos(a), jy + rr * math.sin(a), zz, 0.0, pitch)]  # noqa: E731
    q_up, q_back, q_in, q_lift = at(r - back, z + 0.05), at(r - back, z), at(r, z), at(r, z + 0.05)
    turn = [q_up[0]] + TURN + [0.0]
    # from_see: 보는 자세에서 이어 갈 때는 그 자리에서 회전 모양으로 올렸다가 내려간다 (보는 자세에서 바로 눕히면 한 번에 너무 크게 움직여 거부됨)
    approach = [{'q': turn, 'tag': 'turn'}] if from_see else [{'q': [0.0] + TURN + [0.0], 'tag': 'raise'}, {'q': [q_up[0] / 2] + TURN + [0.0], 'tag': 'turn_mid'}, {'q': turn, 'tag': 'turn'}]
    seq = approach + [{'q': q_up, 'tag': 'side_up', 'g': open_g, 'g_move': True}, {'q': q_back, 'tag': 'pre'},
                      {'q': q_in, 'tag': 'grasp', 't': 2.0, 'g': -0.14, 'grip_t': 1.0},
                      {'q': q_lift, 'tag': 'lift', 't': 1.0, 'check': True, 'wait': 3.0 if mode == 'put' else 1.0}]
    if mode == 'put':
        seq += [{'q': q_in, 'tag': 'putback', 't': 1.0, 'g': open_g, 'grip_t': 0.8}, {'q': q_back, 'tag': 'side_out', 't': 1.5}, {'q': q_up, 'tag': 'side_up'}]
    else:
        seq += [{'q': at(r - 0.02, z + 0.08), 'tag': 'side_up'}]
    seq += [{'q': turn, 'tag': 'turn'}, {'q': [q_up[0] / 2] + TURN + [0.0], 'tag': 'turn_mid'}, {'q': [0.0] + TURN + [0.0], 'tag': 'raise'}]
    return {'id': rid, 'waypoints': _clean(seq), 'speed_scale': speed, 'end': 'fold', 'object': 'cup', 'tol': TOL, 'timeout_s': 110,
            'side': {'axis': [round(x, 4), round(y, 4)], 'r': round(r, 4), 'z_board': z_board, 'h': h}}




# ---------------------------------------------------------------- 보정 범위: 숫자 한계 대신 실제로 닿는지 (11/18 리드: "주차는 정확했고 6 cm 정도는 팔이 잡아야")
_CFG = None


def _cfg():
    global _CFG
    if _CFG is None:
        import yaml
        d = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'arm_daemon.yaml')))
        _CFG = (arm_traj.settings(d), [float(v) for v in d['fold_q']], float(d.get('gripper_open_max', 0.70)))
    return _CFG


def grasp_feasible(name, gdx, gj1, mode='put', q_from=None, open_g=None):
    """보정 (gdx, gj1) 로 보기 자세 → 잡기 동작이 팔 데몬 검사(관절 한계·점프·바닥·LIMO 몸통)를 통과하나. 통과면 None, 아니면 이유.
    데몬과 같은 검사를 미리 돌린다 → 숫자로 정한 보정 한계 (앞뒤 ±6 cm, 회전 ±0.3 rad) 대신 팔이 실제로 닿는 데까지 받는다."""
    c, fq, gmax = _cfg()
    try:
        _, approach, _, _, _, _ = parts(name)
        hi = _shift([_bare(approach[-1], 'high')], gdx, gj1, ('high',))[0]['q']
        g = grasp('chk', name, gdx, gj1, mode, from_high=True, open_g=open_g)
        arm_traj.plan(dict(g), hi, 0.55, fq, c, gmax)
        lk = {'id': 'chk', 'waypoints': _clean([_via(w) for w in approach[:-1]] + [{'q': hi, 'tag': 'high_c', 'g': 0.55, 'g_move': True}]), 'speed_scale': 1.0,
              'end': 'hold', 'hold_s': 0.0, 'tol': TOL}
        arm_traj.plan(dict(lk), q_from or fq, 0.55, fq, c, gmax)
    except Exception as e:      # TrajRefused, IK ValueError
        return str(e)[:160]
    return None


def need_move_q(q_ref, dr, dj1):
    """물건 공통: 기준 쥐는 자세 q_ref 의 손끝에서 (팔 축에서 바깥 dr m, joint1 dj1 rad) 만큼 옮겨 있는 물체를 기준 자리로 오게 하는 LIMO 이동량 (m, 앞 +, 왼쪽 +).
    LIMO 가 (dx, dy) 움직이면 물체는 LIMO 기준으로 (-dx, -dy) 옮겨 보이므로, 필요한 이동 = 지금 물체 자리 - 기준 자리."""
    import omx_ik
    x0, y0, _ = omx_ik.fk([float(v) for v in q_ref]); jx, jy = omx_ik.J1[0], omx_ik.J1_Y
    r, a = math.hypot(x0 - jx, y0 - jy) + dr, math.atan2(y0 - jy, x0 - jx) + dj1
    return {'dx': round(jx + r * math.cos(a) - x0, 3), 'dy': round(jy + r * math.sin(a) - y0, 3)}


def plan_chain(reqs, q_from, g_from=0.55):
    """traj 요청들을 차례로 (앞 요청의 끝 자세에서 다음 요청) 팔 데몬과 같은 검사로 미리 본다. 통과면 None, 아니면 이유. 모든 물건 공통."""
    c, fq, gmax = _cfg()
    q = [float(v) for v in q_from]; g = g_from
    try:
        for r in reqs:
            arm_traj.plan(dict(r), q, g, fq, c, gmax)
            last = r['waypoints'][-1]; q = [float(v) for v in last['q']]
            g = next((w['g'] for w in reversed(r['waypoints']) if 'g' in w), g)
    except Exception as e:
        return str(e)[:160]
    return None


def taught_feasible(T, dr, dj1, mode='put', dq5=0.0):
    """손으로 가르친 자세 물건 (taught): pre 에서 (dr, dj1) 로 내려가 쥐고 → 들기 (또는 물러나기) 가 검사를 통과하나. 통과면 None."""
    try:
        pre = _rot5(shift_pose(T['pre'], 0.0, dj1), dq5)
        ap = taught_approach('chk', T, dr, dj1, from_pre=True, dq5=dq5); gq = ap['waypoints'][-1]['q']
    except Exception as e:
        return str(e)[:160]
    return plan_chain([ap, taught_lift('chk2', T, gq, dj1)], pre, float(T.get('open_g', 0.55))) or plan_chain([taught_retreat('chk3', T, gq, dj1)], gq, -0.06)


def need_move(name, gdx, gj1, dx_ok, dj1_ok):
    """물체가 기준 자리 (dx_ok, dj1_ok 로 잡히던 곳) 에서 (gdx, gj1) 자리로 옮겨 있을 때, LIMO 가 얼마나 움직이면 기준 자리로 돌아오나 (LIMO base 기준 m, dx 앞 +, dy 왼쪽 +).
    LIMO 가 (dx, dy) 움직이면 물체는 LIMO 기준으로 (-dx, -dy) 옮겨 보이므로, 필요한 이동 = 지금 물체 자리 - 기준 자리."""
    _, _, _, gr, _, _ = parts(name)
    q0 = _shift([copy.deepcopy(gr)], dx_ok, dj1_ok, ('grasp',))[0]['q']
    return need_move_q(q0, gdx - dx_ok, gj1 - dj1_ok)


# ---------------------------------------------------------------- 사람이 손으로 잡아 준 자세로 잡기 (config/visual_teach/<preset>_taught.json)
def shift_pose(q, dr=0.0, dj1=0.0, q4min=-1.80):
    """자세 q 의 손끝을 팔 축에서 바깥으로 dr m 옮기고 joint1 을 dj1 rad 돌린 자세. 숙임은 처음 값에서 손목(14번)이 한계 안에 들 때까지만 바꾼다."""
    import omx_ik
    q = [float(v) for v in q]
    if dr:
        x, y, z = omx_ik.fk(q); jx, jy = omx_ik.J1[0], omx_ik.J1_Y
        r, a = math.hypot(x - jx, y - jy) + dr, math.atan2(y - jy, x - jx)
        p0 = q[1] + q[2] + q[3]; best = None
        for k in range(40):
            for p in (p0 + 0.01 * k, p0 - 0.01 * k):
                try:
                    t = omx_ik.ik_q5(jx + r * math.cos(a), jy + r * math.sin(a), z, q[4], p)
                    if t[3] >= q4min:
                        best = list(t); break
                except ValueError:
                    pass
            if best:
                break
        if best is None:
            raise ValueError('손끝을 %.3f m 옮긴 자세를 못 만듦' % dr)
        q = best
    q[0] += dj1
    return [round(v, 4) for v in q]


def _taught_req(rid, wps, end='hold', hold_s=3.0, chain=True, speed=0.4, T=None):
    out = []
    for w in wps:
        o = dict(w)
        if 'q' in w:
            o['q'] = [round(float(v), 4) for v in w['q']]
        out.append(o)
    req = {'id': rid, 'waypoints': subdivide(out), 'speed_scale': speed, 'end': end, 'object': (T or {}).get('object', 'cup'),
           'tol': [0.06, 0.06, 0.06, 0.18, 0.08], 'timeout_s': 110, 'body_margin': float((T or {}).get('body_margin', 0.015))}
    if (T or {}).get('arrive'):         # 자세 파일에 "arrive": "settled" 를 쓰면 처짐으로 tol 밖이어도 멈췄으면 도착 (arm_daemon.md 9-21, 기본은 꺼짐)
        req['arrive'] = T['arrive']
    if end == 'hold':
        req.update(hold_s=hold_s, chain=chain)
    return req


def _rot5(q, dq5):
    """손목 굴림(joint5)만 dq5 더한 자세 (숟가락·젓가락 방향 맞추기, OBB)."""
    q = list(q); q[4] = round(q[4] + dq5, 4)
    return q


def taught_approach(rid, T, dr=0.0, dj1=0.0, start_q=None, from_pre=False, speed=0.4, dq5=0.0):
    """(지금 자세 →) 운반 자세 → 그 모양으로 pre 쪽까지 회전 → pre → down (1.5 s 멈춤: 처짐이 멎게) → grasp 에서 쥐기 → 3 s 기다림 (그 안에 다음을 이어 보냄).
    사람이 보여 준 순서 그대로 움직인다 ('팔꿈치 먼저' 규칙은 쓰지 않음: 그 규칙 때문에 팔꿈치가 먼저 펴져 그리퍼가 컵 위로 나갔다, 11/18).
    dr, dj1 = 다시 잡을 때 down·grasp 를 옮기는 양. dq5 = 물체 방향에 맞춰 손목을 돌리는 양 (pre 에서 이미 돌려 둔다 → 공중에서 돌고 내려간다)."""
    og = float(T.get('open_g', 0.55)); carry, pre = T['carry'], _rot5(shift_pose(T['pre'], 0.0, dj1), dq5)
    wps = []
    if not from_pre:
        if start_q is not None:
            wps.append({'q': start_q})
        wps += [{'q': carry, 'blend': BLEND}, {'q': [pre[0]] + list(carry[1:4]) + [pre[4]], 'blend': BLEND}]
    # 빈손: pre 로 가는 동안 그리퍼를 연다 (g_move)
    wps += [{'q': pre, 'tag': 'pre', 'g': og, 'g_move': True}, {'q': _rot5(shift_pose(T['down'], dr, dj1), dq5), 'tag': 'down', 't': 3.0, 'wait': 1.5},
            {'q': _rot5(shift_pose(T['grasp'], dr, dj1), dq5), 'tag': 'grasp', 't': 1.0, 'g': -0.14, 'grip_t': 1.2}]
    return _taught_req(rid, wps, speed=speed, T=T)


def taught_look(rid, T, look_q, start_q=None, speed=0.4):
    """보기 자세로 가서 멈춤 (그 뒤 사진·판단, 다음 traj 를 이어 보낸다). 빈손이라 가는 동안 그리퍼를 연다.
    start_q 가 있으면 (운반 자세 쪽에서 출발) 운반 자세 → 그 모양으로 회전 → pre → look. 없으면 (pre 근처에서 이어 감) pre → look.
    pre 를 거치는 것은 리드가 보여 준 길 (뒤로 빠진 위에서 내려옴) 을 벗어나지 않으려고."""
    og = float(T.get('open_g', 0.55)); carry, pre = T['carry'], list(T['pre'])
    wps = []
    if start_q is not None:
        wps += [{'q': start_q}, {'q': carry, 'blend': BLEND}, {'q': [pre[0]] + list(carry[1:4]) + [pre[4]], 'blend': BLEND}]
    wps += [{'q': pre, 'tag': 'pre', 'g': og, 'g_move': True}, {'q': list(look_q), 'tag': 'look', 't': 2.5}]
    return _taught_req(rid, wps, speed=speed, T=T, hold_s=6.0)


def taught_shift(rid, T, q_from, q_to, speed=0.4):
    """낮은 자세(보기 자세 근처)에서 다른 낮은 자세로 옮길 때, 리드가 보여 준 방식으로 간다 (11/19 실물: 컵 높이에서 joint1 을 돌렸더니
    손목 카메라 머리가 옆 컵과 수저통을 쓸어 넘어뜨림). joint1 이 거의 같으면 그대로 옮기고, 다르면 운반 모양으로 올라가 → 그 높이에서 돌고 → 내려온다."""
    carry = T['carry']
    if abs(float(q_to[0]) - float(q_from[0])) < 0.005:
        wps = [{'q': list(q_to), 'tag': 'shift'}]
    else:
        wps = [{'q': list(q_from)}, {'q': [q_from[0]] + list(carry[1:4]) + [q_from[4]], 'tag': 'up', 'blend': BLEND},
               {'q': [q_to[0]] + list(carry[1:4]) + [q_to[4]], 'tag': 'turn_up', 'blend': BLEND},
               {'q': list(q_to), 'tag': 'down_to'}]
    return _taught_req(rid, wps, speed=speed, T=T, hold_s=6.0)


def overview_go(rid, ov_q, q_now, speed=0.5):
    """전체 보기 자세로 (리드가 손으로 잡아 준 식기함 전체가 보이는 높은 자세, overview_ref.json). 낮은 곳에서 돌지 않게
    지금 자리에서 접은 모양으로 올린 뒤 (arm_traj.fold_points) 그 높이에서 돌고, 보기 자세로 뻗는다."""
    fq = _cfg()[1]
    path = arm_traj.fold_points(q_now, [float(ov_q[0])] + list(fq[1:4]) + [float(ov_q[4])], max_step=0.9) + [list(ov_q)]
    wps = subdivide([{'q': list(q_now)}] + [{'q': [round(v, 4) for v in q]} for q in path], 0.9)[1:]
    wps[-1]['tag'] = 'overview'
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'hold', 'hold_s': 8.0, 'chain': True, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 90}


def above_grasp(grasp_q, lift=0.14):
    """쥐기 자세에서 손끝만 lift m 수직으로 올린 자세 (숙임·손목 그대로). 11/19 실물: 첫 번째 컵 쥐기 자세에서 14 cm 올리기를 부딪힘 없이 함."""
    import math, omx_ik
    x, y, z = omx_ik.fk(list(grasp_q))
    jx, jy = omx_ik.J1[0], omx_ik.J1_Y
    r, ang = math.hypot(x - jx, y - jy), math.atan2(y - jy, x - jx)
    err = None
    # 수직으로 못 올리면 LIMO 쪽으로 조금 당기며 올린다 (11/19 실물: 리드가 다시 가르친 첫 번째 컵 쥐기 자세가 팔을 뻗은 도달 끝이라
    # 6 cm 수직 위도 out of reach). 위·뒤에서 비스듬히 내려와 쥔다 = 리드가 보여 준 '컵 뒤에서 앞으로'
    for back in (0.0, 0.02, 0.04, 0.06):
        for h in [lift] + [v for v in (0.12, 0.10, 0.08, 0.06, 0.04) if v < lift]:
            try:
                rr = r - back
                return [round(v, 4) for v in omx_ik.ik_q5(jx + rr * math.cos(ang), jy + rr * math.sin(ang), z + h, grasp_q[4], grasp_q[1] + grasp_q[2] + grasp_q[3])]
            except ValueError as e:
                err = e
    raise ValueError('쥐기 자세 위로 (6 cm 당겨도) 4 cm 도 못 올림: %s' % err)


def high_above(grasp_q, tip_h=0.50):
    """쥔 자리에서 손끝 높이 tip_h(m)까지 곧게 수직으로 올린 자세 (11/19 리드: 두 번째 컵을 쥐고 첫 번째 컵 위로 낮게 지나가며 건드림 →
    그 자리에서 높이 올린 다음 돈다). 안 닿으면 높이를 줄이고, 그래도 안 되면 LIMO 쪽으로 조금 당긴다."""
    import math, omx_ik
    x, y, z = omx_ik.fk(list(grasp_q))
    jx, jy = omx_ik.J1[0], omx_ik.J1_Y
    r, ang = math.hypot(x - jx, y - jy), math.atan2(y - jy, x - jx)
    pitch = grasp_q[1] + grasp_q[2] + grasp_q[3]
    err = None
    # 뻗은 끝에서 쥔 자세(첫 번째 컵)는 숙임 그대로는 높이 못 가서, 손을 조금 세우고(숙임 줄임) 더 당기는 것도 차례로 시도
    for back in (0.0, 0.02, 0.04, 0.06, 0.08, 0.10):
        for h in (tip_h, 0.48, 0.46, 0.44, 0.42):
            for dp in (0.0, -0.2, -0.4, -0.6):
                try:
                    rr = r - back
                    return [round(v, 4) for v in omx_ik.ik_q5(jx + rr * math.cos(ang), jy + rr * math.sin(ang), h - 0.145, grasp_q[4], pitch + dp)]
                except ValueError as e:
                    err = e
    raise ValueError('쥔 자리 위로 높이 0.42 m 도 못 올림: %s' % err)


def start_above(grasp_q, tip_z, dps=(0.0, -0.1, 0.1, -0.2, 0.2)):
    """녹화 시작 자세 (11/21 팀장·정후 통화, approach): 쥐기 자세 손끝 바로 위 (바닥 x, y 그대로), 손끝 높이 tip_z (base_link m, 판 높이 + h).
    숙임·손목 굴림은 쥐기 자세 그대로가 먼저 → 카메라가 물체마다 같은 각도로 내려다본다. 안 되면 숙임만 조금씩 바꿔 본다.
    높이·x·y 는 바꾸지 않는다 (above_grasp 처럼 당기거나 낮추면 녹화 시작이 물체마다 달라짐). 반환 (q, 바꾼 숙임 rad). 안 되면 ValueError."""
    import omx_ik
    x, y, z = omx_ik.fk(list(grasp_q))
    if tip_z < z + 0.04:
        raise ValueError('시작 높이 %.3f 가 쥐기 손끝 %.3f 보다 4 cm 넘게 위가 아님 (h 를 키울 것)' % (tip_z, z))
    pitch = grasp_q[1] + grasp_q[2] + grasp_q[3]
    err = None
    for dp in dps:
        try:
            return [round(v, 4) for v in omx_ik.ik_q5(x, y, tip_z, grasp_q[4], pitch + dp)], dp
        except ValueError as e:
            err = e
    raise ValueError('쥐기 자리 (%.3f, %.3f) 바로 위 높이 %.3f 에 안 닿음: %s' % (x, y, tip_z, err))


def approach_go(rid, q_from, start_q, open_g=0.70, hold_s=10.0, speed=0.5, obj='cup'):
    """전체 보기 자세 → 녹화 시작 자세 (그리퍼 연 채, overview_descend 의 '컵 위' 까지와 같은 길) → hold (chain).
    hold 안에 이어 받는 traj 가 없으면 데몬이 스스로 접는다 (들기 → 당기기 → 돌리기, 팔을 뻗은 채 10 s 넘게 두지 않음)."""
    wps = subdivide([{'q': list(q_from)}, {'q': list(start_q), 'tag': 'rec_start', 'g': open_g, 'g_move': True}], 0.9)[1:]
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'hold', 'hold_s': float(hold_s), 'chain': True, 'object': obj,
            'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 90}


def grip_check(rid, cycles=3, open_g=0.60, close_g=-0.14, still_s=1.5, wiggle_s=5.0):
    """그리퍼 점검 (11/21 정후: 그리퍼 오른쪽이 덜걱거림). 팔은 움직이지 않고 그리퍼만 열기 → 멈춰 있기 → 닫기 → 멈춰 있기 → 흔들기 창 을 cycles 번.
    흔들기 창(wiggle) 동안 사람이 오른쪽 손가락을 손으로 살짝 흔든다 → 모터 위치가 변하면 기어·모터 쪽 유격, 안 변하면 링크·나사 쪽 유격."""
    wps = []
    for k in range(int(cycles)):
        wps += [{'g': open_g, 'grip_t': 1.0, 'tag': 'open%d' % k}, {'wait': still_s, 'tag': 'open_still%d' % k},
                {'g': close_g, 'grip_t': 1.2, 'tag': 'close%d' % k}, {'wait': still_s, 'tag': 'close_still%d' % k}]
        if wiggle_s > 0:
            wps.append({'wait': wiggle_s, 'tag': 'wiggle%d' % k})
    wps.append({'check': True, 'tag': 'empty_check'})     # 빈손 판단 → 데몬이 '쥐고 있을 수 있음' 을 풀고 정상으로 접는다 (없으면 '쥔 채라 접지 않음')
    return {'id': rid, 'waypoints': wps, 'speed_scale': 1.0, 'end': 'fold', 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 120}


def overview_grasp(rid, ov_q, grasp_q, lift=0.14, open_g=0.70, speed=0.5, obj='cup'):
    """전체 보기 자세 → (높이) 컵 14 cm 위 → 수직으로 내려가 쥐기 → 판단 → 수직으로 다시 올라옴 → 접기 (올리고 → 돌기).
    grasp_q 는 사진으로 옮긴 쥐기 자세. 사람이 보여 준 쥐기 자세와 그 위 수직 길만 쓴다 (낮은 곳에서 옆으로 움직이지 않음)."""
    up = above_grasp(grasp_q, lift)
    wps = subdivide([{'q': list(ov_q)}, {'q': up, 'tag': 'above', 'g': open_g, 'g_move': True}], 0.9)[1:]
    wps += [{'q': [round(v, 4) for v in grasp_q], 'tag': 'grasp', 't': 3.0, 'g': -0.14, 'grip_t': 1.2},
            {'q': up, 'tag': 'lift', 't': 3.0, 'check': True}]
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'fold', 'object': obj, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 110}


def overview_descend(rid, ov_q, grasp_q, lift=0.14, open_g=0.70, speed=0.5, obj='cup'):
    """전체 보기 자세 → 컵 위 → 수직으로 쥐기 자세까지 내려가 그리퍼를 연 채 멈춤 (그 자리에서 쥐기 기준 사진과 비교, 11/19 리드).
    hold 창에 다음(쥐기 또는 물러나기)을 이어 보낸다."""
    up = above_grasp(grasp_q, lift)
    wps = subdivide([{'q': list(ov_q)}, {'q': up, 'tag': 'above', 'g': open_g, 'g_move': True}], 0.9)[1:]
    wps += [{'q': [round(v, 4) for v in grasp_q], 'tag': 'grasp', 't': 3.0}]
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'hold', 'hold_s': 10.0, 'chain': True, 'object': obj, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 110}


# 쥔 채 돌아오는 길: 11/19 리드가 손으로 보여 준 쥐기 → 운반 (teach_grasp1 25.1~29.6 s). 높이 0.55 m 까지 거의 수직으로 올린 뒤 그 높이에서 돌고
# 운반 자세(손끝 0.19, 0.02, 높이 0.48)로 내려온다. 접은 모양으로 몸 쪽에 당기면 매달린 컵이 LIMO 에 부딪혀 떨어졌다 (11/19 실물)
CARRY_PATH = [[2.2273, 0.1457, 0.1457, -0.7639, -0.135], [2.1307, -0.655, 0.3543, -0.1825, -0.2194], [1.3484, -1.2793, 0.3405, 0.4663, -0.2531], [0.3543, -1.5892, 0.5308, 0.4648, -0.4034], [0.1825, -1.2931, 0.5062, 0.1488, -0.293], [0.1273, -0.9664, 0.6657, -0.3942, -0.2546], [0.1197, -0.9526, 0.8544, -0.4157, -0.0997]]


def overview_close(rid, grasp_q, lift=0.14, speed=0.5, obj='cup', carry_path=None, grip_raise=0.0, hold_min=0.10):
    """그 자리에서 쥐기 → 판단 → 수직으로 들기 → 리드가 보여 준 길로 운반 자세 → 그 자리 유지 (쥔 채 접지 않음, 데몬도 쥔 채면 안 접음)."""
    up = above_grasp(grasp_q, lift)
    # 쥐기 직전 사진 확인은 기준 자세에서 하고, 쥐기는 grip_raise(1 cm) 수직으로 올린 뒤에 한다 (11/19 리드: 너무 깊게 넣어 쥐어
    # 컵 굵은 쪽을 쥐고(0.56) 찌그러뜨림 → 조금 높여서 쥐기)
    wps = [{'q': above_grasp(grasp_q, grip_raise), 'tag': 'raise', 't': 1.5},
           {'g': -0.14, 'grip_t': 1.2, 'tag': 'grasp'}, {'q': up, 'tag': 'lift', 't': 3.0, 'check': True}]
    # 리드 길의 앞 두 점(첫 번째 컵 위, 높이 0.42~0.52)은 빼고, 그 자리에서 수직으로 높이 올린 뒤 이미 높은 뒷부분(index 2~)만 쓴다
    wps += subdivide([{'q': up}, {'q': high_above(grasp_q), 'tag': 'high'}] + [{'q': list(q)} for q in (carry_path or CARRY_PATH)[2:]], 0.9)[1:]
    wps[-1]['tag'] = 'carry'
    # 쥠 판정 0.10: 1 cm 높여 쥐면 엎어 둔 컵의 가는 쪽을 쥐어 그리퍼 0.21 (11/19, 쥐었는데 0.30 기준으로 빈손 판정 → 쥔 채 접힘). 빈손 -0.06~-0.14
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'hold', 'hold_s': 10.0, 'object': obj, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 110, 'hold_min': hold_min}


def overview_place(rid, place_q, lift=0.14, open_g=0.70, speed=0.5, obj='cup', carry_path=None):
    """쥔 물건을 다시 놓기 (11/19 리드: 루틴을 사람 손 없이): 운반 자세에서 리드가 보여 준 높은 길을 거꾸로 → 놓을 자리 위 lift →
    수직으로 내려가 → 그리퍼 열기 → 수직으로 올라와 → 접기 (빈손이라 접은 모양으로 당겨도 됨)."""
    up = above_grasp(place_q, lift)
    back = [list(q) for q in reversed((carry_path or CARRY_PATH)[2:])][1:]    # 마지막(운반 자세)은 지금 자리라 뺌. 앞 두 점은 안 씀 (overview_close 와 같은 길)
    wps = subdivide([{'q': list((carry_path or CARRY_PATH)[-1])}] + [{'q': q} for q in back] + [{'q': high_above(place_q), 'tag': 'high'}, {'q': up, 'tag': 'above'}], 0.9)[1:]
    # 쥐었던 높이까지 내리면 (처짐·쥔 높이 차이로) 컵을 바닥에 꾹 눌러 넘어뜨렸다 (11/19 리드) → 1.5 cm 위에서 놓아 살짝 떨어뜨린다
    drop = above_grasp(place_q, 0.015)
    wps += [{'q': drop, 'tag': 'place', 't': 3.0},
            {'g': open_g, 'grip_t': 0.8, 'tag': 'release'},
            {'q': up, 'tag': 'up', 't': 3.0}]
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'fold', 'object': obj, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 120}


def table_place(rid, side, x, y, grasp_q, z_top=0.162, holder_top=0.16, release_up=0.015, lift=0.14, open_g=0.70, speed=0.5, obj='cup', carry_path=None):
    """전체 보기로 쥔 물건(운반 자세)을 식탁 위 (x, y) 에 놓는다 (실행기 place, 11/19). x, y = LIMO base_link 기준 손끝 m (x 앞, y 왼쪽).
    쥘 때 숙임·손목 굴림 그대로 → 물건이 쥘 때처럼 선다. 높이 = 쥔 높이 + (식탁 면 - 식기함 판) + release_up (꾹 누르지 않게 조금 위에서 열기).
    길: 운반 자세 → (높이) 놓을 점 위 높은 곳 → 14 cm 위 → 수직으로 내려가 열기 → 수직으로 올라와 접기 (빈손이라 접어도 됨)."""
    import omx_ik
    if side not in ('left', 'right') or (y > 0) != (side == 'left'):
        raise ValueError('side %r 와 y %.3f 의 방향이 안 맞음 (왼쪽 = y +)' % (side, y))
    zg = omx_ik.fk(list(grasp_q))[2]
    z = zg + (z_top - holder_top) + release_up
    pitch = grasp_q[1] + grasp_q[2] + grasp_q[3]
    qp = None
    for dp in (0.0, -0.2, 0.2, -0.4, 0.4):      # 닿지 않으면 숙임만 조금씩 바꿔 본다
        try:
            qp = [round(v, 4) for v in omx_ik.ik_q5(x, y, z, grasp_q[4], pitch + dp)]
            break
        except ValueError:
            continue
    if qp is None:
        raise ValueError('놓을 점 (%.3f, %.3f, 높이 %.3f) 에 팔이 안 닿음' % (x, y, z))
    up = above_grasp(qp, lift)
    hi = high_above(qp)
    cp = carry_path or CARRY_PATH
    wps = subdivide([{'q': list(cp[-1])}, {'q': hi, 'tag': 'high'}, {'q': up, 'tag': 'above'}], 0.9)[1:]
    wps += [{'q': qp, 'tag': 'place', 't': 3.0},
            {'g': open_g, 'grip_t': 0.8, 'tag': 'release'},
            {'q': up, 'tag': 'up', 't': 3.0}]
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'fold', 'object': obj, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 120,
            'place': {'tip_xy': [round(x, 4), round(y, 4)], 'tip_z': round(z, 4), 'side': side}}


def overview_back(rid, grasp_q, ov_q, lift=0.14, open_g=0.70, speed=0.5):
    """다시 잡기: 그리퍼를 열고 (접촉을 먼저 풂) → 수직으로 올라와 → 전체 보기 자세로 (그 자리에서 다시 찍는다)."""
    up = above_grasp(grasp_q, lift)
    wps = [{'g': open_g, 'grip_t': 0.8, 'tag': 'release'}, {'q': up, 'tag': 'up', 't': 3.0}]
    wps += subdivide([{'q': up}, {'q': list(ov_q), 'tag': 'overview'}], 0.9)[1:]
    return {'id': rid, 'waypoints': wps, 'speed_scale': speed, 'end': 'hold', 'hold_s': 8.0, 'chain': True, 'body_margin': 0.0,
            'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'timeout_s': 90}


def shift_by_world(q, dxy):
    """자세 q 의 손끝을 바닥 평면에서 (dx, dy) m 옮긴 자세 — 팔 축 기준 (손끝 거리 변화, joint1 변화) 로 바꿔 shift_pose 로."""
    import math, omx_ik
    x, y, _ = omx_ik.fk(list(q)); jx, jy = omx_ik.J1[0], omx_ik.J1_Y
    r0, a0 = math.hypot(x - jx, y - jy), math.atan2(y - jy, x - jx)
    r1, a1 = math.hypot(x + dxy[0] - jx, y + dxy[1] - jy), math.atan2(y + dxy[1] - jy, x + dxy[0] - jx)
    return shift_pose(list(q), r1 - r0, a1 - a0)


def taught_retreat(rid, T, grasp_q, dj1=0.0, speed=0.4):
    """못 잡았을 때 두 단계로 물러난다 (임시책 A3 근본 해결, 11/19): ① 팔은 그대로 둔 채 그리퍼만 열어 컵·판과의 접촉을 푼다
    ② 그다음 pre 로 올라가 6 s 기다림 (그 안에 다시 잡기를 이어 보냄, 안 오면 데몬이 스스로 접는다).
    예전에는 첫 점이 쥐는 자세(grasp_q)라, 빗나간 손이 컵을 눌러 밀려 있으면 팔이 먼저 그 자리로 되돌아가려 해 더 눌렀고
    '도착' 이 안 나 멈췄다 (11/18 21:58: joint2 0.063). 그래서 허용 오차를 넓혀 덮었는데, 이제 접촉을 먼저 풀어 기본 허용 오차를 쓴다.
    grasp_q 는 올라가는 길의 중간 점을 나누는 기준으로만 쓴다 (팔은 그 자리로 되돌아가지 않고, 지금 실제 자세에서 연다)."""
    up = subdivide([{'q': [float(v) for v in grasp_q]}, {'q': _rot5(shift_pose(T['pre'], 0.0, dj1), float(grasp_q[4]) - float(T['grasp'][4])), 'tag': 'pre', 't': 3.0}])[1:]
    if len(up) > 1:                       # 사람이 준 3 s 는 마지막 구간에만 있던 것 → 나눈 길 전체에 고르게 (자동 시간)
        up[-1] = {k: v for k, v in up[-1].items() if k != 't'}
    return _taught_req(rid, [{'g': float(T.get('open_g', 0.55)), 'grip_t': 0.8, 'tag': 'release'}] + up, speed=speed, T=T, hold_s=6.0)


def taught_lift(rid, T, grasp_q, dj1=0.0, speed=0.4):
    """잡았을 때: 쥔 채 pre 로 올라가 → 운반 모양으로 → 운반 자세 (end fold 가 아니라 운반 자세에서 끝: hold 0 뒤 데몬 접기)."""
    pre, carry = _rot5(shift_pose(T['pre'], 0.0, dj1), float(grasp_q[4]) - float(T['grasp'][4])), T['carry']   # 쥘 때 돌린 손목은 그대로 들어 올린다
    wps = [{'q': grasp_q}, {'q': pre, 'tag': 'lift', 't': 3.0, 'check': True}, {'q': [pre[0]] + list(carry[1:4]) + [pre[4]], 'blend': BLEND}, {'q': carry, 'tag': 'carry'}]
    return _taught_req(rid, wps, end='fold', speed=speed, T=T)


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) >= 4 and a[0] == 'look':
        print(json.dumps(look(a[1], float(a[2]), float(a[3]), name=a[4] if len(a) > 4 else 'plate_1')))
    elif len(a) >= 5 and a[0] == 'grasp':
        print(json.dumps(grasp(a[1], a[2], float(a[3]), float(a[4]), a[5] if len(a) > 5 else 'lift')))
    elif len(a) >= 5 and a[0] == 'place':
        print(json.dumps(place(a[1], a[2], float(a[3]), float(a[4]), *[float(v) for v in a[5:6]])))
    else:
        print(__doc__); sys.exit(2)

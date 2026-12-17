#!/usr/bin/env python3
"""미리 만든 직접 잡기 시퀀스 (config/grasp_seqs/*.json) 를 만든다. 팔 데몬의 traj 명령이 {"preset": "cup_1"} 로 읽는다.

쥐기 자세 = 실물 시범(LeRobot v2.1) 의 "쥔 순간" follower 관절값 (observation.state 앞 5개 — leader action 이 아니라 follower state 라야
실물 한계 안) 의 시범별 중앙값. 쥔 순간 = action 그리퍼 < 0.2 가 처음 된 프레임 + 9 (scripts/extract_demo_grasp.py 와 같은 규칙).
나머지 자세는 그 손끝 위치에서 IK (omx_ik.ik, 손 기울기 pitch·손가락 방향 yaw 유지) 로 위로 올린 점:
  접기 → 돌리기(접은 채 joint1·5 만) → 높이(+high_dz, 그리퍼 벌림) → 쥐기 직전(+pre_dz) → 쥐기(닫기, 잡음 판정) → 들기(+lift_dz, 판정)
  → 웅크리기(몸 가까이 높게) → 앞으로 돌리기 → 보여주기(본체 카메라 앞, show_s 대기, 판정) → [되놓기: 거꾸로 → 쥐기 위치에서 벌림 → 위로] → 접기
"part": "putback" 웨이포인트는 요청 {"put_back": false} 이면 빠지고, "part": "keep" 웨이포인트(앞에서 바로 접기)는 put_back 일 때 빠진다.
쥐기 직전/쥐기 (와 같이 움직이는 높이·들기·되놓기) 는 요청의 dx·dz (손끝 기준, IK) 로 옮긴다.

usage: ~/lerobot-venv/bin/python scripts/gen_grasp_seqs.py [--check]    (pandas 필요, 데스크탑에서만. 데이터는 읽기만)
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import omx_ik  # noqa: E402

OUT = os.path.join(HERE, '..', 'config', 'grasp_seqs')
FOLD = [0.0, -1.68, 1.67, 1.20, 0.0]
PLATE = '~/lerobot_data/raw1116b/omx_f_plate_pick_black_1116'
CUP = '~/lerobot_data/raw1116b/omx_f_cup_pick_black_1116'
UT = '~/Downloads/hamin_1117/extracted/omx_f_11_17_2'
# (이름, 물건, 데이터, 시범 번호, 뺄 시범) — 시범 구분은 ~/sim_grasp_positions_1117.yaml (11/17) 과 같다
SETS = [
    ('cup_1', 'cup', CUP, '2~24', {0, 1, 25}), ('cup_2', 'cup', CUP, '26~50', {0, 1, 25}),
    ('plate_1', 'plate', PLATE, '0,4~29', {1, 2, 3, 19, 23, 45}), ('plate_2', 'plate', PLATE, '30~57', {1, 2, 3, 19, 23, 45}),
    ('chopsticks_1', 'chopsticks', UT, '0~24', set()), ('chopsticks_2', 'chopsticks', UT, '25~49', set()),
    ('spoon_1', 'spoon', UT, '50~72', set()), ('spoon_2', 'spoon', UT, '73~98', set()),
]
FPS = 30
OPEN_G, CLOSE_G = 0.55, -0.14      # 시범 시작 그리퍼 0.51~0.56, 시범 닫기 명령(action) 중앙값 -0.133~-0.142
PRE_DZ, HIGH_DZ, LIFT_DZ = 0.03, 0.08, 0.06
# 본체 카메라 앞 보여주기 자세 (손끝, LIMO 기준점 기준 m). 카메라: camera_link (0.096, 0.015, 0.03), 색 카메라는 그 y -0.03
# = (0.096, -0.015, 0.03), 정면(기울기 0) — 출처: ~/limo_ws/src/webots_ros2_limo/launch/robot_launch.py 주석
# ("same frames and chain as the real robot (wego/camera_tilt_launch.py, degree:=0)", camera_link 은 LIMO 몸체 메시의 카메라 블록 위치)
# 와 limo_sensors.py CAMERA_TFS. 실물 wego camera_tilt_launch.py 의 degree 값·정적 TF 는 LIMO 를 켜고 읽기만 해서 확인 필요.
# 손끝 x 0.32 = 카메라 앞 0.224 m (리드 요청 20~40 cm), z 0.06 = 카메라보다 3 cm 위 (잡은 물건이 아래로 늘어지므로), 손 아래로 40°.
# Dabai 깊이 최소 0.3 m (limo_sensors.py DEPTH_MIN) 라 이 거리에서는 색 영상으로만 본다 (깊이로 보려면 0.40 m 이상 = 팔이 다 펴짐).
CAM = (0.096, -0.015, 0.03)
SHOW_XYZ, SHOW_PITCH_DEG, SHOW_S = (0.32, -0.015, 0.06), 40.0, 2.0
TUCK_R, TUCK_Z = 0.13, 0.20        # 웅크리기: joint1 축에서 13 cm, 높이 0.20 (몸통 위 14 cm)
# 옆으로 돌기는 팔을 든 채로 (11/18 실물: 접은 높이에서 돌면 그리퍼가 LIMO 윗판에 끌림 — 리드). 어깨·팔꿈치·손목 = 든 자세
RAISE = [-0.798, 0.983, 0.939]


def eps(spec):
    out = []
    for part in spec.split(','):
        a, _, b = part.partition('~')
        out += list(range(int(a), int(b or a) + 1))
    return out


def grab(root, ep):
    import pandas as pd
    df = pd.read_parquet(os.path.join(root, 'data', 'chunk-000', 'episode_%06d.parquet' % ep))
    st = np.stack(df['observation.state'].values).astype(float)
    ac = np.stack(df['action'].values).astype(float)
    idx = np.where(ac[:, 5] < 0.2)[0]
    if len(idx) == 0:
        return None
    i = min(idx[0] + 9, len(st) - 1)
    return st[i][:5], st[min(i + FPS, len(st) - 1)][5]


def r4(q):
    return [round(float(v), 4) for v in q]


def ik_same(q, xyz):
    """q 의 손 기울기·손가락 방향을 유지하고 손끝만 xyz 로. q5 는 원래 값 가까운 쪽으로."""
    qn = omx_ik.ik(*xyz, yaw=q[0] - q[4], pitch=q[1] + q[2] + q[3])
    qn[4] = q[4] + math.atan2(math.sin(qn[4] - q[4]), math.cos(qn[4] - q[4]))
    return qn


USED = {}


def up(q, dz, tag):
    """손끝을 dz 위로 (손가락 방향 유지). 손 기울기가 그대로면 안 닿을 때 (컵 1: 쥐기에서 팔이 거의 다 펴짐) 기울기를 0.05 rad 씩
    바꿔 본다 (±0.5). 그래도 안 되면 1 cm 씩 낮춘다 (최소 dz/2). 실제로 쓴 값은 USED 에 남긴다."""
    x, y, z = omx_ik.fk(q)
    p0 = q[1] + q[2] + q[3]
    d = dz
    while d >= dz / 2.0 - 1e-9:
        for k in range(21):
            dp = (k + 1) // 2 * 0.05 * (1 if k % 2 else -1)
            try:
                qn = omx_ik.ik(x, y, z + d, yaw=q[0] - q[4], pitch=p0 + dp)
            except ValueError:
                continue
            qn[4] = q[4] + math.atan2(math.sin(qn[4] - q[4]), math.cos(qn[4] - q[4]))
            USED[tag] = {'dz': round(d, 3), 'pitch_change': round(dp, 2)}
            return qn
        d -= 0.01
    raise SystemExit('%s: 손끝을 %.2f m 도 못 올림' % (tag, dz / 2.0))


def ik_search(x, y, z, yaw, pitch, q5_near):
    """IK, 손 기울기를 pitch 에서 ±0.6 안으로 0.05 씩 바꿔 가며 처음 되는 것."""
    for k in range(25):
        dp = (k + 1) // 2 * 0.05 * (1 if k % 2 else -1)
        try:
            q = omx_ik.ik(x, y, z, yaw=yaw, pitch=pitch + dp)
        except ValueError:
            continue
        q[4] = q5_near + math.atan2(math.sin(q[4] - q5_near), math.cos(q[4] - q5_near))
        return q
    raise SystemExit('IK 실패 (%.3f, %.3f, %.3f)' % (x, y, z))


def subdivide(wps, start, step=1.2):
    """앞 자세와 관절 차이가 step 보다 크면 그 사이에 직선 중간점을 넣는다 (데몬의 점프 한계 1.3 rad 아래로).
    관절 공간 직선이라 경로는 같다. 중간점은 tag 에 '_mid', part 는 같게."""
    out, prev = [], list(start)
    for w in wps:
        q = w['q']
        n = int(math.ceil(max(abs(a - b) for a, b in zip(prev, q)) / step))
        for k in range(1, n):
            mid = {'tag': w['tag'] + '_mid', 'q': r4([a + (b - a) * k / n for a, b in zip(prev, q)])}
            if 'part' in w:
                mid['part'] = w['part']
            out.append(mid)
        out.append(w)
        prev = q
    return out


def build(name, obj, g, n, hold):
    x, y, z = omx_ik.fk(g)
    USED.clear()
    high, pre, lift = up(g, HIGH_DZ, 'high_dz'), up(g, PRE_DZ, 'pre_dz'), up(g, LIFT_DZ, 'lift_dz')
    rot = [g[0]] + RAISE + [g[4]]
    raise_q = [0.0] + RAISE + [0.0]
    hd = math.atan2(y - omx_ik.J1_Y, x - omx_ik.J1[0])
    tuck = ik_search(omx_ik.J1[0] + TUCK_R * math.cos(hd), omx_ik.J1_Y + TUCK_R * math.sin(hd), TUCK_Z,
                     g[0] - g[4], g[1] + g[2] + g[3], g[4])
    show = omx_ik.ik(*SHOW_XYZ, yaw=0.0, pitch=math.radians(SHOW_PITCH_DEG))
    tuck_front = ik_search(omx_ik.J1[0] + TUCK_R, 0.0, TUCK_Z, 0.0, math.radians(SHOW_PITCH_DEG), 0.0)
    putdown = up(g, 0.005, 'putback_dz')

    def W(tag, q, **kw):
        return dict({'tag': tag, 'q': r4(q)}, **kw)
    wps = [
        W('raise', raise_q),
        W('rot', rot),
        W('high', high, g=OPEN_G),
        W('pre', pre),
        W('grasp', g, t=1.0, g=CLOSE_G, grip_t=1.0),
        W('lift', lift, t=1.0, check=True),
        W('tuck', tuck),
        W('tuck_front', tuck_front),
        W('show', show, wait=SHOW_S, check=True),
        # 되놓기 (put_back, 기본): 거꾸로 가서 쥔 자리 5 mm 위에서 벌리고 위로
        W('tuck_front', tuck_front, part='putback'),
        W('tuck', tuck, part='putback'),
        W('lift', lift, part='putback'),
        W('putback', putdown, t=1.0, g=OPEN_G, grip_t=0.8, part='putback'),
        W('high', high, part='putback'),
        W('rot', rot, part='putback'),
        W('raise', raise_q, part='putback'),
        # 안 되놓기 (put_back false): 앞 웅크리기 → 접기 (물건을 쥔 채)
        W('tuck_front', tuck_front, part='keep'),
    ]
    keep = [w for w in wps if w.get('part') != 'putback']
    back = [w for w in wps if w.get('part') != 'keep']
    # 되놓기/안 되놓기 두 경로 각각 나누고 합친다 (part 가 같은 중간점끼리)
    a, b = subdivide(keep, FOLD), subdivide(back, FOLD)
    common = [w for w in a if w.get('part') is None]
    assert common == [w for w in b if w.get('part') is None]
    wps = common + [w for w in b if w.get('part') == 'putback'] + [w for w in a if w.get('part') == 'keep']
    # 앞뒤 자세가 같으면 (예: 되놓기 첫 tuck_front) 그 웨이포인트는 움직임 0 → plan 이 시간 0.3 s 로 둔다 (문제 없음)
    show_p = omx_ik.fk(show)
    return {
        'name': name, 'object': obj, 'end': 'fold', 'speed_scale': 1.0, 'put_back': True,
        'source': {'note': '시범 쥔 순간 follower 관절값 중앙값 (scripts/gen_grasp_seqs.py)', 'n_demos': n,
                   'grasp_q': r4(g), 'grasp_tip_xyz': [round(v, 3) for v in (x, y, z)],
                   'demo_gripper_1s_after_close': [round(float(v), 3) for v in (min(hold), np.median(hold), max(hold))],
                   'dz_used': dict(USED), 'show_tip_xyz': [round(v, 3) for v in show_p], 'show_camera_dist_m': round(show_p[0] - CAM[0], 3),
                   'offsets': '요청 dx (팔 축에서 멀어짐 +), dz (위 +) 가 pre/grasp/lift/putback 에 같이 적용 (high·tuck·show 는 그대로)'},
        'waypoints': wps,
    }


def main():
    os.makedirs(OUT, exist_ok=True)
    for name, obj, root, spec, skip in SETS:
        root = os.path.expanduser(root)
        G, H = [], []
        for e in eps(spec):
            if e in skip:
                continue
            r = grab(root, e)
            if r is not None:
                G.append(r[0])
                H.append(r[1])
        g = list(np.median(G, 0))
        omx_ik.check_limits(g)
        seq = build(name, obj, g, len(G), H)
        with open(os.path.join(OUT, name + '.json'), 'w') as f:
            json.dump(seq, f, ensure_ascii=False, indent=1)
        print('%-13s n=%2d grasp %s tip %s 1 s 뒤 그리퍼 %s' % (name, len(G), r4(g), seq['source']['grasp_tip_xyz'],
                                                             seq['source']['demo_gripper_1s_after_close']))


if __name__ == '__main__':
    main()

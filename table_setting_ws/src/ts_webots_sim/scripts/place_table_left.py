#!/usr/bin/env python3
"""접시를 쥔 자세 (ACT 모델 끝 자세) 에서 시작해 '팔을 왼쪽으로 DEG 도 돌린 지점의 테이블 위' 에 IK 로 내려놓고 접힌 기본 자세로 돌아오는 경로 (11/30, 사용자 지시). v2.
v1 (place_table_left_v1.py) 문제 두 가지를 고쳤다 (사용자 지적):
  1. 돌리고 들어 올리는 궤적이 너무 크게 돌았다 → v1 은 든 모양 (손끝 높이 28 cm) 으로 접었다가 '팔꿈치 먼저' 규칙 때문에 손끝이 50 cm 높이·로봇 몸통 위까지 올라갔다 내려왔다.
     v2 는 쥔 자세의 손끝 높이 (약 16 cm) 를 거의 유지한 채 손끝 위치 (팔 축 기준 거리·각도)·숙임·손목 굴림을 직선으로 섞어 가며 IK 점 몇 개로 이동한다 (팔꿈치 먼저 규칙은 안 씀).
  2. 놓은 뒤 팔이 기본 상태로 안 돌아왔다 (hold 8 s 뒤 데몬 접기에 맡김) → 놓고 8 cm 올라간 뒤 접기 경로 (데몬 접기와 같은 모양) 를 요청 안에 직접 넣어 끝 자세가 접힌 기본 자세 (FOLD_Q) 가 되게 한다. hold 없음.
공통: 1번 방식 IK (`omx_ik.ik_q5`), 놓는 자세의 q5·숙임은 프리셋이 아니라 '모델이 닫은 자세' 값, 놓을 점은 팔 축 기준 DEG 도 (0 = 정면, 왼쪽 +)·거리 R (기본 = 닫은 자리 거리).
기본은 계산만 한다 (팔에 안 보냄). --go 는 그리퍼 0.3 미만 (접시를 쥔 상태) 에서만 보낸다.
v3 (11/30 18:49 사용자 '지금 설정 그대로 저장'): 기본값 (12/01 17:40 사용자 지시로 컵에 더 붙게 100° → 90°; 이전 판 place_table_left_v3_deg100.py) = 왼쪽 90° (이전: 100°, 놓는 여유 2.5 cm, 호 4점, 호 가운데 최대 높이 0.30 m, 속도 0.5). 설정 사본 place_table_left_settings.json.
usage: ~/act_infer_venv/bin/python place_table_left.py [--deg 90] [--radius R] [--z-top 0.162] [--release-up 0.025] [--arc-n 4] [--peak 0.30] [--speed 0.5] [--json OUT.json] [--go]"""
import argparse, asyncio, json, math, os, sys, time
SC = os.path.expanduser('~/robot-programming-team-project/table_setting_ws/src/ts_webots_sim/scripts'); sys.path.insert(0, SC)
import omx_ik as K
import visual_req as vr

Q_HELD = [-0.1028, -1.6843, 1.6766, 0.2362, -1.6306]             # 11/30 18:22 접시 시험 d 끝 (접시 쥔 채). --go 는 실제 지금 자세를 씀
QG = [1.6737, 0.7508, -0.2366, 0.5545, 0.1318]                   # 같은 시험, 모델이 닫으려 한 스텝 51 의 자세 (다시 계산)
HOLDER_TOP = 0.16                                                # 식기함 판 높이 (바닥 위 m) — 접시를 쥔 곳
FOLD_Q = [0.0, -0.798, 0.983, 0.939, 0.0]                        # 데몬의 접힌 기본 자세 (arm_daemon.yaml fold_q)
RETRACT = [-0.147, 0.105, 1.132]                                 # 데몬 접기 (direct) 의 두 번째 점과 같은 팔 모양: 팔을 몸 쪽으로 당기는 중간 모양
TOL = [0.12, 0.15, 0.12, 0.2, 0.15]


def build(q_now, deg, radius, z_top, release_up, arc_n, speed, high_up=0.14, peak=0.0, pitch_relax=0.0):
    xg, yg, zg = K.fk(QG)
    jx, jy = K.J1[0], K.J1_Y
    r_t = radius if radius else math.hypot(xg - jx, yg - jy)
    a_t = math.radians(deg)
    x_t, y_t = jx + r_t * math.cos(a_t), jy + r_t * math.sin(a_t)
    q5t, pitch_t = QG[4], QG[1] + QG[2] + QG[3] - float(pitch_relax)   # 12/12 리드: 멀리 놓을 때 손목을 덜 숙임 (rad)
    z_surf = zg + (z_top - HOLDER_TOP)                           # 쥔 높이를 식탁 면에 옮긴 손끝 높이 (닿는 높이)
    z_rel, z_p8, z_hi = z_surf + release_up, z_surf + release_up + 0.08, z_surf + high_up
    R = lambda q: [round(float(v), 4) for v in q]
    # 시작 (쥔 자세) 의 손끝 위치·숙임·손목 굴림
    x0, y0, z0 = K.fk(q_now)
    r0, a0 = math.hypot(x0 - jx, y0 - jy), math.atan2(y0 - jy, x0 - jx)
    pitch0, q5h = q_now[1] + q_now[2] + q_now[3], q_now[4]
    wps = []
    # v3 (11/30 사용자: '맨 처음 시도 (v1, 손끝 최대 51 cm) 와 두 번째 (v2, 17.5 cm) 의 가운데에 들어오는 궤적'): peak > 0 이면 호의 가운데가 손끝 최대 높이 peak 가 되게 부풀린다 (sin 모양)
    base_peak = max(z0, z_hi)
    amp = (peak - base_peak) / max(math.sin(math.pi * i / arc_n) for i in range(1, arc_n)) if peak > base_peak and arc_n > 1 else 0.0
    # ① 호: 손끝 높이 z_hi 로 올리며 (쥔 높이와 비슷) 거리·각도·숙임·손목 굴림을 같이 섞는다 → 마지막 점은 놓을 점 바로 위 (손목 굴림·숙임 다 맞음)
    for i in range(1, arc_n + 1):
        f = i / float(arc_n)
        r, a = r0 + (r_t - r0) * f, a0 + (a_t - a0) * f
        q = K.ik_q5(jx + r * math.cos(a), jy + r * math.sin(a), z0 + (z_hi - z0) * f + amp * math.sin(math.pi * f), q5h + (q5t - q5h) * f, pitch0 + (pitch_t - pitch0) * f)
        wps.append({'q': R(q), 'tag': 'arc%d' % i if i < arc_n else 'high'})
    q8 = R(K.ik_q5(x_t, y_t, z_p8, q5t, pitch_t))
    qp = R(K.ik_q5(x_t, y_t, z_rel, q5t, pitch_t))
    q1t = qp[0]
    # ② 내려가 열고 → 올라온 뒤 → ③ 접기: 팔을 몸 쪽으로 당기고 (같은 joint1) → 접힌 모양 → joint1 을 0 으로 → 기본 자세
    wps += [{'q': q8, 'tag': 'place_high'}, {'q': qp, 'tag': 'place', 't': 2.5}, {'g': 0.60, 'grip_t': 0.8, 'tag': 'release'}, {'q': q8, 'tag': 'up'},
            {'q': R([q1t] + RETRACT + [q5t]), 'tag': 'fold_retract'},
            {'q': R([q1t] + FOLD_Q[1:4] + [q5t]), 'tag': 'fold_shape'},
            {'q': R([q1t / 2] + FOLD_Q[1:4] + [q5t / 2]), 'tag': 'fold_turn'},
            {'q': R(FOLD_Q), 'tag': 'fold'}]
    req = {'id': 'place_tbl_%s' % time.strftime('%H%M%S'), 'waypoints': vr.subdivide(wps, 0.9), 'speed_scale': speed, 'end': 'fold',
           'tol': TOL, 'object': 'plate', 'timeout_s': 150}
    info = {'deg': deg, 'radius': round(r_t, 4), 'tip_xy': [round(x_t, 4), round(y_t, 4)], 'z_surface_tip': round(z_surf, 4), 'z_release': round(z_rel, 4),
            'z_arc_end': round(z_hi, 4), 'start_tip': R([x0, y0, z0]), 'start_pitch': round(pitch0, 3), 'q5_place': round(q5t, 4), 'pitch_place': round(pitch_t, 4),
            'q_place': qp, 'joint1_deg': round(math.degrees(q1t), 1), 'n_wps': len(req['waypoints'])}
    return req, info


async def run(req, out_dir):
    import cv2, websockets
    import act_try as A
    os.makedirs(out_dir, exist_ok=True)
    up_q = next(w['q'] for w in req['waypoints'] if w.get('tag') == 'up')
    async with websockets.connect(A.URL, max_size=8 * 1024 * 1024) as ws:
        br = A.Bridge(ws); await br.setup()
        t0 = time.time()
        while br.status is None and time.time() - t0 < 10:
            await asyncio.sleep(0.1)
        if br.status is None:
            print('/ts/arm/status 안 옴'); return
        print('보내기 전 팔: q %s g %.3f' % ([round(v, 3) for v in br.status['q']], br.status['g']), flush=True)
        await br.pub('/ts/arm/traj', req)
        rid = req['id']
        try:
            # ① 그리퍼가 열릴 때까지 (release 끝) → ② 위 8 cm (up) 로 올라오면 사진 (놓인 접시를 위에서 봄) → ③ 데몬 결과가 나올 때까지 (접힌 기본 자세)
            t1 = time.time()
            while True:
                r = br.results.get(rid)
                if r is not None and not r.get('ok'):
                    raise RuntimeError('데몬이 %s 를 못 함: %s' % (rid, r.get('why')))
                if (br.status or {}).get('g', -1) > 0.5 and (br.status or {}).get('ros_run_id') == rid:
                    break
                if time.time() - t1 > 150:
                    raise RuntimeError('그리퍼 열림을 못 봄 (시간 초과)')
                await asyncio.sleep(0.1)
            print('그리퍼 열림 확인 (g %.2f) → 위로 올라오길 기다림' % br.status['g'], flush=True)
            t1 = time.time()
            while time.time() - t1 < 30 and max(abs(a - b) for a, b in zip(br.status['q'], up_q)) > 0.10:
                await asyncio.sleep(0.05)
            try:
                cv2.imwrite(os.path.join(out_dir, 'placed.jpg'), await br.snap('place_tbl_view_%s' % rid)); print('놓은 뒤 사진 저장', flush=True)
            except Exception as e:
                print('사진 실패: %r' % e)
            t1 = time.time()
            while br.results.get(rid) is None and time.time() - t1 < 90:
                await asyncio.sleep(0.2)
        except RuntimeError as e:
            print('멈춤:', e)
        s = br.status or {}
        r = br.results.get(rid) or {}
        d = max(abs(a - b) for a, b in zip(s.get('q') or [9] * 5, FOLD_Q))
        print('끝 팔: q %s g %s | 기본 자세와 최대 차 %.3f rad | 데몬 결과 ok=%s total_s=%s why=%s' % ([round(v, 3) for v in (s.get('q') or [])], s.get('g'), d, r.get('ok'), r.get('total_s'), r.get('why')), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--deg', type=float, default=90.0); p.add_argument('--radius', type=float, default=0.0)
    p.add_argument('--z-top', type=float, default=0.162); p.add_argument('--release-up', type=float, default=0.025)
    p.add_argument('--arc-n', type=int, default=4); p.add_argument('--peak', type=float, default=0.30, help='호 가운데의 손끝 최대 높이 m (0 = v2 처럼 높이 유지)'); p.add_argument('--speed', type=float, default=1.4)
    p.add_argument('--json', default=None); p.add_argument('--go', action='store_true')
    a = p.parse_args()
    q_now = list(Q_HELD)
    if a.go:                                           # 실제 지금 자세를 시작으로 (접시를 쥔 채일 때만)
        import websockets, act_try as A
        async def now():
            async with websockets.connect(A.URL, max_size=8 * 1024 * 1024) as ws:
                br = A.Bridge(ws); await br.setup()
                t0 = time.time()
                while br.status is None and time.time() - t0 < 10:
                    await asyncio.sleep(0.1)
                return br.status
        st = asyncio.run(now())
        if not st or st['g'] > 0.3:
            print('접시를 쥔 상태가 아님 (그리퍼 %s) → 보내지 않음' % (st or {}).get('g')); sys.exit(1)
        q_now = list(st['q'])
    req, info = build(q_now, a.deg, a.radius, a.z_top, a.release_up, a.arc_n, a.speed, peak=a.peak)
    print(json.dumps(info, ensure_ascii=False))
    print('웨이포인트 (손끝 xyz, joint1 도):')
    zmax = -9
    for w in req['waypoints']:
        if 'q' in w:
            xyz = K.fk(w['q']); zmax = max(zmax, xyz[2])
            print('  %-24s q %s  tip (%.3f, %.3f, %.3f)  j1 %.0f°' % (w.get('tag'), [round(v, 2) for v in w['q']], xyz[0], xyz[1], xyz[2], math.degrees(w['q'][0])))
        else:
            print('  %-24s %s' % (w.get('tag'), {k: v for k, v in w.items() if k in ('g', 'grip_t')}))
    print('손끝 최대 높이 %.3f m (v1 은 0.512 m)' % zmax)
    if a.json:
        json.dump({'req': req, 'q_now': q_now, 'g_now': -0.0552}, open(a.json, 'w'))
    if a.go:
        asyncio.run(run(req, os.path.expanduser('~/lerobot_runs/act_real/%s_plate_place_tbl' % time.strftime('%m%d_%H%M%S'))))
    else:
        print('(계산만 함, 팔에 안 보냄)')

#!/usr/bin/env python3
"""젓가락 쥔 직후 (ACT 젓가락 모델 시험 로그 폴더) → 막대를 집었던 그 자리에 도로 놓고 접힌 기본 자세로 돌아오는 경로 (12/01, 사용자 지시: 준비만, 실행은 보고 뒤).
컵 놓기 (place_cup.py) 와 같은 방식 + 막대 전용:
  - 놓을 자리 = 기본은 고정값 FIXED_TARGET (12/01 사용자 지시, 스캔과 무관). (예전 기본: 모델이 막대를 닫은 자세의 손끝 (저장된 첫 사진 00.jpg + 시작 상태로 모델 출력을 다시 계산, 로그의 cmd_1s·cmd_end 와 맞는지 확인). --target X Y 로 다른 자리를 줄 수도 있다.
  - 막대는 둥글지 않으므로 손 방향 (yaw = q1 - q5) 을 닫은 자세 그대로 유지해서 놓는다 → 막대가 쥔 방향 그대로 눕는다 (놓는 자리가 같으면 q5 도 같다).
  - 놓는 높이: 모델 명령 높이는 판 아래 (-0.042 m) 까지 흔들려서 판 위 쥘 높이 (접근 계획의 grasp_z 0.0171) 밑으로는 안 내려가게 제한하고, 거기서 RELEASE_UP (기본 1.5 cm = 판 위 약 2.5 cm) 위에서 놓는다.
  - 숙임은 닫은 자세 값, 안 닿으면 숙임을 낮춰 본다 (막대는 숙임이 바뀌어도 손가락 닫힘 축이 수평이라 방향이 그대로).
  - 안전 검사: 든 막대 (길이 21 cm 선분, 방향 = 손 yaw) 와 접시·컵 (원통) 사이 간격을 경로 샘플마다 계산해 출력.
기본은 계산만 (팔에 안 보냄). --go 는 그리퍼가 닫힌 상태 (0.2 미만) 에서만 보낸다. 막대는 그리퍼 값으로 쥠을 못 가리므로 보내기 전에 끝 사진을 사람이 확인한다.
usage: ~/act_infer_venv/bin/python place_stick.py RUN_DIR [--target X Y] [--release-up 0.015] [--plate X Y] [--cup X Y] [--speed 1.5] [--json OUT.json] [--go]"""
import argparse, asyncio, json, math, os, sys, time
SC = os.path.expanduser('~/robot-programming-team-project/table_setting_ws/src/ts_webots_sim/scripts'); sys.path.insert(0, SC)
import numpy as np, cv2
import omx_ik as K
import visual_req as vr
import act_try as A

MODEL_DIR = os.path.expanduser('~/Downloads/act_chopsticks_floor_chunk600_model_1128/models')
FOLD_Q = [0.0, -0.798, 0.983, 0.939, 0.0]
RETRACT = [-0.147, 0.105, 1.132]
TOL = [0.12, 0.15, 0.12, 0.2, 0.15]
FIXED_TARGET = (0.1055, 0.2988)                        # 12/01 17:44 스캔의 막대 위치 (base_link, 팔 축 기준 거리 0.321 m·각도 69°). 사용자 지시: 막대는 스캔과 상관없이 이 자리로 놓는다 ("지금 저 상태")
GRASP_Z_MIN = 0.0171                                   # 접근 계획의 막대 쥘 높이 (판 0.0071 + 1 cm)
STICK_HALF, STICK_BELOW = 0.105, 0.012                 # 막대 길이 21 cm 의 절반, 손끝 (막대 가운데) 에서 막대 아랫면까지
OBST = {'plate': ((0.0267, 0.2742), 0.10, 0.035),      # (중심 base_link, 반지름 (추정), 윗면 높이 (추정))   12/01 16:47 스캔
        'cup': ((-0.1092, 0.2557), 0.045, 0.099)}


def recompute(run_dir, horizon=420):
    rows = [json.loads(l) for l in open(os.path.join(run_dir, 'log.jsonl'))]
    r0 = [r for r in rows if r.get('k') == 0][0]; rend = [r for r in rows if r.get('k') == 'end'][0]
    pol, pre, post = A.load('chopsticks', MODEL_DIR)
    ch = A.predict(pol, pre, post, cv2.imread(os.path.join(run_dir, '00.jpg')), list(r0['q']) + [r0['g']])
    cmd = ch[:horizon]
    d1 = float(np.abs(np.array(ch[29][:5]) - np.array(r0['cmd_1s'][:5])).max()); d2 = float(np.abs(np.array(cmd[horizon - 1][:5]) - np.array(r0['cmd_end'][:5])).max())
    gi = int(np.where(cmd[:, 5] < r0['g'] - 0.15)[0][0])
    return A.clamp(cmd[gi]), gi, d1, d2, rend


def seg_dist(p, yaw, c):
    """점 c 와 중심 p·방향 yaw·반길이 STICK_HALF 선분 사이 거리."""
    ux, uy = math.cos(yaw), math.sin(yaw)
    t = max(-STICK_HALF, min(STICK_HALF, (c[0] - p[0]) * ux + (c[1] - p[1]) * uy))
    return math.hypot(c[0] - (p[0] + t * ux), c[1] - (p[1] + t * uy))


def clearance(qs_wps, q_start, obst):
    """경로 (관절 공간 직선 보간 샘플) 에서 든 막대와 장애물 (원통) 사이.
    반환: {이름: {'vert': 가로로 겹칠 때 막대 아랫면 - 윗면 의 최소 (없으면 None), 'gap_low': 막대 아랫면이 윗면 + 2 cm 보다 낮을 때 가로 간격 최소 (없으면 None)}}"""
    pts = [q_start] + [w['q'] for w in qs_wps if 'q' in w]
    out = {n: {'vert': None, 'gap_low': None} for n in obst}
    for a, b in zip(pts[:-1], pts[1:]):
        for i in range(0, 41):
            f = i / 40.0; q = [x + (y - x) * f for x, y in zip(a, b)]
            x, y, z = K.fk(q); yaw = q[0] - q[4]; bottom = z - STICK_BELOW
            for n, (c, r, top) in obst.items():
                gap = seg_dist((x, y), yaw, c) - r - 0.005
                if gap < 0:
                    v = bottom - top
                    out[n]['vert'] = v if out[n]['vert'] is None else min(out[n]['vert'], v)
                if bottom < top + 0.02:
                    out[n]['gap_low'] = gap if out[n]['gap_low'] is None else min(out[n]['gap_low'], gap)
    return out


def build(qg, q_now, release_up, speed, obst, target=None, arc_n=4):
    xg, yg, zg = K.fk(qg)
    jx, jy = K.J1[0], K.J1_Y
    xt, yt = target if target else (xg, yg)
    yaw_c = qg[0] - qg[4]                                 # 손 방향 (막대 방향) 유지
    z_contact = max(zg, GRASP_Z_MIN); z_rel = z_contact + release_up
    R = lambda q: [round(float(v), 4) for v in q]
    x0, y0, z0 = K.fk(q_now)
    r0, a0 = math.hypot(x0 - jx, y0 - jy), math.atan2(y0 - jy, x0 - jx)
    r_t, a_t = math.hypot(xt - jx, yt - jy), math.atan2(yt - jy, xt - jx)
    pitch0, q5h = q_now[1] + q_now[2] + q_now[3], q_now[4]
    pitch_c = qg[1] + qg[2] + qg[3]
    # 숙임: 닫은 자세 값부터 낮춰 가며 놓는 자세와 그 위 (z_rel + 6 cm … 2 cm) 가 닿는 첫 값
    chosen = None
    for pitch in [pitch_c] + [p for p in (1.3, 1.2, 1.1, 1.0, 0.9) if p < pitch_c - 1e-6]:
        try:
            qp = K.ik(xt, yt, z_rel, yaw=yaw_c, pitch=pitch)
            z_up = None
            for up in (0.06, 0.05, 0.04, 0.03, 0.02):
                try:
                    K.ik(xt, yt, z_rel + up, yaw=yaw_c, pitch=pitch); z_up = z_rel + up; break
                except ValueError:
                    continue
            if z_up is not None:
                chosen = (pitch, qp, z_up); break
        except ValueError:
            continue
    if chosen is None:
        raise ValueError('놓을 자리 (%.3f, %.3f) 에 팔이 안 닿음 (거리 %.3f m, 숙임 %.2f 까지 낮춰도)' % (xt, yt, r_t, pitch_c))
    pitch_p, qp, z_up = chosen
    q5_t = qp[4]
    best = None
    for peak in (0.32, 0.30, 0.28, 0.26, 0.24, 0.22, 0.20, 0.18, 0.16, 0.14):
        try:
            amp = (peak - max(z0, z_up)) / max(math.sin(math.pi * i / arc_n) for i in range(1, arc_n))
            wps = []
            for i in range(1, arc_n + 1):
                f = i / float(arc_n)
                r, a = r0 + (r_t - r0) * f, a0 + (a_t - a0) * f
                q = K.ik_q5(jx + r * math.cos(a), jy + r * math.sin(a), z0 + (z_up - z0) * f + amp * math.sin(math.pi * f), q5h + (q5_t - q5h) * f, pitch0 + (pitch_p - pitch0) * f)
                wps.append({'q': R(q), 'tag': 'arc%d' % i if i < arc_n else 'above'})
        except ValueError:
            continue
        cl = clearance(wps, q_now, obst)
        ok = all(v['vert'] is None or v['vert'] >= 0.02 for v in cl.values())
        if best is None:
            best = (peak, wps)
        if ok:
            best = (peak, wps); break
    if best is None:
        raise ValueError('호를 만들 수 없음 (어느 높이도 안 닿음)')
    peak, wps = best
    q_place = R(K.ik(xt, yt, z_rel, yaw=yaw_c, pitch=pitch_p)); q_up = R(K.ik(xt, yt, z_up, yaw=yaw_c, pitch=pitch_p))
    q1t = q_place[0]; q5p = q_place[4]
    wps += [{'q': q_place, 'tag': 'place', 't': 2.5}, {'g': 0.60, 'grip_t': 0.8, 'tag': 'release'}, {'q': q_up, 'tag': 'up'},
            {'q': R([q1t] + RETRACT + [q5p]), 'tag': 'fold_retract'},
            {'q': R([q1t] + FOLD_Q[1:4] + [q5p]), 'tag': 'fold_shape'},
            {'q': R([q1t / 2] + FOLD_Q[1:4] + [q5p / 2]), 'tag': 'fold_turn'},
            {'q': R(FOLD_Q), 'tag': 'fold'}]
    req = {'id': 'place_stick_%s' % time.strftime('%H%M%S'), 'waypoints': vr.subdivide(wps, 0.9), 'speed_scale': speed, 'end': 'fold', 'tol': TOL, 'object': 'chopsticks', 'timeout_s': 150}
    cl_all = clearance(req['waypoints'], q_now, obst)
    info = {'close_xyz': R([xg, yg, zg]), 'place_xy': R([xt, yt]), 'place_r': round(r_t, 3), 'place_deg': round(math.degrees(a_t), 1),
            'z_close_cmd': round(zg, 4), 'z_contact': round(z_contact, 4), 'z_release': round(z_rel, 4), 'z_above': round(z_up, 4),
            'pitch_close': round(pitch_c, 3), 'pitch_place': round(pitch_p, 3), 'yaw_hand': round(yaw_c, 3), 'q5_place': round(q5p, 3),
            'arc_peak': peak, 'q_place': q_place, 'n_wps': len(req['waypoints']),
            'clearance': {n: {k: (None if v is None else round(v, 3)) for k, v in d.items()} for n, d in cl_all.items()}}
    return req, info


async def run(req, out_dir):
    import websockets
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
            t1 = time.time()
            while True:
                r = br.results.get(rid)
                if r is not None and not r.get('ok'):
                    raise RuntimeError('데몬이 %s 를 못 함: %s' % (rid, r.get('why')))
                if (br.status or {}).get('g', -1) > 0.56 and (br.status or {}).get('ros_run_id') == rid:
                    break
                if time.time() - t1 > 150:
                    raise RuntimeError('그리퍼 열림을 못 봄 (시간 초과)')
                await asyncio.sleep(0.1)
            print('그리퍼 열림 확인 (g %.2f) → 위로 올라오길 기다림' % br.status['g'], flush=True)
            t1 = time.time()
            while time.time() - t1 < 30 and max(abs(a - b) for a, b in zip(br.status['q'], up_q)) > 0.10:
                await asyncio.sleep(0.05)
            try:
                cv2.imwrite(os.path.join(out_dir, 'placed.jpg'), await br.snap('place_stick_view_%s' % rid)); print('놓은 뒤 사진 저장', flush=True)
            except Exception as e:
                print('사진 실패: %r' % e)
            t1 = time.time()
            while br.results.get(rid) is None and time.time() - t1 < 90:
                await asyncio.sleep(0.2)
        except RuntimeError as e:
            print('멈춤:', e)
        s = br.status or {}; r = br.results.get(rid) or {}
        d = max(abs(a - b) for a, b in zip(s.get('q') or [9] * 5, FOLD_Q))
        print('끝 팔: q %s g %s | 기본 자세와 최대 차 %.3f rad | 데몬 결과 ok=%s total_s=%s why=%s' % ([round(v, 3) for v in (s.get('q') or [])], s.get('g'), d, r.get('ok'), r.get('total_s'), r.get('why')), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('run_dir')
    p.add_argument('--release-up', type=float, default=0.05); p.add_argument('--speed', type=float, default=1.4)
    p.add_argument('--target', type=float, nargs=2, default=None)
    p.add_argument('--deg', type=float, default=None, help='놓을 자리의 팔 축 기준 각도 (정면 0, 왼쪽 +). 접시·컵과 같은 방식. 안 주면 FIXED_TARGET 의 각도')
    p.add_argument('--radius', type=float, default=None, help='놓을 자리의 팔 축 기준 거리 m. 안 주면 FIXED_TARGET 의 거리')
    p.add_argument('--scan-json', default=None, help='쥐기 시험 때의 scan 결과 (/tmp/scan_<시각>.json). 그 막대의 base_link 위치 (approach.meta.obj_base_xy) 를 놓을 자리로 쓴다 = 막대를 집은 그 자리에 "이대로" 놓기')
    p.add_argument('--plate', type=float, nargs=2, default=None); p.add_argument('--cup', type=float, nargs=2, default=None)
    p.add_argument('--json', default=None); p.add_argument('--go', action='store_true')
    a = p.parse_args()
    obst = dict(OBST)
    if a.plate: obst['plate'] = (tuple(a.plate), obst['plate'][1], obst['plate'][2])
    if a.cup: obst['cup'] = (tuple(a.cup), obst['cup'][1], obst['cup'][2])
    if a.scan_json and not a.target:
        _m = (json.load(open(os.path.expanduser(a.scan_json))).get('approach') or {}).get('meta') or {}
        if not _m.get('obj_base_xy'):
            print('scan 결과에 막대 위치가 없음:', a.scan_json); sys.exit(2)
        a.target = list(_m['obj_base_xy']); print('놓을 자리 = 쥐기 전 스캔의 막대 위치', a.target)
    if not a.target and (a.deg is not None or a.radius is not None):
        _jx, _jy = K.J1[0], K.J1_Y
        _r0, _a0 = math.hypot(FIXED_TARGET[0] - _jx, FIXED_TARGET[1] - _jy), math.degrees(math.atan2(FIXED_TARGET[1] - _jy, FIXED_TARGET[0] - _jx))
        _dd, _rr = (a.deg if a.deg is not None else _a0), (a.radius if a.radius is not None else _r0)
        a.target = [_jx + _rr * math.cos(math.radians(_dd)), _jy + _rr * math.sin(math.radians(_dd))]
        print('놓을 자리 = 팔 축 기준 각도 %.1f°, 거리 %.3f m → 손끝 (%.4f, %.4f)' % (_dd, _rr, a.target[0], a.target[1]))
    if not a.target:
        a.target = list(FIXED_TARGET); print('놓을 자리 = 고정값 FIXED_TARGET', a.target, '(--deg/--radius, --target, --scan-json 으로 바꿀 수 있음)')
    qg, gi, d1, d2, rend = recompute(os.path.expanduser(a.run_dir))
    print('재계산 vs 로그: cmd_1s 최대 차 %.4f, cmd_end 최대 차 %.4f rad | 닫는 스텝 %d | 닫은 자세 q %s' % (d1, d2, gi, [round(v, 3) for v in qg]))
    q_now = list(rend['q'])
    if a.go:
        async def now():
            import websockets
            async with websockets.connect(A.URL, max_size=8 * 1024 * 1024) as ws:
                br = A.Bridge(ws); await br.setup()
                t0 = time.time()
                while br.status is None and time.time() - t0 < 10:
                    await asyncio.sleep(0.1)
                return br.status
        st = asyncio.run(now())
        if not st or st['g'] > 0.2:
            print('그리퍼가 닫힌 상태가 아님 (그리퍼 %s) → 보내지 않음' % (st or {}).get('g')); sys.exit(1)
        q_now = list(st['q'])
    req, info = build(qg, q_now, a.release_up, a.speed, obst, tuple(a.target) if a.target else None)
    print(json.dumps(info, ensure_ascii=False))
    for w in req['waypoints']:
        if 'q' in w:
            xyz = K.fk(w['q']); print('  %-22s q %s  tip (%.3f, %.3f, %.3f)  j1 %.0f°' % (w.get('tag'), [round(v, 2) for v in w['q']], xyz[0], xyz[1], xyz[2], math.degrees(w['q'][0])))
        else:
            print('  %-22s %s' % (w.get('tag'), {k: v for k, v in w.items() if k in ('g', 'grip_t')}))
    if a.json:
        json.dump({'req': req, 'q_now': q_now, 'g_now': rend['g']}, open(a.json, 'w'))
    if a.go:
        asyncio.run(run(req, os.path.expanduser('~/lerobot_runs/act_real/%s_stick_place' % time.strftime('%m%d_%H%M%S'))))
    else:
        print('(계산만 함, 팔에 안 보냄)')

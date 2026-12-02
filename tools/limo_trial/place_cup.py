#!/usr/bin/env python3
"""컵 쥔 직후 (ACT 컵 모델 시험 로그 폴더) → 컵을 집었던 그 자리에 도로 놓고 접힌 기본 자세로 돌아오는 경로 (12/01, 사용자 지시).
사용자 조건: 옆에 접시가 붙어 있어도 되지만 접시를 쳐서 크게 움직이면 안 된다. → 컵 아랫면이 접시 위로 지나갈 때 높이 여유를 계산해 출력한다.
접시 놓기 (place_table_left.py) 와 같은 방식 + 컵 전용:
  - 놓을 자리 = 모델이 컵을 닫은 자세의 손끝 (저장된 첫 사진 00.jpg + 시작 상태로 모델 출력을 다시 계산, 로그의 cmd_1s·cmd_end 와 맞는지 확인) → 컵을 쥔 그대로의 자리.
  - 놓는 자세의 숙임·손목 굴림도 닫은 자세 값. 놓는 높이 = 닫은 높이 + RELEASE_UP.
  - 시작 (쥔 자세) → 호 (손끝 높이를 부풀려 가며 거리·각도·숙임·손목 굴림을 섞음, 접시 위를 높이 지나가게) → 놓을 점 위 → 내림 → 열기 → 올림 → 접기 경로 (데몬 접기와 같은 모양) → 기본 자세.
기본은 계산만 (팔에 안 보냄). --go 는 컵을 쥔 상태 (그리퍼 0.2~0.55) 에서만 보낸다.
usage: ~/act_infer_venv/bin/python place_cup.py RUN_DIR [--release-up 0.02] [--plate X Y] [--json OUT.json] [--go]"""
import argparse, asyncio, json, math, os, sys, time
SC = os.path.expanduser('~/robot-programming-team-project/table_setting_ws/src/ts_webots_sim/scripts'); sys.path.insert(0, SC)
import numpy as np, cv2
import omx_ik as K
import visual_req as vr
import act_try as A

MODEL_DIR = os.path.expanduser('~/Downloads/act_cup_full_chunk600_model_1126/models')
FOLD_Q = [0.0, -0.798, 0.983, 0.939, 0.0]
RETRACT = [-0.147, 0.105, 1.132]
TOL = [0.12, 0.15, 0.12, 0.2, 0.15]
CUP_R, CUP_BELOW_TIP = 0.045, 0.06                     # 든 컵: 반지름, 손끝 (쥔 자리) 에서 컵 아랫면까지 (컵 높이 9.2 cm, 손끝 높이 6.2 cm 에서 쥠 → 약 6 cm)
PLATE = (0.0495, 0.2874); PLATE_R, PLATE_TOP = 0.10, 0.035   # 12/01 16:26 스캔의 접시 중심 (base_link), 반지름·윗면 높이는 추정 (미측정)


def recompute(run_dir, horizon=420):
    rows = [json.loads(l) for l in open(os.path.join(run_dir, 'log.jsonl'))]
    r0 = [r for r in rows if r.get('k') == 0][0]; rend = [r for r in rows if r.get('k') == 'end'][0]
    pol, pre, post = A.load('cup', MODEL_DIR)
    ch = A.predict(pol, pre, post, cv2.imread(os.path.join(run_dir, '00.jpg')), list(r0['q']) + [r0['g']])
    cmd = ch[:horizon]
    d1 = float(np.abs(np.array(ch[29][:5]) - np.array(r0['cmd_1s'][:5])).max()); d2 = float(np.abs(np.array(cmd[horizon - 1][:5]) - np.array(r0['cmd_end'][:5])).max())
    gi = int(np.where(cmd[:, 5] < r0['g'] - 0.15)[0][0])
    return A.clamp(cmd[gi]), gi, d1, d2, rend


def clearance(wps, q_start):
    """든 컵 (원통: 반지름 CUP_R, 아랫면 = 손끝 - CUP_BELOW_TIP) 과 접시 (원통: 반지름 PLATE_R, 윗면 PLATE_TOP) 사이.
    가로로 겹치는 샘플 (컵 축이 접시 중심에서 PLATE_R + CUP_R 안) 에서 컵 아랫면 - 접시 윗면 의 최소값, 없으면 None. 관절 공간 직선 보간으로 샘플."""
    pts = [q_start] + [w['q'] for w in wps if 'q' in w]
    best, where = None, None
    for a, b in zip(pts[:-1], pts[1:]):
        for i in range(0, 41):
            f = i / 40.0; q = [x + (y - x) * f for x, y in zip(a, b)]
            x, y, z = K.fk(q)
            if math.hypot(x - PLATE[0], y - PLATE[1]) < PLATE_R + CUP_R:
                c = (z - CUP_BELOW_TIP) - PLATE_TOP
                if best is None or c < best:
                    best, where = c, (round(x, 3), round(y, 3), round(z, 3))
    return best, where


def build(qg, q_now, release_up, speed, arc_n=4, target=None):
    """target = 놓을 손끝 (x, y) (기본: 모델이 컵을 닫은 자리). 숙임은 닫은 자세 값부터 낮춰 가며 놓는 자세와 그 위가 닿는 첫 값."""
    xg, yg, zg = K.fk(qg)
    jx, jy = K.J1[0], K.J1_Y
    xt, yt = target if target else (xg, yg)
    pitch_c, q5_c = qg[1] + qg[2] + qg[3], qg[4]
    z_rel = zg + release_up
    x0, y0, z0 = K.fk(q_now)
    r0, a0 = math.hypot(x0 - jx, y0 - jy), math.atan2(y0 - jy, x0 - jx)
    r_t, a_t = math.hypot(xt - jx, yt - jy), math.atan2(yt - jy, xt - jx)
    pitch0, q5h = q_now[1] + q_now[2] + q_now[3], q_now[4]
    R = lambda q: [round(float(v), 4) for v in q]
    chosen = None
    for pitch in [pitch_c] + [p for p in (1.3, 1.2, 1.1, 1.0, 0.9) if p < pitch_c - 1e-6]:
        try:
            K.ik_q5(xt, yt, z_rel, q5_c, pitch)
        except ValueError:
            continue
        z_up = None
        for up in (0.06, 0.05, 0.04, 0.03, 0.02):          # 놓을 점 위 높이: 닿는 가장 높은 값
            try:
                K.ik_q5(xt, yt, z_rel + up, q5_c, pitch); z_up = z_rel + up; break
            except ValueError:
                continue
        if z_up is not None:
            chosen = (pitch, z_up); break
    if chosen is None:
        raise ValueError('놓을 자리 (%.3f, %.3f) 에 팔이 안 닿음 (거리 %.3f m, 숙임 %.2f 까지 낮춰도)' % (xt, yt, r_t, pitch_c))
    pitch_p, z_up = chosen
    peaks = (0.32, 0.30, 0.28, 0.26, 0.24, 0.22, 0.20, 0.18, 0.16, 0.14)
    best = None
    for peak in peaks:                                     # 가장 높은 가능한 호부터, 접시 위 여유 >= 2 cm 인 첫 것
        try:
            amp = (peak - max(z0, z_up)) / max(math.sin(math.pi * i / arc_n) for i in range(1, arc_n))
            wps = []
            for i in range(1, arc_n + 1):
                f = i / float(arc_n)
                r, a = r0 + (r_t - r0) * f, a0 + (a_t - a0) * f
                q = K.ik_q5(jx + r * math.cos(a), jy + r * math.sin(a), z0 + (z_up - z0) * f + amp * math.sin(math.pi * f), q5h + (q5_c - q5h) * f, pitch0 + (pitch_p - pitch0) * f)
                wps.append({'q': R(q), 'tag': 'arc%d' % i if i < arc_n else 'above'})
        except ValueError:
            continue
        cl, where = clearance(wps, q_now)
        if best is None:
            best = (peak, wps, cl, where)
        if cl is None or cl >= 0.02:
            best = (peak, wps, cl, where); break
    if best is None:
        raise ValueError('호를 만들 수 없음 (어느 높이도 안 닿음)')
    peak, wps, cl, where = best
    q_place, q_up = R(K.ik_q5(xt, yt, z_rel, q5_c, pitch_p)), R(K.ik_q5(xt, yt, z_up, q5_c, pitch_p))
    q1t = q_place[0]
    wps += [{'q': q_place, 'tag': 'place', 't': 2.5}, {'g': 0.60, 'grip_t': 0.8, 'tag': 'release'}, {'q': q_up, 'tag': 'up'},
            {'q': R([q1t] + RETRACT + [q5_c]), 'tag': 'fold_retract'},
            {'q': R([q1t] + FOLD_Q[1:4] + [q5_c]), 'tag': 'fold_shape'},
            {'q': R([q1t / 2] + FOLD_Q[1:4] + [q5_c / 2]), 'tag': 'fold_turn'},
            {'q': R(FOLD_Q), 'tag': 'fold'}]
    req = {'id': 'place_cup_%s' % time.strftime('%H%M%S'), 'waypoints': vr.subdivide(wps, 0.9), 'speed_scale': speed, 'end': 'fold', 'tol': TOL, 'object': 'cup', 'timeout_s': 150}
    cl_all, where_all = clearance([w for w in req['waypoints'] if 'q' in w], q_now)
    info = {'close_xyz': R([xg, yg, zg]), 'place_xy': R([xt, yt]), 'place_r': round(r_t, 3), 'place_deg': round(math.degrees(a_t), 1),
            'pitch_close': round(pitch_c, 3), 'pitch_place': round(pitch_p, 3), 'q5': round(q5_c, 3),
            'z_release': round(z_rel, 4), 'z_above': round(z_up, 4), 'arc_peak': peak, 'q_place': q_place, 'n_wps': len(req['waypoints']),
            'plate_clearance_m': None if cl_all is None else round(cl_all, 3), 'plate_clearance_at_tip': where_all}
    return req, info


def local_plan_ok(req, q_now, g_now):
    """데몬과 같은 검사 (arm_traj.plan: 관절 한계·점프·바닥·LIMO 몸통·속도) 를 저장소의 arm_traj·arm_daemon.yaml 로 로컬에서 돌린다. 최종 확인은 리모 데몬 (ssh) 으로."""
    import yaml, arm_traj as T
    d = yaml.safe_load(open(os.path.join(SC, '..', 'config', 'arm_daemon.yaml')))
    c = T.settings(d); fold_q = [float(v) for v in d['fold_q']]; gmax = float(d.get('gripper_open_max', 0.70))
    req = dict(req, speed_scale=min(float(req['speed_scale']), float(c['traj_speed_scale_max'])))
    try:
        T.plan(req, q_now, g_now, fold_q, c, gmax, holding=True)
        return True, ''
    except T.TrajRefused as e:
        return False, str(e)


def find_leftmost(qg, q_now, g_now, release_up, speed, radii, deg_start, deg_max, step=1.0, patience=3, y_min=None):
    """내려놓을 수 있는 가장 왼쪽 (팔 축 기준 각도가 가장 큰, 왼쪽 +) 자리를 찾는다. 반지름마다 각도를 deg_start 부터 step 도씩 올려 가며
    놓는 경로를 만들고 (build: 닿는지·숙임·호) 데몬 검사 (local_plan_ok) 에 통과하는 마지막 각도. patience 번 연속 실패하면 거기서 멈춘다.
    반환: (best, table). best = (deg, r, req, info) 또는 None. table = [(r, deg, ok, 이유)] 각 반지름의 마지막 성공·첫 실패."""
    jx, jy = K.J1[0], K.J1_Y
    best, table = None, []
    for r in radii:
        last_ok, first_fail, fails, deg = None, None, 0, deg_start
        while deg <= deg_max + 1e-9:
            xt, yt = jx + r * math.cos(math.radians(deg)), jy + r * math.sin(math.radians(deg))
            if y_min is not None and yt < y_min:            # 식탁 안쪽 모서리 (로봇 쪽) 보다 로봇에 가까우면 식탁 밖 → 실패로 친다
                ok, why, req, info = False, '식탁 밖 (손끝 y %.3f < 최소 %.3f)' % (yt, y_min), None, None
            else:
              try:
                req, info = build(qg, q_now, release_up, speed, target=(xt, yt))
                ok, why = local_plan_ok(req, q_now, g_now)
              except ValueError as e:
                ok, why, req, info = False, str(e), None, None
            if ok:
                last_ok, fails = (deg, req, info), 0
            else:
                fails += 1
                if first_fail is None:
                    first_fail = (deg, why)
                if fails >= patience:
                    break
            deg += step
        table.append((r, last_ok[0] if last_ok else None, first_fail))
        if last_ok and (best is None or last_ok[0] > best[0]):
            best = (last_ok[0], r, last_ok[1], last_ok[2])
    return best, table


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
                cv2.imwrite(os.path.join(out_dir, 'placed.jpg'), await br.snap('place_cup_view_%s' % rid)); print('놓은 뒤 사진 저장', flush=True)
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
    p.add_argument('--release-up', type=float, default=0.02); p.add_argument('--speed', type=float, default=1.4)
    p.add_argument('--plate', type=float, nargs=2, default=None); p.add_argument('--json', default=None); p.add_argument('--go', action='store_true')
    p.add_argument('--held-anyway', action='store_true', help='그리퍼 값 (0.2~0.56) 검사를 건너뛴다: 컵 림만 집어 닫힌 값 (-0.04) 으로 나올 때, 사용자가 눈으로 쥐고 있음을 확인하고 지시한 경우에만 (12/02)')
    p.add_argument('--deg', type=float, default=None, help='놓을 자리의 팔 축 기준 각도 (정면 0, 왼쪽 +). 기본은 닫은 자리')
    p.add_argument('--radius', type=float, default=None, help='놓을 자리의 팔 축 기준 거리 m. 기본은 닫은 자리')
    p.add_argument('--leftmost', action='store_true', help='내려놓을 수 있는 가장 왼쪽 (각도 최대) 자리를 찾아 거기에 놓는다')
    p.add_argument('--radii', type=float, nargs='+', default=None, help='--leftmost 에서 시험할 거리 목록 m (기본: 닫은 자리 거리 하나)')
    p.add_argument('--y-min', type=float, default=None, help='--leftmost: 놓을 손끝 y (base_link, 왼쪽 +) 의 최소값 m. 식탁의 로봇 쪽 모서리 + 컵 반지름 + 여유. 모서리 위치를 모르면 안 주면 팔이 닿는 데까지 (식탁 밖일 수 있음)')
    p.add_argument('--deg-min', type=float, default=None, help='--leftmost 시작 각도 (기본: 닫은 자리 각도)'); p.add_argument('--deg-max', type=float, default=170.0)
    a = p.parse_args()
    if a.plate:
        PLATE = tuple(a.plate)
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
        if not st:
            print('/ts/arm/status 안 옴 → 보내지 않음'); sys.exit(1)
        if a.held_anyway:
            print('(--held-anyway: 그리퍼 %.3f 이지만 사용자가 쥐고 있다고 확인 → 검사 건너뜀)' % st['g'], flush=True)
        elif not 0.2 < st['g'] < 0.56:
            print('컵을 쥔 상태가 아님 (그리퍼 %s) → 보내지 않음' % (st or {}).get('g')); sys.exit(1)
        q_now = list(st['q'])
    jx, jy = K.J1[0], K.J1_Y
    xg, yg, _ = K.fk(qg); rc, ac = math.hypot(xg - jx, yg - jy), math.degrees(math.atan2(yg - jy, xg - jx))
    target = None
    if a.leftmost:
        radii = a.radii or [a.radius or rc]
        best, table = find_leftmost(qg, q_now, rend['g'], a.release_up, a.speed, radii, a.deg_min if a.deg_min is not None else ac, a.deg_max, y_min=a.y_min)
        print('가장 왼쪽 찾기 (거리별 마지막 성공 각도 / 첫 실패 이유):')
        for r, ok_deg, ff in table:
            print('  거리 %.3f m: 성공 %s | 첫 실패 %s' % (r, '없음' if ok_deg is None else '%.0f°' % ok_deg, '없음' if ff is None else '%.0f° %s' % (ff[0], ff[1][:110])))
        if best is None:
            print('놓을 수 있는 자리가 없음'); sys.exit(2)
        deg_b, r_b, req, info = best
        print('==> 가장 왼쪽: 각도 %.0f°, 거리 %.3f m, 손끝 (%.3f, %.3f)' % (deg_b, r_b, info['place_xy'][0], info['place_xy'][1]))
    else:
        if a.deg is not None or a.radius is not None:
            dd, rr = (a.deg if a.deg is not None else ac), (a.radius if a.radius is not None else rc)
            target = (jx + rr * math.cos(math.radians(dd)), jy + rr * math.sin(math.radians(dd)))
        req, info = build(qg, q_now, a.release_up, a.speed, target=target)
    print(json.dumps(info, ensure_ascii=False))
    for w in req['waypoints']:
        if 'q' in w:
            xyz = K.fk(w['q']); print('  %-22s q %s  tip (%.3f, %.3f, %.3f)  j1 %.0f°' % (w.get('tag'), [round(v, 2) for v in w['q']], xyz[0], xyz[1], xyz[2], math.degrees(w['q'][0])))
        else:
            print('  %-22s %s' % (w.get('tag'), {k: v for k, v in w.items() if k in ('g', 'grip_t')}))
    if a.json:
        json.dump({'req': req, 'q_now': q_now, 'g_now': rend['g']}, open(a.json, 'w'))
    if a.go:
        asyncio.run(run(req, os.path.expanduser('~/lerobot_runs/act_real/%s_cup_place' % time.strftime('%m%d_%H%M%S'))))
    else:
        print('(계산만 함, 팔에 안 보냄)')

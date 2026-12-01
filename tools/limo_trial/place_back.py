#!/usr/bin/env python3
"""ACT 모델로 접시를 쥔 직후 (시험 로그 폴더) 에서, 모델이 낸 경로를 거꾸로 따라가 집은 자리에 도로 놓는다 (11/30, 사용자 '놔봐').
원리: 저장된 첫 사진(00.jpg)과 시작 상태(log.jsonl 의 k=0)로 모델 출력을 다시 계산한다 (act_try 와 같은 전처리).
  다시 계산한 값이 로그의 cmd_1s·cmd_end 와 맞는지 확인 → 같으면 act_try 가 보낸 것과 같은 웨이포인트를 얻는다.
  경로 = 끝 자세 쪽에서 닫는 스텝의 웨이포인트까지 거꾸로 → (닫은 자리보다 UP_DZ 위) → 그리퍼 열기 → 닫기 전 웨이포인트들을 거꾸로 (위로 빠짐) → 데몬이 hold 뒤 접음.
기본은 계산만 (팔에 안 보냄). --go 를 줘야 보낸다. 사람이 접시를 받쳤는지는 실행 전에 사용자가 확인한다 (이 스크립트는 못 봄).
usage: ~/act_infer_venv/bin/python place_back.py RUN_DIR [--go] [--speed 0.5] [--up-dz 0.01] [--json OUT.json]"""
import argparse, asyncio, json, os, sys, time
SC = os.path.expanduser('~/robot-programming-team-project/table_setting_ws/src/ts_webots_sim/scripts'); sys.path.insert(0, SC)
import numpy as np, cv2, websockets
import act_try as A
import omx_ik

MODEL_DIR = os.path.expanduser('~/Downloads/act_close_plate_full_chunk600_model_1125/models')
TOL = [0.12, 0.15, 0.12, 0.2, 0.15]


def build(run_dir, horizon, up_dz, speed):
    rows = [json.loads(l) for l in open(os.path.join(run_dir, 'log.jsonl'))]
    r0 = rows[0]; state = list(r0['q']) + [r0['g']]
    img = cv2.imread(os.path.join(run_dir, '00.jpg'))
    pol, pre, post = A.load('plate', MODEL_DIR)
    ch = A.predict(pol, pre, post, img, state)
    H = horizon; cmd = ch[:H]
    d1 = float(np.abs(np.array(ch[29][:5]) - np.array(r0['cmd_1s'][:5])).max())
    d2 = float(np.abs(np.array(cmd[H - 1][:5]) - np.array(r0['cmd_end'][:5])).max())
    print('다시 계산한 값 vs 로그: cmd_1s 최대 차 %.4f rad, cmd_end 최대 차 %.4f rad' % (d1, d2))
    step = 10 if H <= 500 else int(np.ceil(H / 50.0))
    idx = list(range(step - 1, H, step))
    if not idx or idx[-1] != H - 1:
        idx.append(H - 1)
    cl = np.where(cmd[:, 5] < r0['g'] - 0.15)[0]
    gi = int(cl[0]); idx = sorted(set(idx) | {gi})
    qg = A.clamp(cmd[gi]); xg, yg, zg = omx_ik.fk(qg)
    pitch = qg[1] + qg[2] + qg[3]
    qp = A.clamp(omx_ik.ik_q5(xg, yg, zg + up_dz, qg[4], pitch))
    R = lambda q: [round(float(v), 4) for v in q]
    wps = [{'q': R(A.clamp(cmd[i]))} for i in reversed(idx) if i > gi]
    wps += [{'q': R(qp), 'tag': 'place', 't': 2.0}, {'g': 0.60, 'grip_t': 0.8, 'tag': 'release'}]
    wps += [{'q': R(A.clamp(cmd[i]))} for i in reversed(idx) if i < gi]
    req = {'id': 'place_back_%s' % time.strftime('%H%M%S'), 'waypoints': wps, 'speed_scale': speed, 'end': 'hold', 'hold_s': 8.0,
           'body_margin': 0.0, 'tol': TOL, 'object': 'plate', 'timeout_s': 120}
    info = {'close_step': gi, 'grasp_wp_q': R(qg), 'grasp_wp_xyz': R([xg, yg, zg]), 'place_q': R(qp), 'place_xyz': R(omx_ik.fk(qp)),
            'pitch': round(float(pitch), 4), 'n_wps': len(wps), 'diff_1s': d1, 'diff_end': d2}
    return req, info


async def run(req, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    async with websockets.connect(A.URL, max_size=8 * 1024 * 1024) as ws:
        br = A.Bridge(ws); await br.setup()
        t0 = time.time()
        while br.status is None and time.time() - t0 < 10:
            await asyncio.sleep(0.1)
        if br.status is None:
            print('/ts/arm/status 안 옴'); return
        s = br.status
        print('보내기 전 팔: q %s g %.3f busy %s' % ([round(v, 3) for v in s['q']], s['g'], s.get('busy')), flush=True)
        await br.pub('/ts/arm/traj', req)
        try:
            await br.wait_reach(req['id'], req['waypoints'][-1]['q'], 150)
            print('경로 끝 자세 도착', flush=True)
        except RuntimeError as e:
            print('멈춤:', e)
        r = br.results.get(req['id'])
        try:
            cv2.imwrite(os.path.join(out_dir, 'end.jpg'), await br.snap('place_end_%s' % req['id']))
            print('끝 사진 저장', flush=True)
        except Exception as e:
            print('끝 사진 실패: %r' % e)
        s = br.status or {}
        print('끝 팔: q %s g %s | 결과 %s' % ([round(v, 3) for v in (s.get('q') or [])], s.get('g'), json.dumps(r, ensure_ascii=False)[:300] if r else None), flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('run_dir'); p.add_argument('--go', action='store_true')
    p.add_argument('--speed', type=float, default=1.4); p.add_argument('--up-dz', type=float, default=0.01)
    p.add_argument('--horizon', type=int, default=420); p.add_argument('--json', default=None)
    a = p.parse_args()
    req, info = build(os.path.expanduser(a.run_dir), a.horizon, a.up_dz, a.speed)
    print(json.dumps(info, ensure_ascii=False))
    if a.json:
        json.dump(req, open(a.json, 'w'))
    if a.go:
        asyncio.run(run(req, os.path.expanduser('~/lerobot_runs/act_real/%s_plate_place' % time.strftime('%m%d_%H%M%S'))))
    else:
        print('(계산만 함, 팔에 안 보냄)')

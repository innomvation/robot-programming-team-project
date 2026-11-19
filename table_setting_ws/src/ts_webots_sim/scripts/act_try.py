#!/usr/bin/env python3
"""11/14 ACT 정책(손목 영상 + 관절 → 다음 관절 명령)을 실물 팔에 시험하는 데스크탑 실행기 (11/20, 리드 결정 '가': 11/13 정책 그대로 되는지 보기).
팔 전용 rosbridge(9092)로: 손목 사진(/ts/arm/vision_req snap → /ts/arm/wrist_photo), 관절(/ts/arm/status) 을 받아 정책에 넣고,
예측한 명령 묶음(100 개 = 3.3 s) 중 앞 1 s 만 데몬 traj 로 보낸다 (데몬 검사·안전 그대로, 실행 중 다음 것을 이어 받기 대기열로).
- 12번(joint2) 명령은 −1.684 (모터 위치 한계 950 과 같은 값) 에서 자른다: 11/13 시범의 리더 명령은 −2.12 까지 갔지만 실제 팔은 −1.69 에서 멈췄다.
  나머지 관절도 코드 한계 안으로 자른다.
- 속도 0.5, 최대 --cycles 번. Ctrl+C 를 누르면 팔 멈춤을 보낸다. 끝나면 데몬이 hold 뒤 스스로 접는다 (올리고 → 돌기).
usage (lerobot-venv, 데스크탑):
  ~/lerobot-venv/bin/python act_try.py --obj cup --dry          팔 안 움직임: 지금 사진으로 예측만 찍음
  ~/lerobot-venv/bin/python act_try.py --obj cup --cycles 8     시작 자세로 간 뒤 정책 실행
"""
import argparse, asyncio, base64, json, os, sys, time
import numpy as np, cv2, torch, websockets
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import omx_ik  # noqa: E402

MODELS = os.path.expanduser('~/Downloads/gdrive_1116/act_results/ACT_training_results_2026-11-14/models')
URL = os.environ.get('ACT_WS', 'ws://100.74.196.60:9092')
START = [0.0, -1.68, 1.67, 1.25, 0.0]          # 11/13 시범 시작 자세 평균 [0, −1.69, 1.67, 1.25, 0] 에서 12번만 한계 안쪽
J2_MIN = -1.684
RUN = time.strftime('%H%M%S')    # 실행마다 다른 id: 데몬은 마지막 결과를 남겨 두어(transient local) 같은 id 면 옛 거부를 새 것으로 읽었다 (11/20)
LIM = list(omx_ik.LIMITS.values())


def clamp(a):
    q = [min(max(float(a[j]), LIM[j][0] + 1e-3), LIM[j][1] - 1e-3) for j in range(5)]
    q[1] = max(q[1], J2_MIN + 1e-3)
    return q


class Bridge:
    def __init__(self, ws):
        self.ws, self.status, self.photos, self.results = ws, None, {}, {}

    async def send(self, d):
        await self.ws.send(json.dumps(d))

    async def setup(self):
        for t, ty in (('/ts/arm/status', 'std_msgs/String'), ('/ts/arm/result', 'std_msgs/String'), ('/ts/arm/wrist_photo', 'sensor_msgs/CompressedImage')):
            await self.send({'op': 'subscribe', 'topic': t, 'type': ty})
        for t, ty in (('/ts/arm/vision_req', 'std_msgs/String'), ('/ts/arm/traj', 'std_msgs/String'), ('/ts/arm/stop', 'std_msgs/Empty')):
            await self.send({'op': 'advertise', 'topic': t, 'type': ty})
        asyncio.get_event_loop().create_task(self.reader())

    async def reader(self):
        async for raw in self.ws:
            m = json.loads(raw)
            if m.get('op') != 'publish':
                continue
            t, msg = m['topic'], m['msg']
            if t == '/ts/arm/status':
                self.status = json.loads(msg['data'])
            elif t == '/ts/arm/result':
                r = json.loads(msg['data']); self.results[r.get('id')] = r
            elif t == '/ts/arm/wrist_photo':
                self.photos[msg['header']['frame_id']] = msg['data']

    async def pub(self, topic, data):
        await self.send({'op': 'publish', 'topic': topic, 'msg': {'data': json.dumps(data)} if data is not None else {}})

    async def snap(self, sid, timeout=8.0):
        await self.pub('/ts/arm/vision_req', {'cmd': 'snap', 'id': sid})
        key, t0 = sid + '.jpg', time.time()
        while key not in self.photos and time.time() - t0 < timeout:
            await asyncio.sleep(0.02)
        if key not in self.photos:
            raise RuntimeError('손목 사진이 안 옴 (%s)' % sid)
        d = self.photos.pop(key)
        buf = base64.b64decode(d) if isinstance(d, str) else bytes(d)
        return cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR)

    async def wait_reach(self, rid, q, timeout=20.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            r = self.results.get(rid)
            if r is not None and not r.get('ok'):
                raise RuntimeError('데몬이 %s 를 못 함: %s' % (rid, r.get('why')))
            s = self.status or {}
            if s.get('ros_run_id') == rid and s.get('q') and max(abs(a - b) for a, b in zip(s['q'], q)) < 0.08:
                return
            await asyncio.sleep(0.05)
        raise RuntimeError('%s 도착 시간 초과' % rid)


def load(obj):
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    path = os.path.join(MODELS, obj, 'pretrained_model')
    pol = ACTPolicy.from_pretrained(path).to('cuda').eval()
    pre, post = make_pre_post_processors(pol.config, pretrained_path=path)
    return pol, pre, post


def predict(pol, pre, post, img_bgr, state):
    im = torch.from_numpy(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float() / 255.0
    b = {'observation.images.wrist': im[None].cuda(), 'observation.state': torch.tensor([state], dtype=torch.float32).cuda(), 'task': ['']}
    with torch.no_grad():
        ch = post(pol.predict_action_chunk(pre(b)))
    ch = ch[0] if ch.ndim == 3 else ch
    return ch.cpu().numpy()


async def main(a):
    pol, pre, post = load(a.obj)
    out = os.path.expanduser('~/lerobot_runs/act_real/%s_%s' % (time.strftime('%m%d_%H%M%S'), a.obj)); os.makedirs(out, exist_ok=True)
    log = open(os.path.join(out, 'log.jsonl'), 'a')
    print('사진·기록:', out, flush=True)
    async with websockets.connect(URL, max_size=8 * 1024 * 1024) as ws:
        br = Bridge(ws); await br.setup()
        t0 = time.time()
        while br.status is None and time.time() - t0 < 10:
            await asyncio.sleep(0.1)
        if br.status is None:
            print('/ts/arm/status 안 옴'); return
        try:
            if not a.dry:
                rid = 'act_start_%s' % RUN
                import arm_traj
                path = arm_traj.fold_points(br.status['q'], START, max_step=0.9)    # 그 자리에서 들기 → 시작 모양 → 돌기 (낮은 곳에서 돌지 않음)
                wps0 = [{'q': [round(v, 4) for v in q]} for q in path]; wps0[-1]['g'] = 0.55
                await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': wps0, 'speed_scale': 0.5, 'end': 'hold', 'hold_s': 6, 'chain': True,
                                             'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15]})
                await br.wait_reach(rid, START, 40)
                print('시작 자세 도착', flush=True)
            lowered = False; gripped = False; lowered_done_close = False; fixed = False
            for k in range(a.cycles):
                s = br.status
                state = list(s['q']) + [s['g']]
                img = await br.snap('act_%d_%s' % (k, RUN))
                cv2.imwrite(os.path.join(out, '%02d.jpg' % k), img)
                ch = predict(pol, pre, post, img, state)
                log.write(json.dumps({'k': k, 't': time.time(), 'q': s['q'], 'g': s['g'], 'cmd_1s': [round(float(v), 4) for v in ch[29]]}) + '\n'); log.flush()
                cmd = ch[:30]
                wps = []
                for i in (9, 19, 29):
                    wps.append({'q': [round(v, 4) for v in clamp(cmd[i])]})   # 시간은 데몬이 속도·가속 한계에 맞춰 정함 (11/20: 0.333 고정이면 들어 올릴 때 joint2 1.44 > 1.2 로 거부)
                g_end = float(cmd[29][5])
                print('%d: 지금 %s g %.2f → 1 s 뒤 %s g %.2f%s' % (k, np.round(s['q'], 2).tolist(), s['g'], np.round(cmd[29][:5], 2).tolist(), g_end,
                                                              '  (12번 자름 %.2f)' % cmd[29][1] if cmd[29][1] < J2_MIN else ''), flush=True)
                if a.dry:
                    break
                # 그리퍼는 열기/닫기 두 가지로 (11/20 실물: 정책 닫기 명령이 0.53 → 0.11 → 0.35~0.40 으로 덜 닫혀 컵을 못 쥠.
                # 11/13 녹화에서 컵이 손가락을 막아 명령도 0.4 근처로 남은 것을 배운 것으로 본다). 한 번 닫기 시작하면 끝까지 닫고 유지
                if a.stop_at_grasp and g_end < s['g'] - 0.15 and not gripped:
                    # 쥐기 직전 멈춤 (11/20 리드: 그 자세에서 손으로 고쳐 보정을 구한다): 이 묶음의 팔 움직임만 하고 그리퍼는 닫지 않는다 →
                    # 멈춤 두 번 = 데몬이 접지 않고 그 자리 유지 (traj_fold_pause_s 안의 두 번째 stop)
                    rid = 'act_pre_grasp_%s' % RUN
                    await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': wps, 'speed_scale': a.speed, 'end': 'hold', 'hold_s': 10, 'chain': True,
                                                 'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': a.obj})
                    await br.wait_reach(rid, wps[-1]['q'], 25)
                    for _ in range(2):
                        await br.send({'op': 'publish', 'topic': '/ts/arm/stop', 'msg': {}}); await asyncio.sleep(0.15)
                    await asyncio.sleep(1.0)
                    q = br.status['q']; x, y, z = omx_ik.fk(q)
                    print('쥐기 직전에서 멈춤 (그 자리 유지): q %s, 손끝 (%.3f, %.3f) 높이 %.3f m' % ([round(v, 4) for v in q], x, y, z + 0.145), flush=True)
                    return
                if gripped:
                    g_end = -0.14
                if abs(g_end - s['g']) > 0.05 or (gripped and s['g'] > 0.0 and not lowered_done_close):
                    closing = g_end < s['g'] - 0.15
                    if closing and a.dz > 0 and s['g'] > 0.45 and not lowered:   # 그리퍼가 아직 열려 있을 때 한 번만 (11/20: 닫기 명령이 세 번 연달아 와서 4.5 cm 내려감)
                        lowered = True
                        # 쥐기 직전: 손끝을 그 자리에서 dz 만큼 수직으로 내린 뒤 닫는다 (11/20 실물: 자리는 맞았는데 살짝 위에서 쥐어 빗나감 —
                        # 11/13 녹화와 식기함 판·컵 높이 차이 또는 처짐). 손끝 수평 위치·숙임·손목은 정책 그대로
                        qe = wps[-1]['q']; x, y, z = omx_ik.fk(qe)
                        try:
                            ql = clamp(omx_ik.ik_q5(x, y, z - a.dz, qe[4], qe[1] + qe[2] + qe[3]))
                            wps.append({'q': [round(v, 4) for v in ql], 't': 1.0, 'tag': 'act_lower'})
                            print('   쥐기 전에 %.1f cm 내림' % (a.dz * 100), flush=True)
                        except ValueError as e:
                            print('   내리기 자세를 못 만듦 (%s) → 그대로 쥠' % e, flush=True)
                    if closing and (a.fix_j1 or a.fix_q5) and not fixed:
                        # 리드가 손으로 고친 쥐기 보정 (11/20 실물 첫 번째 컵: joint1 −0.086, 손목 굴림 −0.425 rad, 높이는 그대로)
                        fixed = True
                        qf = list(wps[-1]['q']); qf[0] += a.fix_j1; qf[4] += a.fix_q5
                        wps.append({'q': [round(v, 4) for v in clamp(qf)], 't': 1.0, 'tag': 'act_fix'})
                        print('   쥐기 보정: joint1 %+.3f, 손목 %+.3f rad' % (a.fix_j1, a.fix_q5), flush=True)
                    if closing:
                        gripped = True; g_end = -0.14; lowered_done_close = True
                    wps[-1]['g'] = round(min(max(g_end, -0.14), 0.70), 3)
                rid = 'act_c%d_%s' % (k, RUN)
                await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': wps, 'speed_scale': a.speed, 'end': 'hold', 'hold_s': 10, 'chain': True,
                                             'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': a.obj})
                await br.wait_reach(rid, wps[-1]['q'], 25)
        except (KeyboardInterrupt, asyncio.CancelledError):
            await br.send({'op': 'publish', 'topic': '/ts/arm/stop', 'msg': {}}); print('Ctrl+C → 팔 멈춤 보냄'); raise
        except RuntimeError as e:
            print('멈춤:', e)
        try:                                   # 끝 자세 사진 (쥐었는지 보기)
            cv2.imwrite(os.path.join(out, 'end.jpg'), await br.snap('act_end_%s' % RUN))
            s = br.status or {}; log.write(json.dumps({'k': 'end', 'q': s.get('q'), 'g': s.get('g')}) + '\n'); log.close()
            print('끝 사진 저장, 그리퍼 %s' % s.get('g'), flush=True)
        except Exception as e:
            print('끝 사진 실패: %r' % e)
        print('끝 (데몬이 hold 뒤 스스로 접음)')


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--obj', default='cup', choices=['cup', 'spoon', 'chopsticks', 'plate'])
    p.add_argument('--dz', type=float, default=0.015, help='쥐기 직전 손끝을 수직으로 내리는 양 m (0 이면 안 내림)')
    p.add_argument('--fix-j1', type=float, default=0.0, help='쥐기 직전 joint1 보정 rad (리드가 손으로 고친 값)')
    p.add_argument('--fix-q5', type=float, default=0.0, help='쥐기 직전 손목 굴림 보정 rad')
    p.add_argument('--stop-at-grasp', action='store_true', help='정책이 처음 닫으려 할 때 닫지 않고 그 자리에서 멈춤 (손으로 고쳐 보정 구하기)')
    p.add_argument('--cycles', type=int, default=8); p.add_argument('--speed', type=float, default=0.5); p.add_argument('--dry', action='store_true')
    a = p.parse_args()
    try:
        asyncio.run(main(a))
    except KeyboardInterrupt:
        pass

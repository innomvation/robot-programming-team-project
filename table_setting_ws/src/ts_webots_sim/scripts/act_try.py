#!/usr/bin/env python3
"""11/14 ACT 정책(손목 영상 + 관절 → 다음 관절 명령)을 실물 팔에 시험하는 데스크탑 실행기 (11/19, 리드 결정 '가': 11/13 정책 그대로 되는지 보기).
팔 전용 rosbridge(9092)로: 손목 사진(/ts/arm/vision_req snap → /ts/arm/wrist_photo), 관절(/ts/arm/status) 을 받아 정책에 넣고,
예측한 명령 묶음(100 개 = 3.3 s) 중 앞 1 s 만 데몬 traj 로 보낸다 (데몬 검사·안전 그대로, 실행 중 다음 것을 이어 받기 대기열로).
- 12번(joint2) 명령은 −1.684 (모터 위치 한계 950 과 같은 값) 에서 자른다: 11/13 시범의 리더 명령은 −2.12 까지 갔지만 실제 팔은 −1.69 에서 멈췄다.
  나머지 관절도 코드 한계 안으로 자른다.
- 속도 0.5, 최대 --cycles 번. Ctrl+C 를 누르면 팔 멈춤을 보낸다. 끝나면 데몬이 hold 뒤 스스로 접는다 (올리고 → 돌기).
usage (lerobot-venv, 데스크탑):
  ~/lerobot-venv/bin/python act_try.py --obj cup --dry          팔 안 움직임: 지금 사진으로 예측만 찍음
  ~/lerobot-venv/bin/python act_try.py --obj cup --cycles 8     시작 자세로 간 뒤 정책 실행

11/25 정후: 접근 자세에서 시작하는 모델 (omx_f_close_plate 학습, 입력 키 observation.images.camera1) 을 '접근 → 모델' 로 이어 시험하려고 추가.
  --model-dir DIR      모델 폴더 (DIR/<물건>/pretrained_model). 환경 변수 ACT_MODELS 도 됨. 기본은 예전 11/14 결과 폴더
  --no-start           고정 시작 자세로 가지 않고 지금 자세에서 바로 시작 (접근 도착 자세). 접힌 자세·받침 자세면 거부
  --wait-approach      모델을 올리고 연결한 뒤 접근 도착 (이어받기 창 chain_open) 을 기다렸다가 바로 시작. --no-start 를 겸한다
  입력 이미지 키는 모델 설정 (config.image_features) 에서 읽는다 (예전 모델은 wrist, 새 모델은 camera1).
  접근 쪽은 hold 를 늘려 줘야 모델이 이어받을 시간이 생긴다: scan 요청 "approach": {..., "hold_s": 8} 또는 approach 의 hold_s.
  쥐기까지 가면 데몬은 쥔 채로는 접지 않고 그 자리를 유지한다 (놓는 동작 없음) → 첫 시험은 --cycles 작게, --dz 0, 팀장 입회.
"""
import argparse, asyncio, base64, json, os, sys, time
import numpy as np, cv2, torch, websockets
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import omx_ik  # noqa: E402

MODELS = os.path.expanduser(os.environ.get('ACT_MODELS', '~/Downloads/gdrive_1116/act_results/ACT_training_results_2026-11-14/models'))
FOLD_Q = [0.0, -0.7823, 0.9971, 0.9618, 0.0015]   # 접힌 기본 자세 (데몬의 접기와 같은 값). --no-start 가 이 자세에서 시작하는 것을 막는 데 씀
URL = os.environ.get('ACT_WS', 'ws://100.74.196.60:9092')
START = [0.0, -1.68, 1.67, 1.25, 0.0]          # 11/13 시범 시작 자세 평균 [0, −1.69, 1.67, 1.25, 0] 에서 12번만 한계 안쪽
J2_MIN = -1.684
RUN = time.strftime('%H%M%S')    # 실행마다 다른 id: 데몬은 마지막 결과를 남겨 두어(transient local) 같은 id 면 옛 거부를 새 것으로 읽었다 (11/19)
LIM = list(omx_ik.LIMITS.values())


def clamp(a):
    q = [min(max(float(a[j]), LIM[j][0] + 1e-3), LIM[j][1] - 1e-3) for j in range(5)]
    q[1] = max(q[1], J2_MIN + 1e-3)
    return q


class Bridge:
    def __init__(self, ws):
        self.ws, self.status, self.photos, self.results = ws, None, {}, {}
        self.vision = {}      # /ts/arm/vision 의 끝난 응답 (id → 응답). detect 용 (cup_refine)

    async def send(self, d):
        await self.ws.send(json.dumps(d))

    async def setup(self):
        for t, ty in (('/ts/arm/status', 'std_msgs/String'), ('/ts/arm/result', 'std_msgs/String'), ('/ts/arm/wrist_photo', 'sensor_msgs/CompressedImage'), ('/ts/arm/vision', 'std_msgs/String')):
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
            elif t == '/ts/arm/vision':
                v = json.loads(msg['data'])
                if v.get('id') and v.get('ok') is not None:
                    self.vision[v['id']] = v

    async def detect(self, obj, timeout=10.0):
        """손목 노드의 detect (YOLO) 로 지금 사진에서 obj 를 찾는다. 응답 dict (boxes: [x1, y1, x2, y2, conf] 목록). 안 오면 None."""
        rid = 'det_%s_%d' % (RUN, int(time.time() * 1000) % 100000)
        t0, sent = time.time(), 0
        while time.time() - t0 < timeout:
            if time.time() - t0 >= sent * 1.0 and sent < 6:       # 노드가 못 받을 수 있어 1 s 마다 다시 (같은 id 는 한 번만 실행됨)
                await self.pub('/ts/arm/vision_req', {'cmd': 'detect', 'object': obj, 'id': rid}); sent += 1
            if rid in self.vision:
                return self.vision.pop(rid)
            await asyncio.sleep(0.05)
        return None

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


def _opt(a, name, default):
    """12/03: 인자 묶음 a 에 name 이 없으면 default. LIMO 의 ts_act_runner.py 는 argparse.Namespace 를 직접 만들어 넘기는데 (팀원 파일, 고치지 않음)
    12/02 에 추가한 --arrive·--go-anyway·--down-after-refine 이 거기에 없어 AttributeError 가 난다. 없을 때의 기본값 = 사용자가 정한 12/02 설정."""
    return getattr(a, name, default)


def load(obj, models=None):
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    path = os.path.join(models or MODELS, obj, 'pretrained_model')
    pol = ACTPolicy.from_pretrained(path).to('cuda').eval()
    pre, post = make_pre_post_processors(pol.config, pretrained_path=path)
    return pol, pre, post


def image_key(pol):
    """모델이 기대하는 이미지 입력 이름 (11/14 모델은 observation.images.wrist, 11/24 접시 모델은 observation.images.camera1).
    하드코딩하면 이름이 다른 모델에서 입력이 안 맞는다."""
    keys = list(getattr(pol.config, 'image_features', {}) or {})
    return keys[0] if keys else 'observation.images.wrist'


def predict(pol, pre, post, img_bgr, state):
    im = torch.from_numpy(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float() / 255.0
    b = {image_key(pol): im[None].cuda(), 'observation.state': torch.tensor([state], dtype=torch.float32).cuda(), 'task': ['']}
    with torch.no_grad():
        ch = post(pol.predict_action_chunk(pre(b)))
    ch = ch[0] if ch.ndim == 3 else ch
    return ch.cpu().numpy()


async def main(a):
    if a.refine_only:
        pol = pre = post = None       # 11/27: 보정만 시험할 때는 모델을 올리지 않는다 (젓가락은 아직 모델이 없다)
        print('--refine-only: 모델을 올리지 않음', flush=True)
    else:
        pol, pre, post = load(a.obj, os.path.expanduser(a.model_dir) if a.model_dir else None)
        print('모델 입력 이미지 키:', image_key(pol), '| chunk', pol.config.chunk_size, flush=True)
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
            if a.wait_approach:
                # 11/25: 모델은 이미 올라가 있고 연결도 됐다. 접근 (scan 의 approach 또는 approach 명령) 이 도착해 이어받기 창 (chain_open) 이 열리면
                # 그 hold 안에 바로 시작한다. 시작 자세로 가지 않는다.
                print('접근 도착 대기 중 (최대 %d s). 다른 터미널에서 scan+approach 를 보내세요 (hold_s 를 8 정도로).' % a.wait_timeout, flush=True)
                # 11/25 수정: 접근 궤적 id 가 보이는 순간은 접근이 '시작'된 때다 (그때 팔은 아직 전체 보기에 있었다). '도착' 은 그 궤적이 실행되는 동안
                # 팔이 실제로 움직였다가 (>0.1 rad) 연속 3번의 상태 갱신 (5 Hz) 에서 거의 안 변할 때 (<0.01 rad) 로 본다.
                t1 = time.time(); got = False
                cur_id = None; q_first = None; moved = False; calm = 0; q_prev = None; last_obj = None
                while time.time() - t1 < a.wait_timeout:
                    s = br.status or {}
                    rid_run = str(s.get('ros_run_id') or '')
                    is_ap = bool(s.get('chain_open') and s.get('q') and ('approa' in rid_run or '_ap_' in rid_run) and rid_run.endswith('_s'))
                    if not is_ap:
                        cur_id = None; moved = False; calm = 0; q_prev = None; q_first = None
                    else:
                        if cur_id != rid_run:
                            cur_id, q_first, moved, calm, q_prev = rid_run, list(s['q']), False, 0, None
                            print('접근 궤적 감지 (%s) → 도착 (움직였다가 멈춤) 대기' % rid_run, flush=True)
                        if id(s) != last_obj:                       # 새 상태 메시지일 때만 (5 Hz)
                            last_obj = id(s); q = list(s['q'])
                            if max(abs(x - y) for x, y in zip(q, q_first)) > 0.1:
                                moved = True
                            if q_prev is not None and max(abs(x - y) for x, y in zip(q, q_prev)) < 0.01:
                                calm += 1
                            else:
                                calm = 0
                            q_prev = q
                            if moved and calm >= 3:
                                got = True; break
                    await asyncio.sleep(0.05)
                if not got:
                    print('접근 도착을 못 봄 (시간 초과) → 아무것도 안 함'); return
                print('접근 도착 감지 (%s, 멈춤 확인) → %s' % (rid_run, '보정' if (a.refine or a.refine_only) else '바로 시작'), flush=True)
                if a.refine or a.refine_only:
                    # 11/26: 접근 도착 사진에서 컵을 시범 시작 구도로 맞춘다 (cup_refine.py). 못 맞추면 모델을 시작하지 않는다 (데몬이 hold 뒤 접음)
                    # 11/27: 젓가락·숟가락은 막대의 긴 쪽이 화면 세로가 되게 손목을 돌리는 보정 (stick_refine.py), 컵·접시는 구도 보정 (cup_refine.py)
                    if a.obj in ('chopsticks', 'spoon'):
                        import stick_refine as rf
                    else:
                        import cup_refine as rf
                    rkw = dict(obj=a.obj, speed=a.speed, align=not a.no_align)
                    if _opt(a, 'go_anyway', True):      # 실행기 (인자 없음) 는 12/02 설정대로 켬
                        if a.obj in ('chopsticks', 'spoon', 'cup'):
                            rkw['go_anyway'] = True       # 11/30 사용자 지시: 이동 2번 뒤 허용치 밖이어도 모델 시작 (12/02 컵도)
                        else:
                            print('(--go-anyway 는 젓가락·숟가락·컵 보정만 지원 → 무시)', flush=True)
                    ok, info = await rf.refine(br, out, RUN, **rkw)
                    log.write(json.dumps({'k': 'refine', 'ok': ok, 'info': info}, ensure_ascii=False) + '\n'); log.flush()
                    if not ok:
                        print('보정 실패 → 모델을 시작하지 않음 (%s)' % info.get('why'), flush=True); return
                    print('보정 완료%s (이동 합계 %s cm)' % (' (허용치 밖, --go-anyway)' if info.get('go_anyway') else '', info.get('total_cm')), flush=True)
                    if a.refine_only:
                        cv2.imwrite(os.path.join(out, 'end.jpg'), await br.snap('act_end_%s' % RUN))
                        print('--refine-only: 모델은 실행하지 않음 (데몬이 hold 뒤 접음)', flush=True); return
                    down_m = _opt(a, 'down_after_refine', 0.0004 if a.obj == 'cup' else 0.0)
                    if down_m > 0:
                        # 12/02 사용자 지시: 보정이 끝나면 바로 손끝만 수직으로 down_after_refine m 내리고 (손목 굴림·숙임 그대로) 바로 모델을 시작한다.
                        # 처진 만큼은 반영하지 않는다 (명령만큼, 실제는 명령과 상관없이 약 12 mm 더 내려갔다: 12/02 실측, 명령 0.3 mm 에 12.7 mm). 보정의 마지막 이동이 'hold' 창에 있어 접히지 않고 이어 받는다.
                        s0 = br.status or {}; q0d = list(s0['q']); xd, yd, zd = omx_ik.fk(q0d); pd = q0d[1] + q0d[2] + q0d[3]
                        qd = clamp(omx_ik.ik_q5(xd, yd, zd - down_m, q0d[4], pd))
                        rid_d = 'act_down_%s' % RUN
                        await br.pub('/ts/arm/traj', {'id': rid_d, 'waypoints': [{'q': [round(v, 4) for v in qd]}], 'speed_scale': a.speed, 'end': 'hold', 'hold_s': 8, 'chain': True,
                                                     'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': a.obj})
                        # 12/02 실물: wait_reach 는 목표가 허용 오차 (0.03 rad 안팎) 안에 이미 있으면 바로 돌아와서 0.5 cm (약 0.02 rad) 이동은 시작도 전에 '도착' 으로 끝났다
                        # (내려간 높이 0.0 mm, 모델 시작 상태 높이 = 보정 끝 높이). 이 id 의 실행이 시작되고 팔이 멈출 때까지 기다리는 settle 로 기다린다.
                        import cup_refine as _cr
                        try:
                            await _cr.settle(br, qd, 15.0, rid_d)
                        except RuntimeError as e:
                            print('   (내리기 이동이 끝까지 확인되지 않음: %s → 그대로 모델 시작)' % e, flush=True)
                        s1 = br.status or {}; zn = omx_ik.fk(list(s1['q']))[2]
                        print('보정 뒤 손끝을 %.1f cm 내림 (명령) → 실제 %.1f mm 내려감 (손끝 높이 %.3f → %.3f m) → 모델 시작' % (down_m * 100, (zd - zn) * 1000, zd, zn), flush=True)
            elif a.no_start:
                s = br.status or {}
                if not s.get('q') or max(abs(x - y) for x, y in zip(s['q'], FOLD_Q)) < 0.25:
                    print('--no-start: 팔이 접힌 자세 (또는 상태 없음) → 접근 자세에서 시작하는 모델을 접힌 자세에서 돌리지 않음. 먼저 접근하세요'); return
            if not a.dry and not (a.no_start or a.wait_approach):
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
                H = max(10, min(int(a.horizon), len(ch)))      # 11/25: 한 사이클에 보내는 스텝 수 (30 = 1 s, 최대 chunk 100 = 3.3 s). 궤적은 처음·끝에서 멈추니 길수록 멈춤이 줄어든다
                log.write(json.dumps({'k': k, 't': time.time(), 'q': s['q'], 'g': s['g'], 'cmd_1s': [round(float(v), 4) for v in ch[29]],
                                      'horizon': H, 'cmd_end': [round(float(v), 4) for v in ch[H - 1]]}) + '\n'); log.flush()
                cmd = ch[:H]
                wps = []
                # 10 스텝 (0.33 s) 마다 경유점. 한 궤적 안에서는 데몬이 매끄럽게 이어 감. 데몬 웨이포인트 한도 60 (traj_max_waypoints) 을 넘지 않게
                # H > 500 이면 간격을 늘려 최대 50 개로 (H 600 → 12 스텝 간격)
                step = 10 if H <= 500 else int(np.ceil(H / 50.0))
                idx = list(range(step - 1, H, step))
                if not idx or idx[-1] != H - 1:
                    idx.append(H - 1)
                # 도착 대기: 보낸 길이 / 속도 (데몬이 속도 a.speed 에서 늘림) 의 1.6 배 + 10 s, 최소 25 s. 데몬 상한은 traj_timeout_max_s 120 s
                reach_t = max(25.0, 10.0 + 1.6 * (H / 30.0) / max(a.speed, 0.1))
                # 11/25 실물 (horizon 420): 그리퍼 명령을 마지막 웨이포인트에만 붙였더니 접시 위에서 안 닫고 쭉 들어 올린 뒤 끝에서 닫았다.
                # 모델이 닫으려는 스텝 (지금 그리퍼보다 0.15 넘게 내려간 첫 스텝) 의 웨이포인트에 닫기를 붙인다 → 데몬이 거기서 팔을 세우고 닫은 뒤 이어 간다.
                grasp_idx = None
                mid_closed = False
                if H > 30 and not gripped and not a.stop_at_grasp and s['g'] > 0.45:
                    cl = np.where(cmd[:, 5] < s['g'] - 0.15)[0]
                    if len(cl):
                        grasp_idx = int(cl[0])
                        idx = sorted(set(idx) | {grasp_idx})
                for i in idx:
                    w = {'q': [round(v, 4) for v in clamp(cmd[i])]}   # 시간은 데몬이 속도·가속 한계에 맞춰 정함 (11/19: 0.333 고정이면 들어 올릴 때 joint2 1.44 > 1.2 로 거부)
                    if i == grasp_idx:
                        mid_closed = True
                        if a.dz > 0:
                            # 11/26: 컵을 3번 빈손으로 닫았다 (보정으로 구도를 맞춘 뒤에도). 11/19 에도 '자리는 맞았는데 살짝 위에서 쥐어 빗나감' 이라 쥐기 직전에 손끝을 dz 만큼
                            # 수직으로 내린 뒤 닫았다. 중간 닫기로 바꾸면서 그 경로를 건너뛰었으니 여기서도 한다: 모델의 닫는 자세 → (같은 자리에서) dz 내림 → 거기서 닫기
                            qg = clamp(cmd[i]); xg, yg, zg = omx_ik.fk(qg)
                            try:
                                ql = clamp(omx_ik.ik_q5(xg, yg, zg - a.dz, qg[4], qg[1] + qg[2] + qg[3]))
                                wps.append(w)                                                 # 모델의 닫는 자세 (그리퍼는 아직 안 닫음)
                                w = {'q': [round(v, 4) for v in ql], 't': 1.0}                # 거기서 수직으로 dz 내려간 자세
                                print('   닫기 전에 %.1f cm 내림 (손끝 높이 %.3f → %.3f m)' % (a.dz * 100, zg, zg - a.dz), flush=True)
                            except ValueError as e:
                                print('   내리기 자세를 못 만듦 (%s) → 그 자리에서 닫음' % e, flush=True)
                        w['g'] = -0.14; w['tag'] = 'act_grasp'
                    wps.append(w)
                if mid_closed:
                    gripped = True; lowered_done_close = True
                    log.write(json.dumps({'k': 'grasp', 'step': grasp_idx, 'q': [round(float(v), 4) for v in clamp(cmd[grasp_idx])]}) + '\n'); log.flush()   # 12/03: 놓기 (IK) 가 모델을 다시 돌리지 않고 쓴다
                    print('   모델이 스텝 %d (%.1f s) 에서 닫으려 함 → 그 웨이포인트에서 그리퍼 닫기 (끝 %.1f s 뒤까지 이어 감)' % (grasp_idx, grasp_idx / 30.0, H / 30.0), flush=True)
                g_end = float(cmd[H - 1][5])
                print('%d: 지금 %s g %.2f → %.1f s 뒤 %s g %.2f%s' % (k, np.round(s['q'], 2).tolist(), s['g'], H / 30.0, np.round(cmd[H - 1][:5], 2).tolist(), g_end,
                                                                  '  (12번 자름 %.2f)' % cmd[H - 1][1] if cmd[H - 1][1] < J2_MIN else ''), flush=True)
                if a.dry:
                    break
                # 그리퍼는 열기/닫기 두 가지로 (11/19 실물: 정책 닫기 명령이 0.53 → 0.11 → 0.35~0.40 으로 덜 닫혀 컵을 못 쥠.
                # 11/13 녹화에서 컵이 손가락을 막아 명령도 0.4 근처로 남은 것을 배운 것으로 본다). 한 번 닫기 시작하면 끝까지 닫고 유지
                if a.stop_at_grasp and g_end < s['g'] - 0.15 and not gripped:
                    # 쥐기 직전 멈춤 (11/19 리드: 그 자세에서 손으로 고쳐 보정을 구한다): 이 묶음의 팔 움직임만 하고 그리퍼는 닫지 않는다 →
                    # 멈춤 두 번 = 데몬이 접지 않고 그 자리 유지 (traj_fold_pause_s 안의 두 번째 stop)
                    rid = 'act_pre_grasp_%s' % RUN
                    await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': wps, 'speed_scale': a.speed, 'end': 'hold', 'hold_s': 10, 'chain': True,
                                                 'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': a.obj})
                    await br.wait_reach(rid, wps[-1]['q'], reach_t)
                    for _ in range(2):
                        await br.send({'op': 'publish', 'topic': '/ts/arm/stop', 'msg': {}}); await asyncio.sleep(0.15)
                    await asyncio.sleep(1.0)
                    q = br.status['q']; x, y, z = omx_ik.fk(q)
                    print('쥐기 직전에서 멈춤 (그 자리 유지): q %s, 손끝 (%.3f, %.3f) 높이 %.3f m' % ([round(v, 4) for v in q], x, y, z + 0.145), flush=True)
                    return
                if gripped:
                    g_end = -0.14
                if not mid_closed and (abs(g_end - s['g']) > 0.05 or (gripped and s['g'] > 0.0 and not lowered_done_close)):
                    closing = g_end < s['g'] - 0.15
                    if closing and a.dz > 0 and s['g'] > 0.45 and not lowered:   # 그리퍼가 아직 열려 있을 때 한 번만 (11/19: 닫기 명령이 세 번 연달아 와서 4.5 cm 내려감)
                        lowered = True
                        # 쥐기 직전: 손끝을 그 자리에서 dz 만큼 수직으로 내린 뒤 닫는다 (11/19 실물: 자리는 맞았는데 살짝 위에서 쥐어 빗나감 —
                        # 11/13 녹화와 식기함 판·컵 높이 차이 또는 처짐). 손끝 수평 위치·숙임·손목은 정책 그대로
                        qe = wps[-1]['q']; x, y, z = omx_ik.fk(qe)
                        try:
                            ql = clamp(omx_ik.ik_q5(x, y, z - a.dz, qe[4], qe[1] + qe[2] + qe[3]))
                            wps.append({'q': [round(v, 4) for v in ql], 't': 1.0, 'tag': 'act_lower'})
                            print('   쥐기 전에 %.1f cm 내림' % (a.dz * 100), flush=True)
                        except ValueError as e:
                            print('   내리기 자세를 못 만듦 (%s) → 그대로 쥠' % e, flush=True)
                    if closing and (a.fix_j1 or a.fix_q5) and not fixed:
                        # 리드가 손으로 고친 쥐기 보정 (11/19 실물 첫 번째 컵: joint1 −0.086, 손목 굴림 −0.425 rad, 높이는 그대로)
                        fixed = True
                        qf = list(wps[-1]['q']); qf[0] += a.fix_j1; qf[4] += a.fix_q5
                        wps.append({'q': [round(v, 4) for v in clamp(qf)], 't': 1.0, 'tag': 'act_fix'})
                        print('   쥐기 보정: joint1 %+.3f, 손목 %+.3f rad' % (a.fix_j1, a.fix_q5), flush=True)
                    if closing:
                        gripped = True; g_end = -0.14; lowered_done_close = True
                    wps[-1]['g'] = round(min(max(g_end, -0.14), 0.70), 3)
                rid = 'act_c%d_%s' % (k, RUN)
                # 12/02 사용자 지시: 손목 joint4 는 실물이 자세에 따라 0.18~0.21 rad 덜 가서 (속도와 무관, 느린 궤적도 같음) 허용치 0.2 를 살짝 넘으면 시간 초과로 중단됐다.
                # 'settled' = 팔이 멈췄고 (관절 속도 0.03 rad/s 아래) 오차가 tol × 3 안이면 도착 (데몬 기능, 문서 arm_daemon.md 9-21). --arrive tol 로 예전 판정.
                await br.pub('/ts/arm/traj', {'id': rid, 'waypoints': wps, 'speed_scale': a.speed, 'end': 'hold', 'hold_s': 10, 'chain': True,
                                             'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': a.obj, 'arrive': _opt(a, 'arrive', 'settled')})
                await br.wait_reach(rid, wps[-1]['q'], reach_t)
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
    p.add_argument('--cycles', type=int, default=8); p.add_argument('--speed', type=float, default=1.0); p.add_argument('--dry', action='store_true')   # 기본 1.0 = 데몬 상한 (11/27 전 0.5). 1.0 을 넘으면 데몬이 거부
    p.add_argument('--horizon', type=int, default=30, help='한 사이클에 팔로 보낼 모델 예측 스텝 수 (30 = 1 s, 최대 100 = 3.3 s). 늘리면 멈춤 횟수는 줄지만 그 동안 새 사진으로 고치지 못함')
    p.add_argument('--model-dir', default=None, help='모델 폴더 (이 아래 <물건>/pretrained_model). 환경 변수 ACT_MODELS 도 됨')
    p.add_argument('--no-start', action='store_true', help='고정 시작 자세로 가지 않고 지금 자세에서 바로 시작 (접근 도착 자세). 접힌 자세면 거부')
    p.add_argument('--wait-approach', action='store_true', help='접근 도착 (chain_open) 을 기다렸다가 바로 시작. --no-start 를 겸함')
    p.add_argument('--wait-timeout', type=int, default=90, help='--wait-approach 가 기다리는 최대 초')
    p.add_argument('--refine', action='store_true', help='--wait-approach 와 함께: 접근 도착 직후 컵을 시범 시작 구도로 맞춘 뒤 모델 시작 (cup_refine.py). 못 맞추면 시작 안 함')
    p.add_argument('--go-anyway', action='store_true', help='--refine 와 함께 (젓가락·숟가락·컵만): 보정 이동을 2번 다 하고 허용치 밖이어도 모델을 시작한다. 막대를 못 재거나 이동이 거부되면 그래도 중단')
    p.add_argument('--arrive', choices=['settled', 'tol'], default='settled', help='모델 이동의 도착 판정 (12/02): settled = 멈췄고 오차가 tol×3 안이면 도착 (기본), tol = 예전 (tol 안이어야)')
    p.add_argument('--down-after-refine', type=float, default=0.0, help='--refine 가 끝나면 바로 손끝만 수직으로 이만큼 m 내린 뒤 모델을 시작한다 (12/02 컵: 0.005)')
    p.add_argument('--refine-only', action='store_true', help='--wait-approach 와 함께: 보정까지만 하고 모델은 실행하지 않음 (보정 시험)')
    p.add_argument('--no-align', action='store_true', help='보정에서 손목 정렬 (손가락 방향 q1-q5 = 1.58, 시범값) 을 끈다 (정렬 없음과 비교할 때)')
    a = p.parse_args()
    try:
        asyncio.run(main(a))
    except KeyboardInterrupt:
        pass

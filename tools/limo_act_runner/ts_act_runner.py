#!/usr/bin/env python3
"""LIMO 안에서 컵·접시·젓가락을 ACT(모방학습)로 집는 실행기 (11/30, 리드 결정). physical_ai_server 컨테이너의 /workspace/ts_act_venv 로 켠다.

정후의 act_try.py·cup_refine.py (컨테이너 /root/ts_vision/scripts) 는 고치지 않고 불러다 쓴다. 바꾸는 것은 실행 중에만:
  모델 올리기·예측을 CPU 로 (GPU 는 손목 노드와 같이 쓰면 메모리 부족), 모델은 한 번 올려 둔다.
흐름: act_try 가 '접근 도착 대기' → 여기서 손목 노드에 접근 요청 → (컵) 위치 보정 → ACT 한 번 (420 스텝, 중간에 그리퍼 닫기)
      → 쥠 판정 → 쥐었으면 수직으로 들어 운반 자세, 빈손이면 열고 접기.
BT 다리(ts_arm_bt_bridge)는 HTTP(127.0.0.1)로 부른다: POST /pick {id, obj, object_id} · GET /job?id= · POST /stop · GET /health.
/ts/arm/stop 이 오면 (앱 멈춤 포함) 그 뒤로는 팔에 아무 궤적도 보내지 않는다.
"""
import argparse, asyncio, io, json, os, sys, threading, time, contextlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

SCRIPTS = os.environ.get('ACT_SCRIPTS', '/root/ts_vision/scripts')
os.environ.setdefault('LIMO_CAL_DIR', '/root/ts_vision/config/visual_teach')
os.environ.setdefault('ACT_WS', 'ws://100.74.196.60:9092')
sys.path.insert(0, SCRIPTS)
import torch, websockets
import act_try, omx_ik, visual_req

PORT = int(os.environ.get('ACT_PORT', '8765'))
THREADS = int(os.environ.get('ACT_THREADS', '3'))
ROOT = '/workspace/ts_act_models'
# 물건별 값 = 정후 실물 시험 (tools/limo_trial, docs/status/2026-11-28): horizon 420, 속도 1.0, dz 0, 컵만 보정, 접시 h0 0.07
OBJ = {'cup': {'models': ROOT + '/act_cup_full_chunk600_model_1126/models', 'refine': True, 'held_min': 0.30},
       'plate': {'models': ROOT + '/act_plate_chunk600_1125/models', 'refine': False, 'held_min': None},   # 접시는 빈손과 그리퍼 값이 비슷 → 판단 못 함
       # 11/28 정후 모델 (README: 실물 실행 전, 420 스텝까지만 = 498 스텝의 예측 점프 앞). 접근 h0 0.10 + stick_refine, 쥠은 그리퍼 값으로 판단 못 함
       'chopsticks': {'models': ROOT + '/act_chopsticks_floor_chunk600_model_1128/models', 'refine': True, 'held_min': None, 'h0': 0.10}}
HORIZON, SPEED, APPROACH_SPEED = 420, 1.0, 0.6
CACHE, JOBS = {}, {}
CUR = {'job': None, 'stop': False}
# 12/04: 모델 시작 자세 검사. 접근이 끝난 자세의 손끝 (base_link, m) 이 잘 되던 시작 자리에서 많이 벗어나면 모델을 돌리지 않고 need_move 로 돌려준다.
# 접시 기준 = 12/03 성공 3번 평균 (손끝 x -0.007, y 0.271). 12/04 실패는 x -0.125 (12 cm 뒤), y 0.313 → 모델이 일찍 닫아 빈손.
# 컵·젓가락은 모델 전에 구도 보정 (cup_refine·stick_refine) 이 있고 기록이 없어 검사하지 않는다. 끄기: ACT_START_CHECK=0
START_REF = {'plate': {'x': -0.007, 'y': 0.271, 'tol_x': float(os.environ.get('ACT_START_TOL_X', 0.06)), 'tol_y': float(os.environ.get('ACT_START_TOL_Y', 0.05))}}
CAM_HELD_OBJS = ('plate',)   # 12/04: 쥐고 든 뒤 손목 노드 held_check (카메라) 로 쥠 확인할 물건. 끄기: ACT_CAM_HELD=0


def start_check(obj, q):
    """모델 시작 자세 q 가 기준 안이면 None, 밖이면 need_move dict (브리지가 ERR_UNREACHABLE + target_map 으로 BT 에 알림)."""
    ref = START_REF.get(obj)
    if ref is None or not q or os.environ.get('ACT_START_CHECK', '1') == '0':
        return None
    x, y, _ = omx_ik.fk(list(q)[:5])
    dx, dy = x - ref['x'], y - ref['y']
    if abs(dx) <= ref['tol_x'] and abs(dy) <= ref['tol_y']:
        return None
    return {'target_base_xy': [round(x, 3), round(y, 3)], 'along_x_m': round(dx, 3), 'closer_m': round(dy, 3), 'start_q': [round(v, 3) for v in list(q)[:5]],
            'note': '모델 시작 자세의 손끝이 학습 때 자리에서 앞뒤 %+.0f cm, 옆 %+.0f cm 벗어남 (허용 %.0f / %.0f cm). along_x_m 만큼 LIMO 가 앞(+)/뒤(-)로 가면 맞음' % (
                dx * 100, dy * 100, ref['tol_x'] * 100, ref['tol_y'] * 100)}
LAST = {}                       # 12/03: 마지막 집기 성공 {물건: {'qg': 닫는 웨이포인트, 'run_dir', 'time'}} — IK 놓기 (/place) 가 쓴다
IK_CFG = '/workspace/ts_act/ik_place.json'     # 없으면 예전 동작. {"keep_pose": true} = 쥔 뒤 운반 자세로 안 들고 모델 끝 자세 그대로, {"speed": 1.4} = 놓기 속도
RUN_ROOT = os.path.expanduser('~/lerobot_runs/act_real')


def ik_cfg():
    try:
        return json.load(open(IK_CFG))
    except (OSError, ValueError):
        return {}


def find_grasp(obj, since=0.0):
    """act_try 가 로그 (log.jsonl) 에 적은 'grasp' 줄 (닫는 웨이포인트) 을 가장 최근 실행 폴더에서 찾는다 (since 이후 것만)."""
    import glob
    for d in sorted(glob.glob(os.path.join(RUN_ROOT, '*_%s' % obj)), key=os.path.getmtime, reverse=True)[:3]:
        if os.path.getmtime(d) < since:
            continue
        try:
            rows = [json.loads(l) for l in open(os.path.join(d, 'log.jsonl')) if l.strip()]
        except (OSError, ValueError):
            continue
        gr = [r for r in rows if r.get('k') == 'grasp']
        if gr:
            return {'qg': gr[-1]['q'], 'run_dir': d, 'time': time.time()}
    return None


KEEP_WHITE_MIN = float(os.environ.get('ACT_KEEP_WHITE_MIN', 1.0))   # 12/12 리드: 쥔 자세 끝 사진 오른쪽 절반 흰 부분 % 가 이보다 작으면 빈손
# 근거 (12/12 끝 사진): 쥠 19.4 %·2.1 %, 빈손 0.1 %, 그리퍼 열림 (식기함 위 접시 보임) 66~68 %. 끄기: ACT_KEEP_CAM=0


def keep_pose_white(obj):
    """쥔 자세 (keep_pose) 끝 사진 (act_try 가 실행 폴더에 남긴 end.jpg) 의 오른쪽 절반 흰 부분 %. (%, 사진 경로) 또는 None.
    쥔 접시는 손목 카메라 오른쪽에 흰 가장자리로 보인다 (접시 인식 모델은 이 각도의 접시를 못 알아봄)."""
    import glob
    import cv2
    d = (LAST.get(obj) or {}).get('run_dir')
    if not d:
        ds = sorted(glob.glob(os.path.join(RUN_ROOT, '*_%s' % obj)), key=os.path.getmtime, reverse=True)
        d = ds[0] if ds else None
    f = os.path.join(d, 'end.jpg') if d else None
    im = cv2.imread(f) if f and os.path.exists(f) else None
    if im is None:
        return None
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    white = (hsv[:, :, 1] < 40) & (hsv[:, :, 2] > 150)
    return float(white[:, im.shape[1] // 2:].mean() * 100), f


def record_grasp(obj, since):
    g = find_grasp(obj, since - 5)
    if g:
        LAST[obj] = g
        print('[runner] 쥔 자세 기록 (%s): %s' % (obj, g['run_dir']), flush=True)
    else:
        print('[runner] 쥔 자세 기록을 못 찾음 (%s): 컵·젓가락 IK 놓기는 못 한다 (act_try 가 오래된 판?)' % obj, flush=True)


def load_cpu(obj, models=None):
    if obj not in CACHE:
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors
        path = os.path.join(OBJ[obj]['models'], obj, 'pretrained_model')
        t = time.time()
        pol = ACTPolicy.from_pretrained(path).to('cpu').eval()
        pre, post = make_pre_post_processors(pol.config, pretrained_path=path, preprocessor_overrides={'device_processor': {'device': 'cpu'}})
        CACHE[obj] = (pol, pre, post)
        print('[runner] %s 모델 올림 %.1f s' % (obj, time.time() - t), flush=True)
    return CACHE[obj]


def predict_cpu(pol, pre, post, img_bgr, state):
    import cv2
    t = time.time()
    im = torch.from_numpy(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float() / 255.0
    b = {act_try.image_key(pol): im[None], 'observation.state': torch.tensor([state], dtype=torch.float32), 'task': ['']}
    with torch.no_grad():
        ch = post(pol.predict_action_chunk(pre(b)))
    ch = ch[0] if ch.ndim == 3 else ch
    CUR['pred_state'] = list(state)
    print('[runner] 예측 %.1f s' % (time.time() - t), flush=True)
    return ch.numpy()


act_try.load = load_cpu
act_try.predict = predict_cpu
_orig_pub = act_try.Bridge.pub


async def guarded_pub(self, topic, data):
    """팔에 가는 궤적을 마지막으로 거른다: 멈춤이 왔으면 안 보냄. 예측하는 동안 팔이 움직였으면 (hold 가 끝나 접힘) 모델 궤적을 안 보냄."""
    if topic == '/ts/arm/traj':
        if CUR['stop']:
            raise RuntimeError('멈춤이 와서 궤적을 안 보냄')
        if str(data.get('id', '')).startswith('act_c'):
            s0, q = CUR.get('pred_state'), (self.status or {}).get('q')
            if not s0 or not q or max(abs(a - b) for a, b in zip(s0, q)) > 0.15:
                raise RuntimeError('예측하는 동안 팔이 움직임 (대기 시간 끝) → 모델 궤적을 안 보냄')
            if not CUR.get('start_ok'):
                nm = start_check(CUR.get('obj'), s0)
                if nm is not None:
                    CUR['start_bad'] = nm
                    print('[runner] 시작 자세 검사: 범위 밖 → 모델을 안 돌림 (%s)' % nm['note'], flush=True)
                    raise RuntimeError('시작 자세가 학습 범위 밖: %s' % nm['note'])
                CUR['start_ok'] = True
            if any(w.get('g', 1.0) < 0.1 for w in data['waypoints']):
                CUR['close_rid'] = data['id']
    await _orig_pub(self, topic, data)

act_try.Bridge.pub = guarded_pub


async def send_wait(br, tr, timeout):
    """궤적 하나를 보내고 데몬 결과를 기다린다."""
    await br.pub('/ts/arm/traj', tr)
    t0 = time.time()
    while time.time() - t0 < timeout:
        if CUR['stop']:
            raise RuntimeError('멈춤')
        r = br.results.get(tr['id'])
        if r is not None:
            if not r.get('ok'):
                raise RuntimeError('데몬이 %s 를 못 함: %s' % (tr['id'], r.get('why')))
            return r
        s = br.status or {}
        last = tr['waypoints'][-1].get('q')
        if last and s.get('ros_run_id') == tr['id'] and s.get('q') and max(abs(a - b) for a, b in zip(s['q'], last)) < 0.12:
            return {'ok': True}
        await asyncio.sleep(0.05)
    raise RuntimeError('%s 시간 초과' % tr['id'])


async def watch_stop(ws):
    async for raw in ws:
        m = json.loads(raw)
        if m.get('op') == 'publish' and m.get('topic') == '/ts/arm/stop':
            CUR['stop'] = True
            print('[runner] /ts/arm/stop 받음', flush=True)


async def vision_wait(br, rid, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if CUR['stop']:
            raise RuntimeError('멈춤')
        if rid in br.vision:
            return br.vision.pop(rid)
        await asyncio.sleep(0.05)
    raise RuntimeError('손목 노드 접근 결과가 안 옴')


async def pick(job):
    obj, cfg, rid = job['obj'], OBJ[job['obj']], job['id']
    out = {'ok': False, 'held': False, 'closed': False, 'path': 'act'}
    t_job = time.time()
    CUR.update(obj=obj, start_ok=False, start_bad=None)
    args = argparse.Namespace(obj=obj, model_dir=cfg['models'], wait_approach=True, wait_timeout=60, refine=cfg['refine'], refine_only=False,
                              no_align=False, no_start=False, dry=False, cycles=1, horizon=HORIZON, speed=SPEED, dz=0.0, fix_j1=0.0, fix_q5=0.0,
                              stop_at_grasp=False)
    load_cpu(obj)
    act_try.RUN = '%s%d' % (time.strftime('%H%M%S'), int(time.time() * 10) % 10)   # act_try 는 불러올 때 한 번만 만듦 → 집기마다 새 id (같은 id 면 데몬의 옛 결과를 읽음)
    async with websockets.connect(os.environ['ACT_WS'], max_size=8 * 1024 * 1024) as ws, websockets.connect(os.environ['ACT_WS']) as ws2:
        br = act_try.Bridge(ws); await br.setup()
        t0 = time.time()
        while br.status is None and time.time() - t0 < 6:
            await asyncio.sleep(0.1)
        if br.status is None:      # 11/30 실물: 9092 가 아무것도 안 보내는데 접근만 보내 팔이 헛되이 다녀옴 → 보내기 전에 실패
            out['why'] = '팔 상태가 안 옴 (rosbridge 9092 확인, rb9092.sh 재시작) → 접근을 안 보냄'
            return out
        await ws2.send(json.dumps({'op': 'subscribe', 'topic': '/ts/arm/stop', 'type': 'std_msgs/Empty'}))
        stopper = asyncio.ensure_future(watch_stop(ws2))
        act = asyncio.ensure_future(act_try.main(args))
        try:
            await asyncio.sleep(1.5)                       # act_try 가 연결하고 '접근 대기' 에 들어갈 시간
            ap = {'hold_s': 10, 'speed': APPROACH_SPEED, 'only_target': False}    # only_target 끔 = 정후 시험과 같은 값
            if 'h0' in cfg:
                ap['h0'] = cfg['h0']
            if job.get('object_id'):
                vid = 'actapproach_%s' % rid
                req = dict(ap, cmd='approach', object_id=job['object_id'], id=vid)
            else:
                vid = rid
                req = {'cmd': 'scan', 'id': vid, 'hold_s': 8, 'speed': APPROACH_SPEED, 'approach': dict(ap, kind=obj, rule='leftmost')}
            await br.pub('/ts/arm/vision_req', req)
            v = await vision_wait(br, vid, 90)
            a = v if job.get('object_id') else (v.get('approach') or {'ok': False, 'why': v.get('why')})
            if not a.get('ok'):
                out.update(why='접근 실패: %s' % a.get('why'), need_move=a.get('need_move'))
                return out
            await asyncio.wait_for(act, 150)
            close_rid = CUR.get('close_rid')
            if not close_rid:
                out['why'] = 'ACT 가 쥐기까지 못 감 (실행기 로그 확인)'
                return out
            r = br.results.get(close_rid)
            if r is not None and not r.get('ok'):
                out.update(closed=True, held=None, why='ACT 궤적 실패: %s' % r.get('why'))
                return out
            out['closed'] = True
            await asyncio.sleep(0.6)
            s = br.status or {}
            g, q = s.get('g'), list(s.get('q') or [])[:5]
            held = None if cfg['held_min'] is None or g is None else bool(g > cfg['held_min'])
            out.update(grip_pos=g, grasp_q=q, held=held)
            print('[runner] 쥠 판정: g %s held %s' % (g, held), flush=True)
            if held is False:                              # 빈손: 열고 위로, 접기
                up = visual_req.above_grasp(q, 0.10)
                await send_wait(br, {'id': rid + '_empty', 'waypoints': [{'g': 0.60, 'grip_t': 0.8}, {'q': up, 't': 3.0}], 'speed_scale': 0.5,
                                     'end': 'fold', 'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': obj}, 60)
                out['why'] = '빈손 (그리퍼 %.2f)' % g
                return out
            record_grasp(obj, t_job)                       # 12/03: IK 놓기가 쓸 쥔 자세
            if os.environ.get('ACT_KEEP_POSE') == '1' or ik_cfg().get('keep_pose'):   # 12/03 사용자: 운반 자세로 안 들고 모델이 끝난 그 자세 그대로 (주행 시험)
                print('[runner] keep_pose: 운반 자세로 안 들고 모델 끝 자세 그대로 (q %s)' % [round(v, 2) for v in q], flush=True)
                if held is None and obj in CAM_HELD_OBJS and os.environ.get('ACT_KEEP_CAM', '1') != '0':
                    # 12/12 리드: keep_pose 면 운반 자세 카메라 확인을 건너뛰어 빈손도 성공으로 보냈다 (21:55 실물) → 쥔 자세 끝 사진으로 확인
                    try:
                        wr = keep_pose_white(obj)
                    except Exception as e:      # noqa: BLE001
                        wr = None
                        print('[runner] 쥔 자세 사진 확인 실패: %r' % e, flush=True)
                    if wr is not None:
                        out['cam_white'] = {'right_pct': round(wr[0], 1), 'min_pct': KEEP_WHITE_MIN, 'photo': wr[1]}
                        print('[runner] 쥔 자세 손목 사진: 오른쪽 흰 부분 %.1f %% (기준 %.1f %%) → %s' % (
                            wr[0], KEEP_WHITE_MIN, '쥠' if wr[0] >= KEEP_WHITE_MIN else '빈손'), flush=True)
                        if wr[0] < KEEP_WHITE_MIN:
                            LAST.pop(obj, None)
                            await send_wait(br, {'id': rid + '_empty', 'waypoints': [{'g': 0.60, 'grip_t': 0.8}], 'speed_scale': 0.5, 'end': 'fold',
                                                 'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': obj}, 60)
                            out.update(held=False, why='빈손 (쥔 자세 손목 사진 흰 부분 %.1f %% < %.1f %%)' % (wr[0], KEEP_WHITE_MIN))
                            return out
                        out['held'] = True
                out.update(ok=True, why='', kept_pose=q)
                return out
            hi = visual_req.high_above(q)                  # 그 자리에서 곧게 높이 → 운반 자세 (손목 노드 놓기가 시작하는 자세)
            wps = visual_req.subdivide([{'q': q}, {'q': hi}, {'q': list(visual_req.CARRY_PATH[-1])}], 0.9)[1:]
            await send_wait(br, {'id': rid + '_carry', 'waypoints': wps, 'speed_scale': 0.5, 'end': 'hold', 'hold_s': 10, 'body_margin': 0.0,
                                 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': obj, 'timeout_s': 90}, 100)
            if held is None and obj in CAM_HELD_OBJS and os.environ.get('ACT_CAM_HELD', '1') != '0':
                # 12/04: 접시는 그리퍼 값으로 쥠을 몰라 빈손도 성공으로 보냈다 → 운반 자세에서 손목 사진으로 확인 (11/26 손목 노드 held_by_camera, 쥐면 화면 34~51 %, 기준 12 %)
                hid = rid + '_held'
                await br.pub('/ts/arm/vision_req', {'cmd': 'held_check', 'object': obj, 'id': hid})
                try:
                    hc = await vision_wait(br, hid, 20)
                except RuntimeError as e:
                    hc = {'held': None, 'why': str(e)}
                out['cam_held'] = {k: hc.get(k) for k in ('held', 'area', 'min_area', 'photo', 'why')}
                print('[runner] 카메라 쥠 확인: %s' % out['cam_held'], flush=True)
                if hc.get('held') is False:
                    LAST.pop(obj, None)
                    await send_wait(br, {'id': rid + '_empty', 'waypoints': [{'g': 0.60, 'grip_t': 0.8}], 'speed_scale': 0.5, 'end': 'fold', 'body_margin': 0.0,
                                         'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'object': obj}, 60)
                    out.update(held=False, why='빈손 (손목 카메라: %s 이 안 보임, 화면 %.0f %% < %.0f %%)' % (obj, 100 * (hc.get('area') or 0), 100 * (hc.get('min_area') or 0)))
                    return out
                if hc.get('held') is True:
                    out['held'] = True
            out.update(ok=True, why='')
            return out
        except (RuntimeError, ValueError, asyncio.TimeoutError) as e:
            out['why'] = str(e) or type(e).__name__
            if CUR.get('start_bad') and not CUR.get('close_rid'):
                out.update(need_move=CUR['start_bad'], held=False, closed=False)   # 그리퍼를 닫지 않았음 → 빈손, 다시 서기
                return out
            if CUR.get('close_rid'):
                out.update(closed=True, held=None)
            return out
        finally:
            for t in (act, stopper):
                if not t.done():
                    t.cancel()
            with contextlib.suppress(BaseException):
                await act


async def place(job):
    """12/03: IK 놓기. job = {id, obj, x, y (base_link m), z_top?, yaw?, obstacles?}. 쥔 채 서 있는 팔을 지금 관절에서 시작해 놓을 자리 위 호 → 내림 → 열기 → 올림 → 접기.
    결과 {ok, released, why, unreachable?, not_holding?, grip_after, info}. 못 만들면 (안 닿음·기록 없음) 팔은 안 움직인다."""
    obj = job['obj']
    out = {'ok': False, 'released': False, 'path': 'ik'}
    import ik_place_api as IKP
    async with websockets.connect(os.environ['ACT_WS'], max_size=8 * 1024 * 1024) as ws, websockets.connect(os.environ['ACT_WS']) as ws2:
        br = act_try.Bridge(ws); await br.setup()
        t0 = time.time()
        while br.status is None and time.time() - t0 < 6:
            await asyncio.sleep(0.1)
        if br.status is None:
            out['why'] = '팔 상태가 안 옴 (rosbridge 9092 확인)'
            return out
        await ws2.send(json.dumps({'op': 'subscribe', 'topic': '/ts/arm/stop', 'type': 'std_msgs/Empty'}))
        stopper = asyncio.ensure_future(watch_stop(ws2))
        try:
            t1 = time.time()                                # 집기 뒤 데몬의 hold 대기 (busy) 가 풀릴 때까지
            while (br.status or {}).get('busy') and time.time() - t1 < 40:
                if CUR['stop']:
                    raise RuntimeError('멈춤')
                await asyncio.sleep(0.2)
            s = br.status or {}
            al = s.get('alarm') if isinstance(s.get('alarm'), dict) else {}
            if al.get('state') not in (None, 'ok', 'warn', 'unknown') or s.get('enabled') is False or s.get('busy'):
                out['why'] = '팔이 놓을 수 있는 상태가 아님 (경보 %s, 꺼짐 %s, busy %s)' % (al.get('state'), s.get('enabled') is False, s.get('busy'))
                return out
            q_now, g0 = list(s['q'])[:5], float(s['g'])
            if g0 > 0.56:
                out.update(why='그리퍼가 열려 있음 (g %.2f): 쥐고 있지 않음' % g0, not_holding=True)
                return out
            L = LAST.get(obj) if time.time() - (LAST.get(obj) or {}).get('time', 0) < 1800 else None
            if L is None and obj != 'plate':
                L = find_grasp(obj, time.time() - 1800)
            try:
                req, info = IKP.build(obj, (L or {}).get('qg'), q_now, float(job['x']), float(job['y']), float(job.get('z_top') or 0.162),
                                      float(ik_cfg().get('speed', 1.4)), job.get('obstacles'))
            except ValueError as e:
                unreach = ('out of reach' in str(e) or 'joint limit' in str(e) or '닿지 않음' in str(e) or '안 닿음' in str(e))
                out.update(why=('안 닿음: ' if unreach else '못 놓음 (계산): ') + str(e), unreachable=unreach)
                return out
            req['id'] = 'ikplace_%s' % job['id']
            print('[runner] IK 놓기 %s → (%.3f, %.3f) %d 점, 지금 q %s' % (obj, float(job['x']), float(job['y']), len(req['waypoints']), [round(v, 2) for v in q_now]), flush=True)
            await br.pub('/ts/arm/traj', req)
            t0, gmax = time.time(), g0
            while time.time() - t0 < 170:
                if CUR['stop']:
                    raise RuntimeError('멈춤')
                s = br.status or {}
                gmax = max(gmax, float(s.get('g') if s.get('g') is not None else -1))
                r = br.results.get(req['id'])
                if r is not None:
                    out.update(released=gmax > 0.5, grip_after=s.get('g'))
                    if r.get('ok'):
                        out.update(ok=True, why='', info={k: info.get(k) for k in ('place_xy', 'tip_xy', 'place_deg', 'arc_peak', 'peak_used', 'dip') if k in info})
                    else:
                        out['why'] = '데몬: %s' % r.get('why')
                    return out
                await asyncio.sleep(0.1)
            out.update(why='놓기 시간 초과 170 s', released=gmax > 0.5)
            return out
        except RuntimeError as e:
            out['why'] = str(e)
            return out
        finally:
            stopper.cancel()


def run_job(job):
    try:
        job['result'] = asyncio.run(place(job) if job.get('kind') == 'place' else pick(job))
    except BaseException as e:                             # 어떤 실패든 다리에 결과를 돌려준다
        job['result'] = {'ok': False, 'held': None if CUR.get('close_rid') else False, 'closed': bool(CUR.get('close_rid')),
                         'why': '실행기 오류: %r' % e, 'path': 'act'}
    job['state'] = 'done'
    CUR['job'] = None
    print('[runner] 결과 %s' % json.dumps(job['result'], ensure_ascii=False), flush=True)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def reply(self, d, code=200):
        b = json.dumps(d, ensure_ascii=False).encode()
        self.send_response(code); self.send_header('Content-Type', 'application/json'); self.end_headers(); self.wfile.write(b)

    def do_GET(self):
        if self.path == '/health':
            return self.reply({'ok': True, 'loaded': sorted(CACHE), 'busy': CUR['job'], 'ik_place': True, 'last_grasp': sorted(LAST), 'ik_cfg': ik_cfg()})
        if self.path.startswith('/job?id='):
            j = JOBS.get(self.path.split('=', 1)[1])
            return self.reply({'state': j['state'], 'result': j.get('result')} if j else {'state': 'unknown'})
        self.reply({}, 404)

    def do_POST(self):
        d = json.loads(self.rfile.read(int(self.headers.get('Content-Length') or 0)) or b'{}')
        if self.path == '/stop':
            CUR['stop'] = True
            return self.reply({'ok': True})
        if self.path == '/pick':
            if CUR['job'] or d.get('obj') not in OBJ:
                return self.reply({'ok': False, 'why': '실행 중이거나 모르는 물체'}, 409)
            CUR.update(job=d['id'], stop=False, close_rid=None, pred_state=None)
            JOBS[d['id']] = job = dict(d, state='running')
            threading.Thread(target=run_job, args=(job,), daemon=True).start()
            return self.reply({'ok': True})
        if self.path == '/place':
            if CUR['job'] or d.get('obj') not in OBJ or d.get('x') is None or d.get('y') is None:
                return self.reply({'ok': False, 'why': '실행 중이거나 모르는 물체·좌표 없음'}, 409)
            CUR.update(job=d['id'], stop=False, close_rid=None, pred_state=None)
            JOBS[d['id']] = job = dict(d, state='running', kind='place')
            threading.Thread(target=run_job, args=(job,), daemon=True).start()
            return self.reply({'ok': True})
        self.reply({}, 404)


if __name__ == '__main__':
    torch.set_num_threads(THREADS)
    # 12/14 우주: ACT_PRELOAD=plate 면 그 모델만 미리 올림 (메모리 절약). 나머지는 부를 때 load_cpu 가 올림. 없으면 예전처럼 전부
    for o in [x.strip() for x in os.environ.get("ACT_PRELOAD", ",".join(OBJ)).split(",") if x.strip() in OBJ]:
        load_cpu(o)
    print('[runner] 준비됨: 127.0.0.1:%d' % PORT, flush=True)
    ThreadingHTTPServer(('127.0.0.1', PORT), H).serve_forever()

#!/usr/bin/env python3
"""손목 노드의 approach (녹화 시작 자세로 가기) 와 grip_check (그리퍼 점검) 를 데스크탑에서 돌려 본다: 가짜 팔 + 진짜 팔 데몬 + 노드 (카메라·YOLO·TF 없이).
usage (ROS 2 Jazzy 를 source 한 셸, 이 폴더에서): python3 check_approach.py
가르친 파일은 LIMO 에만 있어서, cup_2_taught.json 의 grasp 를 grasp_ref 로, pre 를 전체 보기 자세로 쓴 가짜 파일을 만든다.
보는 것: ① dry 표준 접근 자세 (쥘 자리 + 9 cm, 숙임 1.0, 11/22) ② 실제 가기 (대기점 → 접근 자세) → 도착·hold 뒤 데몬이 스스로 접음
③ 안 닿는 물체 → need_move (팔 안 움직임) ④ 모르는 id 거부 ⑤ grip_check 요약.
실물·화면 안 씀. 도메인 86, 포트 47881."""
import os, re, sys, json, math, time, subprocess, threading, tempfile, shutil
HERE = os.path.dirname(os.path.abspath(__file__))
S = tempfile.mkdtemp(prefix='check_appr_')
os.makedirs(S + '/teach')
T = json.load(open(os.path.join(HERE, '..', 'config', 'visual_teach', 'cup_2_taught.json')))
T['grasp_ref'] = {'q': T['grasp']}
json.dump(T, open(S + '/teach/cup_1_taught.json', 'w'))
json.dump({'q': T['pre']}, open(S + '/teach/overview_ref.json', 'w'))
FOLD = '0.0,-0.798,0.983,0.939,0.0,' + os.environ.get('CHECK_G0', '-0.1')   # CHECK_G0=0.595: 그리퍼가 거의 다 열린 채 시작 (11/23 실물: 0.55 로 '닫는' 것으로 판정돼 접기 거부)
env = dict(os.environ, ROS_DOMAIN_ID='86', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROBOT_MODE='real', RIO_ARM_TOPIC='/leader/joint_trajectory',
           RIO_GRIPPER='arm_joint', REAL_CONFIRMED='1', PYTHONUNBUFFERED='1', ARMD_LISTEN='tcp:127.0.0.1:47881', FAKE_OBJECT='',
           FAKE_INIT=FOLD)
env.pop('ROS_LOCALHOST_ONLY', None)
os.environ.update(env); os.environ['WV_TEACH_DIR'] = S + '/teach'; os.environ['WV_OUT_DIR'] = S + '/out'
ps = [subprocess.Popen([sys.executable, 'fake_arm_controller.py'], cwd=HERE, env=env, stdout=open(S + '/fake.log', 'w'), stderr=subprocess.STDOUT),
      subprocess.Popen([sys.executable, 'arm_daemon.py'], cwd=HERE, env=env, stdout=open(S + '/daemon.log', 'w'), stderr=subprocess.STDOUT)]
fails = []


def check(name, cond, extra=''):
    print(('통과 ' if cond else '실패 ') + name, extra, flush=True)
    if not cond:
        fails.append(name)


try:
    sys.path.insert(0, HERE)
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    import omx_ik
    import wrist_vision_node as W
    rclpy.init()
    gx, gy, _ = omx_ik.fk(T['grasp'])

    class FakeMarkers:            # 저장된 물체 목록 (odom = base_link 로 둠)
        def __init__(self):
            self.lock = threading.Lock(); self.surface_z = None; self.picking = None
            self.tracks = {'spoon#1': {'id': 'spoon#1', 'obj': 'spoon', 'odom': (omx_ik.J1[0] + 0.22 * math.cos(1.2), omx_ik.J1[1] + 0.22 * math.sin(1.2), 0.0, 0.0),
                                       'frame': 'odom', 'state': 'seen', 'where': 'holder'},
                           'paper_cup#1': {'id': 'paper_cup#1', 'obj': 'cup', 'odom': (gx + 0.02, gy - 0.01, 0.0, 0.0), 'frame': 'odom', 'state': 'seen', 'where': 'holder'},
                           'paper_cup#2': {'id': 'paper_cup#2', 'obj': 'cup', 'odom': (gx, gy + 0.45, 0.0, 0.0), 'frame': 'odom', 'state': 'seen', 'where': 'holder'}}

        def find(self, tid):
            t = self.tracks.get(tid)
            return dict(t) if t else None

        def to_base(self, frame, x, y, z):
            return (x, y, z)

    class V(W.Vision):
        def __init__(self):        # 카메라·YOLO 없이 노드 부분만
            Node.__init__(self, 'wv_test')
            from std_msgs.msg import String
            from sensor_msgs.msg import CompressedImage
            self.pub = self.create_publisher(String, '/ts/arm/vision', 10)
            self.traj_pub = self.create_publisher(String, '/ts/arm/traj', 10)
            self.photo_pub = self.create_publisher(CompressedImage, '/ts/arm/wrist_photo', 20)
            self.phase_pub = self.create_publisher(String, '/ts/arm/vision_events', 20)
            self.create_subscription(String, '/ts/arm/status', self.on_arm, 10)
            self.create_subscription(String, '/ts/arm/result', self.on_result, 10)
            self.create_subscription(String, '/ts/arm/events', self.on_arm_event, 50)
            self.arm = None; self.arm_t = 0.0; self.results = {}; self.watch = {}; self.queued = None; self.phases = {}; self.arm_events = {}
            self.frame = None; self.lock = threading.Lock(); self.qlock = threading.Lock(); self.busy = False; self.bad = 0
            self.last = {'id': 'ap1', 't': time.time()}; self.still_since = None; self.last_motion = 0.0
            self.model = None; self.state = {}; self.markers = FakeMarkers()

        def feature(self, *a, **k):
            return None, []

        def locate_seen(self, target, obj, rid, k, tol=0.06, clear=0.08):   # 사진 대신 저장 자리를 그대로 '다시 찾음'
            w = target['xy']
            return (w[0], w[1], 0.0), {'target': target['id'], 'seen_xy': [round(w[0], 3), round(w[1], 3)], 'how': 'fake'}

    v = V(); ex = MultiThreadedExecutor(); ex.add_node(v); threading.Thread(target=ex.spin, daemon=True).start()
    t0 = time.time()
    while (v.arm is None or not v.arm.get('q')) and time.time() - t0 < 20:
        time.sleep(0.2)
    print('팔 상태 받음', v.arm and v.arm.get('q'), flush=True)

    r = v.approach({'id': 'ap_dry', 'object_id': 'paper_cup#1', 'dry': True})
    sq = r.get('start_q')
    tip = omx_ik.fk(sq) if sq else None
    import approach_pose as AP, approach_plan as APL
    gz_cup = W.Vision.BOARD_Z_FIXED + APL.CUP_H - APL.GRIP_BELOW_TOP
    check('① dry 표준 접근 자세', r.get('ok') and tip is not None and abs(tip[2] - (gz_cup + AP.H0)) < 0.002 and abs(AP.pitch_of(sq) - AP.PITCH0) < 0.002,
          json.dumps({k: r.get(k) for k in ('start_q', 'warnings', 'why')}, ensure_ascii=False) + ' tip %s' % (tip and [round(x, 3) for x in tip]))
    if r.get('ok'):
        print('   meta', json.dumps({k: r['meta'][k] for k in ('obj_rel_tip_xy', 'obj_rel_tip_rt', 'joint1', 'board_z', 'board_z_src', 'tip_start_xyz', 'grasp_xyz', 'pre_q')}, ensure_ascii=False))
    r2 = v.approach({'id': 'ap_bz', 'object_id': 'paper_cup#1', 'dry': True, 'board_z': 0.10})
    check('①b 이상한 깊이 board_z → 고정값', r2.get('ok') and r2['meta']['board_z_src'] == 'fixed' and r2['warnings'], str(r2.get('warnings')))
    r3 = v.approach({'id': 'ap_bz2', 'object_id': 'paper_cup#1', 'dry': True, 'board_z': W.Vision.BOARD_Z_FIXED + 0.01})
    check('①c 깊이 board_z 1 cm 차이 → 그 값', r3.get('ok') and r3['meta']['board_z_src'] == 'depth')

    r = v.approach({'id': 'ap1', 'object_id': 'paper_cup#1', 'hold_s': 4, 'speed': 1.0})
    q_at = v.arm.get('q')
    check('② 시작 자세 도착', r.get('ok') and max(abs(a - b) for a, b in zip(q_at, r['start_q'])) < 0.15 and os.path.exists(r.get('meta_path', '')),
          json.dumps({k: r.get(k) for k in ('start_q', 'hold_s', 'why', 'warnings')}, ensure_ascii=False))
    print('   순간', v.phases.get('ap1'))
    t1 = time.time()
    while time.time() - t1 < 60 and (v.arm.get('busy') or (r.get('traj') not in v.results)):
        time.sleep(0.3)
    fold = [0.0, -0.798, 0.983, 0.939, 0.0]
    res = v.results.get(r.get('traj')) or {}
    check('②b hold 뒤 데몬이 스스로 접음', max(abs(a - b) for a, b in zip(v.arm['q'], fold)) < 0.15 and (res.get('fold') or {}).get('done'),
          'q %s fold %s' % (v.arm['q'], res.get('fold')))

    r = v.approach({'id': 'ap_far', 'object_id': 'paper_cup#2', 'speed': 1.0})
    check('③ 안 닿는 물체 → need_move', not r.get('ok') and 'need_move' in r, json.dumps({k: r.get(k) for k in ('why', 'need_move')}, ensure_ascii=False)[:300])
    t1 = time.time()
    while v.arm.get('busy') and time.time() - t1 < 40:
        time.sleep(0.3)
    time.sleep(1.0)
    r = v.approach({'id': 'ap_x', 'object_id': 'nope#9'})
    # 11/23: 젓가락·숟가락은 접근 높이 18 cm 이고 '다른 식기가 화면에 들어옴' 점검을 끈다 (접시·컵은 켠다). 점검 결과만 바꿔 시험 (dry)
    v.others_in_view = lambda *a, **k: ['paper_cup#9']
    rs = v.approach({'id': 'ap_sp', 'object_id': 'spoon#1', 'dry': True})
    h0_sp = (omx_ik.fk(rs['start_q'])[2] - rs['meta']['grasp_xyz'][2]) if rs.get('ok') else None
    check('④a 숟가락: 쥘 자리 위 18 cm, 다른 식기가 보여도 점검 끔 (경고만)',
          rs.get('ok') and abs(h0_sp - 0.18) < 0.002 and any('점검을 끔' in w for w in rs.get('warnings', [])), json.dumps({k: rs.get(k) for k in ('why', 'warnings')}, ensure_ascii=False))
    rc = v.approach({'id': 'ap_cup', 'object_id': 'paper_cup#1', 'dry': True})
    check('④a2 컵: 다른 식기가 보이면 거부 (점검 켬)', not rc.get('ok') and '다른 식기' in (rc.get('why') or ''), rc.get('why', ''))
    rc = v.approach({'id': 'ap_cup2', 'object_id': 'paper_cup#1', 'dry': True, 'only_target': False})
    check('④a3 컵: only_target=false 면 통과', rc.get('ok'), str(rc.get('warnings')))
    rs = v.approach({'id': 'ap_sp2', 'object_id': 'spoon#1', 'dry': True, 'only_target': True})
    check('④a4 숟가락: only_target=true 를 주면 점검함', not rs.get('ok') and '다른 식기' in (rs.get('why') or ''), rs.get('why', ''))
    v.others_in_view = W.Vision.others_in_view.__get__(v)
    check('④ 모르는 id 거부', not r.get('ok'), r.get('why', ''))
    # 11/23: 접근 전 점검 — 직전 접기가 실패했으면 (쥔 채라 접지 않음) 팔을 뻗지 않고 거부해야 함 (상태만 바꿔 시험, 팔은 안 움직임)
    saved = v.arm
    v.arm = dict(saved, last_result={'id': 'x', 'fold': {'done': False, 'why': '쥔 채라 접지 않고 그 자리 유지'}})
    r = v.approach({'id': 'ap_guard', 'object_id': 'paper_cup#1'})
    check('④b 직전 접기 실패면 접근 거부', not r.get('ok') and '직전 접기 실패' in (r.get('why') or ''), r.get('why', ''))
    v.arm = dict(saved, q=[1.5, 0.3, 0.0, 0.8, 0.0], last_result=None)
    r = v.approach({'id': 'ap_guard2', 'object_id': 'paper_cup#1'})
    check('④c 접힌·전체 보기 자세가 아니면 접근 거부', not r.get('ok') and '접힌 자세도 전체 보기' in (r.get('why') or ''), r.get('why', ''))
    v.arm = saved

    # 11/23: scan 의 hold 창 안에서 접지 않고 바로 접근 (scan 의 approach 옵션이 쓰는 경로). 팔이 전체 보기에 선 채로 chain_open 인 때 approach 가
    # 바쁨을 기다리지 않고 이어 받아야 하고, 접힘은 접근 뒤 한 번만 일어나야 한다 (scan 뒤 접고 → 다시 올라가는 왕복이 없음)
    import visual_req as vr
    from std_msgs.msg import String as _S
    ovj = json.load(open(S + '/teach/overview_ref.json'))
    _fold_re = re.compile(r'접기 \((direct|reverse)')      # 실제 접는 줄만 ("hold N s 뒤 접기 (그 안에 ...)" 안내 줄은 세지 않음)
    log_n0 = len(_fold_re.findall(open(S + '/daemon.log', errors='replace').read()))
    go = vr.overview_go('ap_ovgo', ovj['q'], list(v.arm['q']), speed=1.0)
    go['hold_s'] = 8.0
    v.traj_pub.publish(_S(data=json.dumps(go)))
    v.arm_wait(lambda s_: s_.get('ros_run_id') == 'ap_ovgo' and max(abs(x - y) for x, y in zip(s_['q'], ovj['q'])) < 0.2, 60, '전체 보기 도착', rid='ap_ovgo')   # 0.2 = scan() 의 도착 판정과 같음
    check('⑥a 전체 보기에 서서 이어받기 창이 열림 (chain_open)', bool(v.arm.get('chain_open')), 'busy %s chain_open %s' % (v.arm.get('busy'), v.arm.get('chain_open')))
    # 가짜 팔은 손목이 일부러 0.12 덜 가서 (실물 기록 0.1~0.15) 전체 보기 기준에 못 미친다. 실물은 scan 이 at_overview (0.08 rad) 를 먼저 확인하므로,
    # 도착한 자세를 전체 보기 기준으로 다시 기록해 실제 scan 직후와 같은 상태로 만든다 (노드는 approach 마다 이 파일을 읽는다)
    json.dump({'q': [round(float(x), 4) for x in v.arm['q']][:5]}, open(S + '/teach/overview_ref.json', 'w'))
    t6 = time.time()
    r = v.approach({'id': 'ap_chain', 'object_id': 'paper_cup#1', 'hold_s': 3, 'speed': 1.0})
    check('⑥b 바쁨 (hold 창) 이어도 접지 않고 바로 접근', r.get('ok') and not r.get('why'), '%s (%.1f s)' % (r.get('why'), time.time() - t6))
    t1 = time.time()
    while time.time() - t1 < 60 and (v.arm.get('busy') or (r.get('traj') not in v.results)):
        time.sleep(0.3)
    time.sleep(1.0)
    res6 = v.results.get(r.get('traj')) or {}
    n_fold = len(_fold_re.findall(open(S + '/daemon.log', errors='replace').read())) - log_n0
    check('⑥c 접힘은 접근 뒤 한 번만 (scan 뒤 접기 없음) + 끝에 접힘', n_fold == 1 and (res6.get('fold') or {}).get('done') and max(abs(a_ - b_) for a_, b_ in zip(v.arm['q'], fold)) < 0.15,
          '접기 %d 번, fold %s' % (n_fold, res6.get('fold')))

    # 지금 자세가 전체 보기면 grip_check 는 접은 자세가 아니라 거부해야 함
    if max(abs(a - b) for a, b in zip(v.arm['q'], fold)) > 0.15:
        rr = v.grip_check({'id': 'gc0'})
        check('⑤a 접은 자세가 아니면 grip_check 거부', not rr.get('ok'), rr.get('why', ''))
        go = {'id': 'fold_now', 'waypoints': [{'q': fold, 't': 4.0}], 'end': 'fold', 'body_margin': 0.0}
        v.traj_pub.publish(W.String(data=json.dumps(go)))
        t1 = time.time()
        while time.time() - t1 < 40 and ('fold_now' not in v.results or v.arm.get('busy')):
            time.sleep(0.3)
    rr = v.grip_check({'id': 'gc1', 'wiggle_s': 1.0})
    s = rr.get('summary') or {}
    check('⑤ grip_check 3회 기록', rr.get('ok') and len(s.get('open_end', [])) == 3 and len(s.get('close_end', [])) == 3,
          json.dumps(s, ensure_ascii=False)[:600])
    print('   파일', rr.get('files'))
    print('데몬 거부 줄 %d, 로그 %s' % (sum('거부' in ln for ln in open(S + '/daemon.log')), S))
    print('결과: %s' % ('모두 통과' if not fails else '실패 %s' % fails))
finally:
    for p in ps:
        p.terminate()
    for p in ps:
        p.wait(5)

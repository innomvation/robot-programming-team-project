#!/usr/bin/env python3
"""팔 명령 데몬: 실물 OMX-F 팔(컨테이너 open_manipulator 안)에 계속 켜 두고, 로컬 소켓으로 동작 묶음을 받아 실행한다.
개발용. 시연 때는 꺼 둔다 (docs/setup/arm_daemon.md).

왜: 예전에는 명령마다 python·rclpy 시작 → 구독자 연결 대기 → 동작 → (도착 확인 없이) 요청 시간 × 1.5 고정 sleep →
확인하려고 다시 ros2 topic echo. 이 데몬은 한 번 띄워 두고, 관절 상태를 계속 받고 있다가 도착하면 바로 다음 동작으로 간다.

동작 묶음 문법 = arm_seq.py 와 같다 ("STEP | STEP | ...")
  A T Q1;Q2;...      팔 joint1..5 를 포즈들을 거쳐 (궤적 하나, 모두 T 초 × time_scale) → 마지막 포즈에 도착하면 다음
  G G1 RAMP [FROM]   gripper_joint_1 → G1 (이동 시간 max(RAMP, gripper_time)) → 목표 근처 또는 멈춤(물건에 막힘)이면 다음
                     arm_joint 방식: G1 을 기억해 이후 모든 팔 궤적(A, stop 유지)에 gripper_joint_1 = G1 로 함께 넣는다
                     (JTC 는 궤적에 없는 관절을 '그 순간 명령값'으로 채워서, 막힘으로 일찍 넘어가면 닫기 명령이 중간에 멈춘다)
  C MIN              쥠 확인: 지금 받고 있는 gripper_joint_1 >= MIN 이면 통과, 아니면 묶음을 멈춤
  M NAME             표시 (결과에 묶음 시작부터의 시간)
  W S                S 초 기다림
요청 (JSON 한 줄): {"cmd": "run", "seq": "...", "scale": 1.5?, "tol": [5개]?} | {"cmd": "status"} | {"cmd": "stop"} |
                  {"cmd": "disable"} | {"cmd": "enable"}
응답 (JSON 한 줄): ok, code (0 성공 / 2 거부 / 3 단계 실패 / 4 멈춤), 단계별 결과 ...
ROS 입구 (ros_entry, std_msgs 만 — ROS MCP/rosbridge 용): /ts/arm/run (String JSON {"id", "seq", "timeout_s"?, "scale"?, "tol"?})
  → 소켓 run 과 같은 경로, 결과는 /ts/arm/result (String JSON, 소켓 응답 + id, why, timeout_s, warnings).
  traj 에 "end": "hold", "hold_s": 3, "chain": true 를 주면 hold 동안 온 다음 traj 를 접지 않고 이어서 한다 (안 오면 hold_s 뒤 접기).
  /ts/arm/stop (Empty) = stop. /ts/arm/status (String JSON, 5 Hz) = status 응답.
  rosbridge 클라이언트가 끊겨도 데몬은 모르므로 ROS run 은 timeout_s (기본 = 단계별 시간 제한 합 + 여유, 상한 ros_timeout_max_s) 가 지나면 stop.
설정: config/arm_daemon.yaml (ARMD_*) + config/robot_io.yaml (ROBOT_MODE, RIO_*, DRY_RUN)
"""
import collections
import json
import os
import select
import signal
import socket
import socketserver
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import robot_io  # noqa: E402  (settings() 만 쓴다: ROBOT_MODE, RIO_*, DRY_RUN)
import arm_traj  # noqa: E402  (traj 명령 검사·계획, ROS 없음)

DCONFIG = os.path.join(HERE, '..', 'config', 'arm_daemon.yaml')
ARM = list(robot_io.ARM_JOINTS)
GRIP = 'gripper_joint_1'
LOCAL_HOSTS = ('127.0.0.1', 'localhost', '::1')
# yaml 에 없을 때 쓰는 값 (컨테이너에 예전 yaml 만 복사된 경우에도 뜨게)
DEFAULTS = {
    'ros_entry': True, 'ros_run_topic': '/ts/arm/run', 'ros_stop_topic': '/ts/arm/stop',
    'ros_result_topic': '/ts/arm/result', 'ros_status_topic': '/ts/arm/status', 'ros_status_hz': 5.0,
    'ros_timeout_max_s': 30.0, 'ros_timeout_extra_s': 1.0,
    'fold_q': [0.0, -1.68, 1.67, 1.20, 0.0], 'fold_tol': [0.2, 0.15, 0.15, 0.35, 0.3],
    'alarm_topic': '/dynamic_joint_states', 'temp_interfaces': ['Present Temperature'],
    'hw_error_interfaces': ['Hardware Error Status'],
    'show_interfaces': ['Present Load', 'Present PWM', 'Present Current'],
    'temp_warn_c': 45.0, 'temp_stop_c': 55.0, 'temp_clear_margin_c': 3.0, 'stop_on_hw_error': True, 'alarm_fresh_s': 3.0,
    'ros_traj_topic': '/ts/arm/traj', 'traj_timeout_max_s': 120.0, 'traj_fold_pause_s': 0.5, 'traj_judge_settle_s': 0.3,
    'rec_dir': '/tmp/armd_rec', 'rec_mjpeg_url': 'http://127.0.0.1:8090/stream.mjpg', 'rec_fps': 30.0,
    'rec_task': 'pick up the object', 'rec_max_s': 150.0,
    # 11/26 리드: LIMO 부하 때문에 주행과 팔을 번갈아 쓴다. BT 가 /ts/phase (drive|arm|idle) 를 낸다.
    # drive 이고 실행 중이 아니고 빈손이면(쥐고 있으면 풀 속도 유지) 경보는 drive_alarm_period_s 마다 한 번씩만 받고,
    # status 는 drive_status_hz 로 줄인다. 팔 드라이버·그립 유지·경보 판정 규칙은 그대로.
    'phase_topic': '/ts/phase', 'drive_status_hz': 1.0, 'drive_alarm_period_s': 1.0,
}
DEFAULTS.update(arm_traj.DEFAULTS)   # traj_* 검사 한계 (출처는 arm_traj.py). yaml·ARMD_<키> 로 덮어씀


def s16(v):
    """raw unsigned 16-bit 로 온 값을 부호 있는 값으로 (65497 → -39). 이미 음수거나 작은 값은 그대로."""
    i = int(round(float(v)))
    return i - 65536 if 32768 <= i < 65536 else i


HW_ERR_BITS = {0x01: '입력 전압', 0x04: '과열', 0x08: '엔코더', 0x10: '전기 충격', 0x20: '과부하(Overload)'}   # XL430/XL330 Hardware Error Status(70)


class RosClient:
    """ROS 입구 run 의 '클라이언트'. 연결 끊김을 알 수 없으므로 시간 제한(deadline)이 지나면 끊긴 것으로 본다."""

    def __init__(self, req):
        self.req = req
        self.t0 = time.monotonic()
        self.deadline = None
        self.timeout_s = None
        self.est_s = None
        self.warnings = []

    def arm(self, d, s, steps, scale):
        """단계별 시간으로 예상 시간·기본 시간 제한을 정한다. 상한을 넘는 묶음은 거부."""
        est = worst = 0.0
        for st in steps:
            if st['op'] == 'A':
                T = st['t'] * scale
                est += T + float(d['settle_s'])
                worst += T + max(float(d['timeout_extra_s']), T * float(d['timeout_ratio']))
            elif st['op'] == 'G':
                T = max(st['ramp'], float(s['gripper_time']))
                est += T
                worst += T + float(d['grip_timeout_extra_s'])
            elif st['op'] == 'W':
                est += st['s']
                worst += st['s']
        self.set_times(est, worst, float(d['ros_timeout_max_s']), float(d['ros_timeout_extra_s']))

    def set_times(self, est, worst, cap, extra):
        self.est_s = round(est, 2)
        if est > cap:
            raise Refused('예상 시간 %.1f s > 상한 %.1f s (나눠 보내기, traj 는 until·put_back false·speed_scale 로 줄이기)' % (est, cap))
        want = self.req.get('timeout_s')
        if want is not None:
            want = float(want)
            if want <= 0:
                raise Refused('timeout_s <= 0')
            if want > cap:
                self.warnings.append('timeout_s %.1f > 상한 %.1f → 상한으로 줄임' % (want, cap))
                want = cap
            if want < est:
                self.warnings.append('timeout_s %.1f < 예상 시간 %.1f → 끝까지 못 가고 멈춤' % (want, est))
            t = want
        else:
            t = min(cap, worst + extra)
        self.timeout_s = round(t, 2)
        self.deadline = time.monotonic() + t

    def gone(self):
        if self.deadline is not None and time.monotonic() > self.deadline:
            return 'ROS 입구 시간 제한 %.1f s 넘음' % self.timeout_s
        return None


def daemon_settings():
    """arm_daemon.yaml + ARMD_<KEY> 환경 변수 (robot_io.settings 의 RIO_* 와 같은 규칙, 목록은 쉼표)."""
    import yaml
    with open(os.environ.get('ARMD_CONFIG') or DCONFIG) as f:
        c = dict(DEFAULTS, **(yaml.safe_load(f) or {}))
    for k, v in list(c.items()):
        e = os.environ.get('ARMD_' + k.upper())
        if e is None:
            continue
        if isinstance(v, dict):
            c[k] = json.loads(e)
        elif isinstance(v, bool):
            c[k] = e.lower() in ('1', 'true', 'yes')
        elif isinstance(v, list):
            kind = type(v[0]) if v else str
            parts = [x.strip() for x in e.split(',')] if kind is str else e.replace(',', ' ').split()   # 글자 목록은 쉼표로만 (이름에 빈칸)
            c[k] = [kind(x) for x in parts if x]
        elif v is None:
            try:
                c[k] = float(e)
            except ValueError:
                c[k] = e
        else:
            c[k] = type(v)(e)
    return c


def parse_listen(spec):
    kind, _, rest = spec.partition(':')
    if kind == 'unix':
        return 'unix', rest
    if kind == 'tcp':
        host, _, port = rest.rpartition(':')
        host = host.strip('[]')
        if host not in LOCAL_HOSTS:
            raise SystemExit('listen %r: 외부 주소는 열지 않는다 (127.0.0.1 / localhost / ::1 만)' % spec)
        return 'tcp', (host, int(port))
    raise SystemExit('listen %r: tcp:HOST:PORT 또는 unix:/경로' % spec)


def parse_q(s):
    return [float(v) for v in s.strip().strip('[]').replace(',', ' ').split()]


class Refused(Exception):
    pass


class ArmDaemon:
    def __init__(self):
        self.s = robot_io.settings()
        self.d = daemon_settings()
        self.mode, self.dry = self.s['mode'], self.s['dry']
        self.arm_topic = self.s['arm_topic']
        self.grip_kind = self.s['gripper']
        self.scale = float(self.d['time_scale'] if self.d['time_scale'] is not None else self.s['arm_time_scale'])
        self.tol = [float(v) for v in self.d['tol']]
        if len(self.tol) != 5:
            raise SystemExit('tol 은 5개 (joint1..5)')
        self.t_start = time.monotonic()
        self.enabled = True
        self.busy = threading.Lock()       # run 은 한 번에 하나
        self.pub_lock = threading.Lock()   # stop 과 다음 단계 발행이 엇갈리지 않게
        self.cancel = threading.Event()
        self.cancel_why = ''
        self.last_result = None
        self.st = {'cs': None, 'js': None}   # 소스 -> (t, {관절: 값})
        self.zero_dropped = 0
        self.st_lock = threading.Lock()
        self.grip_goal = None      # arm_joint: 마지막으로 명령한 그리퍼 목표 (G 단계의 G1). 팔 궤적마다 함께 보낸다
        self.grip_ref = None       # (t, controller_state reference 의 gripper_joint_1) = 컨트롤러의 지금 명령값
        self.cmd_ref = None        # (t, {관절: controller_state reference}) = 컨트롤러가 지금 모터에 보내는 명령 (녹화 action)
        self.tc = arm_traj.settings(self.d)
        self.folding = False       # traj 가 멈춘 뒤 접는 중 (경보로 다시 멈추지 않음, stop 은 멈춤)
        self.chain_seq = 0         # 이어 가기로 정한 순간의 stop_seq
        self.maybe_holding = False  # 쥐고 있을 수 있나: 닫은 뒤 빈손 판단이 아니면 True, 그리퍼를 열면 False. g_move(움직이며 열기)를 막는 데 쓴다
        self.chain_lock = threading.Lock()   # chain_open·chain_data 를 함께 바꾸는 잠금
        self.stop_seq = 0          # hold() 횟수. 멈춘 뒤 잠깐 기다리는 사이 stop 이 또 오면 접지 않는다
        self.recorder = None

        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.executors import SingleThreadedExecutor
        from control_msgs.msg import JointTrajectoryControllerState
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        self.rclpy = rclpy
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(os.environ.get('ARMD_NODE_NAME', 'arm_daemon'))
        self.node.create_subscription(JointTrajectoryControllerState, self.d['state_topic'], self._on_cs, 10)
        self.JointState = JointState
        self.js_sub = self.node.create_subscription(JointState, self.d['joint_states_topic'], self._on_js, 10)
        self.pub = self.grip_pub = self.grip_client = None
        if not self.dry:   # DRY_RUN: 퍼블리셔도 만들지 않는다 (그래프에도 안 보임)
            self.pub = self.node.create_publisher(JointTrajectory, self.arm_topic, 10)
            if self.grip_kind == 'forward':
                from std_msgs.msg import Float64MultiArray
                self.grip_pub = self.node.create_publisher(Float64MultiArray, self.s['gripper_topic'], 10)
            elif self.grip_kind == 'action':
                from rclpy.action import ActionClient
                from control_msgs.action import GripperCommand
                self.grip_client = ActionClient(self.node, GripperCommand, self.s['gripper_action'])
        self.running = False       # 검사를 다 지나 단계를 실행 중 (경보 stop 은 이때만: 거부될 run 에 유지 궤적을 보내지 않게)
        self.alarm_lock = threading.Lock()
        self.motor = None          # (t, {이름: 온도 C}, {이름: 오류 비트}, {이름: {인터페이스: 값}}) — /dynamic_joint_states
        self.temp_alarm = False    # 온도 경보 (temp_stop_c 이상에서 켜지고, temp_stop_c - temp_clear_margin_c 이하에서 꺼짐). temp_warn_c 는 알리기만
        self.temp_hot = {}
        self.hw_bad = {}
        if self.d['alarm_topic']:
            from control_msgs.msg import DynamicJointState
            self.DynamicJointState = DynamicJointState
            self.djs_sub = self.node.create_subscription(DynamicJointState, self.d['alarm_topic'], self._on_djs, 10)
        # 주행 중 가볍게 (/ts/phase). 구독 만들기·지우기는 모두 executor 스레드(타이머·콜백)에서만 한다
        self.phase = 'arm'; self.lean = False; self.djs_got = False; self.alarm_next = 0.0; self.status_last = 0.0
        if not self.d['alarm_topic']:
            self.djs_sub = None
        if self.d.get('phase_topic'):
            from std_msgs.msg import String as _PS
            from rclpy.qos import DurabilityPolicy as _D, QoSProfile as _Q, ReliabilityPolicy as _R
            self.node.create_subscription(_PS, self.d['phase_topic'], self._on_phase,
                                          _Q(depth=1, durability=_D.TRANSIENT_LOCAL, reliability=_R.RELIABLE))
            self.node.create_timer(0.2, self._power_tick)
        self.ros_run_id = None
        self.chain_open = False     # traj 의 hold 동안 다음 traj 를 이어 받는 창이 열렸나 (요청에 "chain": true)
        self.chain_data = None      # 그 창에 들어온 다음 traj (JSON 문자열)
        self.res_pub = self.stat_pub = self.ev_pub = None
        if self.d['ros_entry']:   # ROS 입구 (ROS MCP/rosbridge). 팔 명령 토픽은 열지 않고, 이 토픽들로 데몬에 부탁만 한다
            from std_msgs.msg import Empty, String
            self.String = String
            from rclpy.qos import DurabilityPolicy, QoSProfile
            # result 는 남겨 두는(transient local) 발행: MCP 가 publish 뒤에 subscribe_once 해도 마지막 결과 1개를 받게
            # (rosbridge 가 이 QoS 를 따라 구독하는지는 확인 필요 → status 의 last_result 에도 id·why 를 넣음)
            self.res_pub = self.node.create_publisher(
                String, self.d['ros_result_topic'], QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.stat_pub = self.node.create_publisher(String, self.d['ros_status_topic'], 10)
            # 단계 이벤트 (11/19, 임시책 C2): traj id·단계 번호·종류·태그·시작/끝·그리퍼 판단. 노드가 status 값을 엿보며 진행을 짐작하지 않게
            self.ev_pub = self.node.create_publisher(String, self.d.get('ros_events_topic', '/ts/arm/events'), 50)
            self.node.create_subscription(String, self.d['ros_run_topic'], self._on_ros_run, 10)
            self.node.create_subscription(Empty, self.d['ros_stop_topic'], self._on_ros_stop, 10)
            self.node.create_subscription(String, self.d['ros_traj_topic'], self._on_ros_traj, 10)
            self.node.create_timer(1.0 / float(self.d['ros_status_hz']), self._pub_status)
        self.ex = SingleThreadedExecutor()   # 콜백은 짧다. MultiThreaded 는 GIL 을 많이 잡아 소켓 응답이 늦어졌다
        self.ex.add_node(self.node)
        self.spin_thread = threading.Thread(target=self._spin, daemon=True)
        self.spin_thread.start()

    # ------------------------------------------------------------------ 주행 중 가볍게 (/ts/phase)
    def _on_phase(self, msg):
        ph = (msg.data or '').strip().lower()
        if ph in ('drive', 'arm', 'idle') and ph != self.phase:
            self.log('phase %s -> %s' % (self.phase, ph))
            self.phase = ph
        self._power_tick()

    def holding_now(self):
        """쥐고 있을 수 있나 (모름 = 쥐고 있음). 쥔 채 주행하는 동안은 떨굼을 바로 알아야 하므로 가볍게 하지 않는다."""
        lr = self.last_result
        return bool(self.maybe_holding or (lr is not None and lr.get('holding_object') is True))

    def want_lean(self):
        """빈손으로 drive·idle 이고, 실행 중·바쁨이 아닐 때만 가볍게.
        12/15 리드: 주문 없을 때 (idle) 도 가볍게. 대기 중에 joint_states 72 Hz·경보를 파이썬에서 다 받아 CPU 41 % 쓰던 것"""
        return (self.phase in ('drive', 'idle') and not self.running and not self.busy.locked() and not self.holding_now())

    def _power_tick(self):
        """drive 이고 놀 때만 가볍게. run·traj 가 오면(바쁨) 바로 원래대로 (다음 틱 0.2 s 안)."""
        lean = self.want_lean()
        if lean != self.lean:
            self.lean = lean
            if lean:
                # joint_states 는 그리퍼 값(g)이 controller_state 에 있는 arm_joint 방식일 때만 끈다.
                # action/forward 방식은 g 가 joint_states 에만 있으므로 구독을 유지 (CPU 를 크게 쓰는 건 경보 파싱)
                if self.js_sub is not None and self.grip_kind == 'arm_joint':
                    self.node.destroy_subscription(self.js_sub); self.js_sub = None
                if self.djs_sub is not None:
                    self.node.destroy_subscription(self.djs_sub); self.djs_sub = None
                self.alarm_next = 0.0
                self.log('가볍게(빈손): joint_states %s, 경보는 %.1f s 마다 한 번' % ('끔' if self.js_sub is None else '유지', float(self.d['drive_alarm_period_s'])))
            else:
                if self.js_sub is None:
                    self.js_sub = self.node.create_subscription(self.JointState, self.d['joint_states_topic'], self._on_js, 10)
                if self.djs_sub is not None:        # 표본용(한 개만 받는) 구독이 열려 있으면 바꾼다
                    self.node.destroy_subscription(self.djs_sub); self.djs_sub = None
                if self.d['alarm_topic']:
                    self.djs_sub = self.node.create_subscription(self.DynamicJointState, self.d['alarm_topic'], self._on_djs, 10)
                self.log('원래대로: 모든 구독 켬')
            return
        if lean and self.d['alarm_topic']:
            # 경보 표본: 구독을 켜서 한 개 받으면 끈다 (DynamicJointState 를 100 Hz 로 파이썬에서 푸는 것이 대기 중 부하의 큰 몫)
            now = time.monotonic()
            if self.djs_sub is not None and self.djs_got:
                self.node.destroy_subscription(self.djs_sub); self.djs_sub = None
                self.alarm_next = now + float(self.d['drive_alarm_period_s'])
            elif self.djs_sub is None and now >= self.alarm_next:
                self.djs_got = False
                self.djs_sub = self.node.create_subscription(self.DynamicJointState, self.d['alarm_topic'], self._on_djs_sample, 10)

    def _on_djs_sample(self, m):
        if not self.djs_got:
            self.djs_got = True
            self._on_djs(m)

    def _spin(self):
        try:
            self.ex.spin()
        except Exception as e:
            if self.rclpy.ok():
                self.log('executor 끝: %r' % e)

    def log(self, text):
        print('%s [%s%s] %s' % (time.strftime('%H:%M:%S'), 'DRY ' if self.dry else '', self.mode, text), flush=True)

    # ------------------------------------------------------------------ 상태
    def _store(self, src, names, pos):
        d = dict(zip(names, pos))
        arm = [d.get(j) for j in ARM]
        if all(v is not None for v in arm) and all(abs(v) < 1e-9 for v in arm):
            with self.st_lock:   # LIMO 쪽 joint_state_publisher 가 팔 관절을 전부 0 으로 내보내는 메시지 (safe_arm.py 기록)
                self.zero_dropped += 1
            return
        if not any(j in d for j in ARM + [GRIP]):
            return
        now = time.monotonic()
        with self.st_lock:
            old = dict(self.st[src][1]) if self.st[src] else {}   # 새 dict (읽는 쪽과 안 엇갈리게)
            old.update({k: float(v) for k, v in d.items() if k in ARM or k == GRIP})
            if GRIP in d:
                old['_gt'] = now      # 그리퍼 값이 들어온 시각 (멈춤 판정은 새 값으로만)
            self.st[src] = (now, old)

    def _on_cs(self, m):
        self._store('cs', m.joint_names, m.feedback.positions)
        if len(m.reference.positions) == len(m.joint_names):
            now = time.monotonic()
            ref = {n: float(v) for n, v in zip(m.joint_names, m.reference.positions)}
            self.cmd_ref = (now, ref)
            if GRIP in ref:
                self.grip_ref = (now, ref[GRIP])

    def _on_js(self, m):
        self._store('js', m.name, m.position)

    def state(self):
        """(q[5] or None, gripper or None, 소스 이름, 나이 s). controller_state 가 새것이면 그것, 아니면 joint_states."""
        now = time.monotonic()
        with self.st_lock:
            cs, js = self.st['cs'], self.st['js']
        fresh = float(self.d['state_fresh_s'])
        src, (t, d) = None, (None, {})
        if cs and now - cs[0] <= fresh and all(j in cs[1] for j in ARM):
            src, (t, d) = 'controller_state', cs
        elif js and all(j in js[1] for j in ARM):
            src, (t, d) = 'joint_states', js
        q = [d[j] for j in ARM] if src else None
        g, gt = self.grip_sample(src, cs, js, now)
        return q, g, src, (now - t) if t else None

    def grip_sample(self, src=None, cs=None, js=None, now=None):
        """(그리퍼 값, 그 값이 들어온 시각). 고른 소스에 있으면 그것, 없으면 다른 소스 (action 방식은 joint_states 에만 있음)."""
        if now is None:
            now = time.monotonic()
            with self.st_lock:
                cs, js = self.st['cs'], self.st['js']
            src = 'controller_state' if cs and now - cs[0] <= float(self.d['state_fresh_s']) else 'joint_states'
        for c in ((cs, js) if src == 'controller_state' else (js, cs)):
            if c and GRIP in c[1] and now - c[1]['_gt'] <= float(self.d['max_state_age_s']):
                return c[1][GRIP], c[1]['_gt']
        return None, None

    # ------------------------------------------------------------------ 온도/오류 경보 (/dynamic_joint_states)
    def _on_djs(self, m):
        """모터 온도·Hardware Error Status 를 받는다. 이 인터페이스가 하나도 없으면 아무것도 안 함 (경보 = 모름).
        경보가 켜져 있고 run 이 실행 중이면 stop (팀장 결정 11/17: 매번 읽지 말고 넘을 때만 멈추고 알림)."""
        ti, ei, si = set(self.d['temp_interfaces']), set(self.d['hw_error_interfaces']), set(self.d['show_interfaces'])
        temps, errs, show = {}, {}, {}
        for name, iv in zip(m.joint_names, m.interface_values):
            for k, v in zip(iv.interface_names, iv.values):
                if k in ti:
                    temps[name] = s16(v)
                elif k in ei:
                    errs[name] = int(round(float(v))) & 0xFFFF
                elif k in si:
                    show.setdefault(name, {})[k] = s16(v)
        if not temps and not errs:
            return
        with self.alarm_lock:
            self.motor = (time.monotonic(), temps, errs, show)
        al = self.alarm_state()
        if al['reasons'] and self.running and not self.cancel.is_set() and not self.folding:
            self.hold('경보: ' + ' / '.join(al['reasons']))

    def alarm_state(self):
        """state: ok / alarm / unknown (값이 안 옴 → run 을 막지 않음). 값이 끊겨도 이미 켜진 경보는 새 값이 올 때까지 유지."""
        # 11/19 리드 결정 (메인 제안): 45 C 는 경고만 (status 의 warnings, 실행은 그대로), 55 C 에서 거부·멈춤·접기, 52 C 이하로 식으면 풀림.
        # (예전: 45 C 에서 멈춤. XL430/XL330 기본 온도 상한 72 C)
        warn_only, warn = float(self.d['temp_warn_c']), float(self.d['temp_stop_c'])
        clear = warn - float(self.d['temp_clear_margin_c'])
        now = time.monotonic()
        with self.alarm_lock:
            m = self.motor
            fresh = bool(m) and now - m[0] <= float(self.d['alarm_fresh_s'])
            if fresh:
                temps, errs = m[1], m[2]
                if temps:
                    mx = max(temps.values())
                    if mx >= warn:
                        self.temp_alarm = True
                    elif mx <= clear:
                        self.temp_alarm = False
                    self.temp_hot = {n: t for n, t in temps.items() if t > clear} if self.temp_alarm else {}
                else:
                    self.temp_alarm, self.temp_hot = False, {}
                self.hw_bad = {n: e for n, e in errs.items() if e} if self.d['stop_on_hw_error'] else {}
            reasons = []
            if self.temp_alarm:
                reasons.append('온도 경보 %s (>= %.0f C, %.0f C 이하로 식으면 풀림)' % (
                    ', '.join('%s %d C' % kv for kv in sorted(self.temp_hot.items())), warn, clear))
            for n, e in sorted(self.hw_bad.items()):
                bits = [t for b, t in HW_ERR_BITS.items() if e & b] or ['알 수 없는 비트']
                reasons.append('하드웨어 오류 %s=0x%02X (%s) - 원인 제거 후 모터 재부팅' % (n, e, ', '.join(bits)))
            if reasons and not fresh:
                reasons = [r + ' [값 끊김, 마지막 값 기준]' for r in reasons]
            tc = dict(m[1]) if (m and fresh) else {}
            warnings = ['온도 높음 %s (>= %.0f C 경고만, %.0f C 에서 멈춤)' % (', '.join('%s %d C' % kv for kv in sorted(tc.items()) if kv[1] >= warn_only), warn_only, warn)] \
                if tc and max(tc.values()) >= warn_only and not self.temp_alarm else []
            state = 'alarm' if reasons else ('unknown' if not fresh else ('warn' if warnings else 'ok'))
            return {'state': state, 'reasons': reasons, 'warnings': warnings,
                    'temp_max_c': max(tc.values()) if tc else None,
                    'age_s': None if m is None else round(now - m[0], 2),
                    'temp_known': bool(m and m[1]), 'hw_error_known': bool(m and m[2]), 'temp_warn_c': warn_only, 'temp_stop_c': warn,
                    'temp_c': dict(m[1]) if m else {}, 'hw_error': dict(m[2]) if m else {},
                    'other': dict(m[3]) if m else {}}

    # ------------------------------------------------------------------ 잠금
    def lock_reasons(self):
        r = []
        me = (self.node.get_name(), self.node.get_namespace())
        try:
            for info in self.node.get_publishers_info_by_topic(self.arm_topic):
                if (info.node_name, info.node_namespace) != me:
                    r.append('팔 토픽 %s 에 다른 퍼블리셔: %s' % (
                        self.arm_topic, (info.node_namespace.rstrip('/') + '/' + info.node_name)))
            names = [n for n, _ in self.node.get_topic_names_and_types()] + \
                    [n for n, _ in self.node.get_service_names_and_types()]
            for p in self.d['lock_name_prefixes']:
                hit = sorted({n for n in names if n == p or n.startswith(p.rstrip('/') + '/')})
                if hit:
                    r.append('BT/집기 쪽 이름이 ROS 그래프에 있음: %s' % hit[0])
            for name, ns in self.node.get_node_names_and_namespaces():
                if name in self.d['lock_nodes']:
                    r.append('잠금 노드가 떠 있음: %s' % (ns.rstrip('/') + '/' + name))
        except Exception as e:
            r.append('ROS 그래프를 못 읽음: %s' % e)
        pats = [p for p in self.d['lock_procs'] if p]
        if pats:
            mine = {os.getpid(), os.getppid()}
            for pid in os.listdir('/proc'):
                if not pid.isdigit() or int(pid) in mine:
                    continue
                try:
                    with open('/proc/%s/cmdline' % pid, 'rb') as f:
                        cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'replace')
                except OSError:
                    continue
                for p in pats:
                    if p in cmd:
                        r.append('잠금 프로세스 PID %s: %s' % (pid, cmd.strip()[:120]))
        return r

    # ------------------------------------------------------------------ 보내기
    def _traj(self, names, points, times, vels=None, accs=None):
        """vels/accs 가 있으면 JTC 가 5차 다항식으로 보간한다 (없으면 선형 = 웨이포인트에서 속도 꺾임, arm_traj.py '매끄러운 궤적')."""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        msg = JointTrajectory()
        msg.joint_names = list(names)
        for k, (q, t) in enumerate(zip(points, times)):
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            if vels is not None:
                p.velocities = [float(v) for v in vels[k]]
                p.accelerations = [float(v) for v in accs[k]]
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
            msg.points.append(p)
        return msg

    def grip_hold_value(self):
        """arm_joint 방식에서 팔 궤적에 함께 넣을 gripper_joint_1 값. 기억한 G 목표, 없으면 (데몬 시작 직후)
        컨트롤러의 지금 명령(controller_state reference), 그것도 없으면 지금 실제 값 — 둘 다 경고 (실제 값이면 쥔 힘이 풀릴 수 있음)."""
        if self.grip_kind != 'arm_joint':
            return None
        if self.grip_goal is not None:
            return self.grip_goal
        ref = self.grip_ref
        if ref and time.monotonic() - ref[0] <= float(self.d['max_state_age_s']):
            self.grip_goal = ref[1]
            self.log('경고: 기억한 그리퍼 목표 없음 → 컨트롤러의 지금 그리퍼 명령 %.3f 를 팔 궤적에 함께 보냄' % ref[1])
            return self.grip_goal
        g, _ = self.grip_sample()
        if g is None:
            self.log('경고: 기억한 그리퍼 목표도 그리퍼 값도 없음 → 팔 궤적에 그리퍼를 빼고 보냄 (JTC 가 지금 명령값으로 채움)')
            return None
        self.grip_goal = g
        self.log('경고: 기억한 그리퍼 목표 없음 → 지금 실제 그리퍼 값 %.3f 를 팔 궤적에 함께 보냄 '
                 '(물건을 쥔 채 데몬을 켰다면 쥔 힘이 풀린다 → G 로 닫기 명령을 다시 줄 것)' % g)
        return g

    def _arm_traj(self, qs, times, q_now=None, smooth=None, gs=None):
        """팔 궤적. arm_joint 방식이면 gripper_joint_1 = 기억한 그리퍼 목표를 모든 포인트에 넣는다.
        JTC(interpolate_from_desired_state: false = follower_ai 설정)는 새 궤적을 '실제 값'에서 시작하므로, 막힌 그리퍼
        (실제 0.40)는 첫 포인트까지 실제 값 → 목표로 천천히 다시 닫힌다 (그동안 쥐는 힘이 약함). 그래서 첫 포인트가
        grip_hold_ramp_s 보다 늦으면 그 시각에 포인트를 하나 더 넣는다: 팔은 원래 직선 보간 위의 값(경로 그대로), 그리퍼는 목표.
        gs: 포인트마다 새 그리퍼 목표 (None = 앞 값 유지). 계획의 g_move (빈손일 때 움직이며 열기, 11/19) — 그 포인트에 닿을 때 열려 있다."""
        vels = accs = None
        if smooth is not None:      # smooth = (Smooth, 시간 배수): 웨이포인트 속도·가속도 같이 (5차 다항식 보간)
            sm, k = smooth
            vels = [[v / k for v in sm.eval(t / k)[1]] for t in times]
            accs = [[a / (k * k) for a in sm.eval(t / k)[2]] for t in times]
        g = self.grip_hold_value()
        if g is None:
            return self._traj(ARM, qs, times, vels, accs), None
        qs, times = [list(q) for q in qs], list(times)
        t_pre = float(self.d['grip_hold_ramp_s'])
        if q_now is not None and t_pre > 0 and times[0] > t_pre * 1.5:
            if smooth is not None:   # 팔은 매끄러운 궤적 위의 그 시각 값 (경로 그대로)
                q_i, v_i, a_i = sm.eval(t_pre / k)
                qs.insert(0, q_i)
                vels.insert(0, [v / k for v in v_i])
                accs.insert(0, [a / (k * k) for a in a_i])
            else:
                a = t_pre / times[0]
                qs.insert(0, [c + (q0 - c) * a for c, q0 in zip(q_now, qs[0])])
            times.insert(0, t_pre)
        gv, cur = [], g
        pre = len(qs) - len(gs) if gs else 0      # 앞에 넣은 유지 포인트 (그리퍼는 지금 목표 그대로)
        for k in range(len(qs)):
            if gs and k >= pre and gs[k - pre] is not None:
                cur = float(gs[k - pre])
            gv.append(cur)
        if vels is not None:
            vels = [v + [0.0] for v in vels]
            accs = [a + [0.0] for a in accs]
        return self._traj(ARM + [GRIP], [q + [x] for q, x in zip(qs, gv)], times, vels, accs), gv[-1]

    def _publish(self, msg):
        """취소된 뒤에는 보내지 않는다 (stop 이 보낸 유지 궤적을 덮어쓰지 않게)."""
        with self.pub_lock:
            if self.cancel.is_set():
                return False
            self.pub.publish(msg)
            return True

    def hold(self, why):
        """지금 실제 팔 자세를 목표로. 그리퍼: arm_joint 방식은 기억한 그리퍼 목표(닫기 명령 유지 = 쥔 힘 유지),
        action 방식은 건드리지 않음. 다음 run 전까지 발행 막힘은 cancel 로."""
        q, _, src, age = self.state()
        with self.pub_lock:
            self.stop_seq += 1
            self.cancel_why = self.cancel_why or why
            self.cancel.set()
            if self.dry or q is None:
                self.log('hold (%s): %s' % (why, 'DRY - 안 보냄' if self.dry else '관절 상태 없음 - 못 보냄'))
                return q
            t = float(self.d['stop_time_s'])
            msg, g = self._arm_traj([q], [t])
            self.pub.publish(msg)
        self.log('hold (%s): 지금 자세 [%s] 유지 궤적 %.2f s%s' % (why, ', '.join('%.3f' % v for v in q), t,
                                                             '' if g is None else ', 그리퍼 목표 %.3f' % g))
        return q

    # ------------------------------------------------------------------ 묶음
    def parse(self, spec, tol):
        """묶음 전체를 먼저 검사한다 (하나라도 틀리면 아무것도 안 보냄)."""
        import omx_ik
        steps = []
        for st in [x.strip() for x in spec.split('|') if x.strip()]:
            op, _, rest = st.partition(' ')
            try:
                if op == 'A':
                    t, _, qs = rest.strip().partition(' ')
                    qs = [parse_q(q) for q in qs.split(';') if q.strip()]
                    if not qs:
                        raise ValueError('포즈 없음')
                    for q in qs:
                        if len(q) != 5:
                            raise ValueError('관절 5개가 아님: %s' % q)
                        omx_ik.check_limits(q)
                    if float(t) <= 0:
                        raise ValueError('시간 <= 0')
                    steps.append({'op': 'A', 't': float(t), 'qs': qs, 'tol': tol})
                elif op == 'G':
                    a = rest.split()
                    g1 = float(a[0])
                    if g1 > float(self.s['gripper_open_max']) + 1e-9:
                        raise ValueError('그리퍼 %.3f > gripper_open_max %.3f' % (g1, float(self.s['gripper_open_max'])))
                    steps.append({'op': 'G', 'g': g1, 'ramp': float(a[1]) if len(a) > 1 else 0.0,
                                  'from': float(a[2]) if len(a) > 2 else None})
                elif op == 'C':
                    steps.append({'op': 'C', 'min': float(rest)})
                elif op == 'M':
                    steps.append({'op': 'M', 'name': rest.strip()})
                elif op == 'W':
                    if float(rest) < 0:
                        raise ValueError('W < 0')
                    steps.append({'op': 'W', 's': float(rest)})
                else:
                    raise ValueError('모르는 명령 %r (A G C M W)' % op)
            except (ValueError, IndexError) as e:
                raise Refused('단계 %r: %s' % (st, e))
        if not steps:
            raise Refused('빈 묶음')
        return steps

    def run(self, req, conn):
        spec = req.get('seq') or ''
        scale = float(req['scale']) if req.get('scale') is not None else self.scale
        if scale < float(self.d['min_time_scale']):
            raise Refused('scale %.2f < min_time_scale %.2f' % (scale, float(self.d['min_time_scale'])))
        tol = [float(v) for v in req['tol']] if req.get('tol') else list(self.tol)
        if len(tol) != 5 or min(tol) <= 0:
            raise Refused('tol 은 양수 5개')
        if not self.enabled:
            raise Refused('disable 상태 (enable 로 다시 켜기)')
        steps = self.parse(spec, tol)
        if isinstance(conn, RosClient):
            conn.arm(self.d, self.s, steps, scale)
        if not self.busy.acquire(blocking=False):
            raise Refused('busy: 다른 run 이 실행 중%s' % ('' if self.ros_run_id is None else ' (ROS run id=%s)' % self.ros_run_id))
        if isinstance(conn, RosClient):
            self.ros_run_id = conn.req.get('id')
        try:
            self._prechecks()
            self.cancel.clear()
            self.cancel_why = ''
            self.running = True
            return self._run_steps(steps, scale, conn)
        finally:
            self.running = False
            self.ros_run_id = None
            self.busy.release()

    def _prechecks(self):
        """run·traj 공통: 잠금·경보·관절 상태·구독자. DRY 는 건너뜀."""
        if self.dry:
            return
        locks = self.lock_reasons()
        if locks:
            raise Refused('잠금: ' + ' / '.join(locks))
        al = self.alarm_state()
        if al['reasons']:
            raise Refused('경보: ' + ' / '.join(al['reasons']))
        q, _, src, age = self.state()
        if q is None or age > float(self.d['max_state_age_s']):
            raise Refused('관절 상태가 없음/오래됨 (%s, %s s) - 팔 드라이버·RMW·ROS_DOMAIN_ID 확인' % (
                src, None if age is None else round(age, 2)))
        if self.pub.get_subscription_count() == 0:
            raise Refused('%s 에 구독자 없음 (팔 컨트롤러가 안 떠 있음? follower_ai 면 RIO_ARM_TOPIC=/leader/joint_trajectory)'
                          % self.arm_topic)

    # ------------------------------------------------------------------ traj (관절값 목록 따라가기)
    def traj(self, req, conn):
        """검사(arm_traj.plan)를 모두 지나야 실행. 끝은 접기 (end hold 는 hold_s 뒤 접기). 멈춤·경보·실패 뒤에도 접는다."""
        if not self.enabled:
            raise Refused('disable 상태 (enable 로 다시 켜기)')
        if not self.busy.acquire(blocking=False):
            raise Refused('busy: 다른 run 이 실행 중%s' % ('' if self.ros_run_id is None else ' (ROS run id=%s)' % self.ros_run_id))
        try:
            if isinstance(conn, RosClient):
                self.ros_run_id = conn.req.get('id')
            self._prechecks()
            q, g, _, _ = self.state()
            fold_q = [float(v) for v in self.d['fold_q']]
            warn = []
            if q is None:   # DRY 이고 상태가 없을 때만 여기 온다
                q = list(fold_q)
                warn.append('관절 상태 없음 → 접은 자세에서 시작한다고 보고 검사 (DRY)')
            g0 = self.grip_goal if self.grip_goal is not None else g
            try:
                p = arm_traj.plan(req, q, g0, fold_q, self.tc, float(self.s['gripper_open_max']), holding=self.maybe_holding)
            except arm_traj.TrajRefused as e:
                raise Refused('traj 검사: %s' % e)
            if isinstance(conn, RosClient):
                n = sum(1 for x in p['steps'] if x['kind'] in ('arm', 'grip'))
                worst = p['est_s'] * (1 + float(self.d['timeout_ratio'])) + n * float(self.d['timeout_extra_s'])
                conn.set_times(p['est_s'], worst, float(self.d['traj_timeout_max_s']), float(self.d['ros_timeout_extra_s']))
                conn.warnings.extend(warn)
            with self.pub_lock:
                # 이어 받은 traj: 이어 가기로 정한 뒤 stop 이 왔으면 실행하지 않는다. 확인과 cancel 풀기를 같은 잠금 안에서 해
                # 그 사이에 온 stop 이 지워지지 않게 한다 (11/19 검토 #2)
                if req.get('_chain_seq') is not None and self.stop_seq != req['_chain_seq']:
                    raise Refused('이어 받기 전에 stop 이 와서 실행하지 않음')
                self.cancel.clear()
                self.cancel_why = ''
            self.running = True
            return self._run_traj(p, q, conn, req)
        finally:
            self.running = False
            self.folding = False
            self.ros_run_id = None
            self.busy.release()

    def _judge(self, where, obj, override):
        if not self.dry:
            time.sleep(float(self.d['traj_judge_settle_s']))
        _, g, _, _ = self.state()
        h, note = arm_traj.hold_judge(None if self.dry else g, obj, self.tc, override)
        if self.dry:
            note = 'DRY - 판정 안 함'
        return {'at': where, 'holding_object': h, 'grip_pos': None if g is None else round(g, 4), 'note': note}

    def _run_traj(self, p, q_start, conn, req):
        t0 = time.monotonic()
        out = []
        tol = [float(v) for v in req['tol']] if req.get('tol') else list(self.tol)
        res = {'ok': True, 'code': 0, 'kind': 'traj', 'dry': self.dry, 'speed_scale': p['speed_scale'], 'est_s': p['est_s'],
               'preset': p['preset'], 'dx': p['dx'], 'dz': p['dz'], 'pitch_changes': p['pitch_changes'], 'object': p['object'], 'end': p['end'],
               'n_waypoints': p['n_waypoints'], 'steps': out, 'judgements': [], 'holding_object': None, 'grip_pos': None}
        override = req.get('hold_min')
        rec = None
        if req.get('record'):
            rec = self._rec_start(req, p)
            res['record'] = rec.info() if rec else {'ok': False, 'why': '녹화 시작 실패 (로그)'}
        self.log('traj %s %d 웨이포인트, speed_scale %.2f, 예상 %.1f s' % (p['preset'] or '', p['n_waypoints'], p['speed_scale'], p['est_s']))
        rid = req.get('id')
        # 이어 받기 (chain): 이 traj 가 시작된 때부터 다음 traj 를 받아 둔다 (임시책 C1 근본 해결, 11/19).
        # 예전에는 hold 창이 열린 뒤에만 받아서, 노드가 쥐기 단계가 끝나기 전에 보내면 busy 로 거부돼 0.3 s 마다 다시 보냈다.
        chain_req = bool(req.get('chain')) and isinstance(conn, RosClient) and p['end'] == 'hold' and p['hold_s'] > 0
        if chain_req:
            self.chain_data = None
            self.chain_open = True
        self._event(rid, phase='start', kind='traj', n_steps=len(p['steps']), chain=chain_req)
        passed = []
        failed = False
        for i, st in enumerate(p['steps']):
            r = {'i': i + 1, 'op': {'arm': 'A', 'grip': 'G', 'check': 'J', 'wait': 'W'}[st['kind']]}
            out.append(r)
            ts = time.monotonic()
            ev = {'i': i + 1, 'op': r['op'], 'tag': st.get('label') or (st.get('labels') or [''])[-1]}
            if st['kind'] == 'grip':
                ev.update(g=st['g'], closing=bool(st['closing']))
            self._event(rid, phase='step_start', **ev)
            if self.cancel.is_set():
                r.update(ok=False, why='멈춤 (%s)' % self.cancel_why)
            elif st['kind'] == 'arm':
                # settled 는 물체 쪽으로 내려가는 구간 (grasp·down·place 로 끝나는) 에는 쓰지 않는다: 손이 물체에 막혀 멈춘 것을 도착으로 볼 수 있다 (11/19 검토 #11)
                to_obj = any(k in (st['labels'][-1] or '') for k in ('(grasp', '(down', '(place', '(putback'))
                a = {'op': 'A', 't': st['times'][-1], 'times': st['times'], 'qs': st['qs'], 'tol': tol, 'smooth': st.get('smooth'),
                     'arrive': None if to_obj else req.get('arrive'),
                     'gs': st.get('gs') if any(g is not None for g in st.get('gs') or []) else None}
                if st.get('blend_off'):
                    r['blend_off'] = st['blend_off'][:120]
                r['labels'] = st['labels']
                self._step_arm(a, 1.0, r, conn)
                if r['ok']:
                    passed.extend(st['qs'])
                elif a.get('t_sent'):
                    el = time.monotonic() - a['t_sent']
                    passed.extend(q for q, t in zip(st['qs'], st['times']) if t <= el)
            elif st['kind'] == 'grip':
                self._step_grip({'g': st['g'], 'ramp': st['T'], 'from': None}, r, conn)
                r['label'] = st['label']
                if r['ok'] and st['closing']:
                    j = self._judge(st['label'] + ' 닫은 뒤', p['object'], override)
                    res['judgements'].append(j)
                    r['judge'] = j
                    self.maybe_holding = j.get('holding_object') is not False   # 빈손으로 판단한 때만 빈손 (모름 = 쥐고 있을 수 있음)
                elif r['ok'] and not st['closing']:
                    self.maybe_holding = False                                    # 열었다 = 놓았다
            elif st['kind'] == 'check':
                j = self._judge(st['label'], p['object'], override)
                res['judgements'].append(j)
                r.update(ok=True, judge=j)
            elif st['kind'] == 'wait':
                if not self.dry:
                    self._wait(st['s'], conn)
                r.update(ok=not self.cancel.is_set(), s=st['s'])
                if self.cancel.is_set():
                    r['why'] = '멈춤 (%s)' % self.cancel_why
            r['elapsed_s'] = round(time.monotonic() - ts, 3)
            self.log('  %d %s %s %.2f s%s' % (i + 1, r['op'], 'OK' if r['ok'] else 'FAIL', r['elapsed_s'],
                                             '' if r['ok'] else ' - ' + r.get('why', '')))
            _, g_now, _, _ = self.state()
            self._event(rid, phase='step_end', ok=bool(r['ok']), elapsed_s=r['elapsed_s'], why=r.get('why', ''),
                        g=None if g_now is None else round(g_now, 4), judge=r.get('judge'), **{k: v for k, v in ev.items() if k != 'g'})
            if not r['ok']:
                stopped = self.cancel.is_set() and not r.get('timeout')
                res.update(ok=False, code=4 if stopped else 3, fail={'step': i + 1, 'op': r['op'], 'why': r.get('why', '')})
                failed = True
                break
        if res['judgements']:
            last = res['judgements'][-1]
            res['holding_object'], res['grip_pos'] = last['holding_object'], last['grip_pos']
        if not failed and p['end'] == 'hold' and p['hold_s'] > 0:
            # chain: hold 동안 ROS 로 다음 traj 가 오면 접지 않고 그 자리에서 이어 간다 (보고 → 바로 고쳐 잡기. 든 자세로 왕복하지 않게, 11/18 리드).
            # 안 오면 지금처럼 hold_s 뒤 접는다 → 팔을 뻗은 채 hold_s (최대 traj_hold_s_max) 넘게 두지 않는 규칙은 그대로.
            chain_ok = bool(req.get('chain')) and isinstance(conn, RosClient)
            self.log('  hold %.1f s 뒤 접기%s' % (p['hold_s'], ' (그 안에 다음 traj 가 오면 이어 감)' if chain_ok else ''))
            if chain_ok:
                self.chain_open = True          # 실행 중에 이미 받아 둔 다음 traj 가 있으면 그대로 쓴다 (지우지 않음)
                self._event(rid, phase='hold', hold_s=p['hold_s'], queued=self._chain_id())
            if not self.dry or chain_ok:
                t_end = time.monotonic() + p['hold_s']
                while time.monotonic() < t_end and not self.cancel.is_set() and not (chain_ok and self.chain_data is not None):
                    why = self._disconnected(conn)
                    if why:
                        self.hold(why)
                        break
                    time.sleep(0.02)
            with self.chain_lock:            # 받는 쪽(_on_ros_traj)과 같은 잠금: 닫는 순간 들어온 traj 가 주인 없이 남지 않게 (11/19 검토 #13)
                self.chain_open = False
            if self.cancel.is_set():
                res.update(ok=False, code=4, fail={'step': 'hold', 'op': 'hold', 'why': '멈춤 (%s)' % self.cancel_why})
                failed = True
            elif chain_ok and self.chain_data is not None:
                # 이어 받기 전에 같은 검사(plan)를 먼저 돌린다: 거부될 traj 를 믿고 접기를 건너뛰면 팔이 뻗은 채 남는다 (11/18 실물 17:59)
                if self._chain_bad(self.chain_data) is None:
                    res['chained'] = True
                    self.chain_seq = self.stop_seq      # 이어 가기로 정한 순간의 stop 횟수 → 이어 받은 traj 가 시작 전에 비교 (11/19 검토 #2)
                else:
                    self.chain_data = None
        # 실패·멈춤으로 hold 까지 못 갔으면 받아 둔 다음 traj 는 버리고, 기다리는 쪽이 알게 그 id 로 거부 결과를 낸다
        with self.chain_lock:
            self.chain_open = False
            dropped = self.chain_data is not None and not res.get('chained')
            qid = self._chain_id() if dropped else None
            if dropped:
                self.chain_data = None
        if dropped:
            why = '앞 traj (id=%s) 가 끝까지 못 가서 (%s) 이어 받기 취소' % (rid, (res.get('fail') or {}).get('why', '실패'))
            self.log('  ' + why)
            self._pub_json(self.res_pub, {'ok': False, 'code': 2, 'refused': why, 'why': why, 'id': qid, 'warnings': [], 'chain_refused': True})
        if res.get('chained'):
            res['fold'] = {'done': False, 'chained': True, 'why': '다음 traj 로 이어 감'}
        else:
            res['fold'] = self._traj_fold(p, q_start, passed, failed)
        if rec:
            res['record'] = self._rec_stop(rec)
        res['total_s'] = round(time.monotonic() - t0, 3)
        q, g, src, _ = self.state()
        res.update(q=None if q is None else [round(v, 4) for v in q], g=None if g is None else round(g, 4), src=src)
        self._event(rid, phase='end', kind='traj', ok=bool(res['ok']), code=res['code'], chained=bool(res.get('chained')),
                    fold_done=bool((res.get('fold') or {}).get('done')), holding_object=res.get('holding_object'))
        return res

    def _chain_id(self):
        try:
            return json.loads(self.chain_data).get('id') if self.chain_data else None
        except (ValueError, AttributeError):
            return None

    def _event(self, rid, **kw):
        """/ts/arm/events 한 줄 (JSON). 노드는 이것으로 단계 진행을 안다 (임시책 C2)."""
        self._pub_json(self.ev_pub, dict(kw, id=rid, t=round(time.time(), 3)))

    def _chain_bad(self, data):
        """이어 받은 traj 가 지금 자세에서 검사를 통과하나. 통과면 None, 아니면 이유 (그 id 로 거부 결과도 낸다 → 앞 traj 는 평소처럼 접는다)."""
        rid = None
        try:
            r2 = json.loads(data)
            rid = r2.get('id')
            q, g, _, _ = self.state()
            g0 = self.grip_goal if self.grip_goal is not None else g
            arm_traj.plan(r2, q, g0, [float(v) for v in self.d['fold_q']], self.tc, float(self.s['gripper_open_max']), holding=self.maybe_holding)
            return None
        except Exception as e:
            why = 'traj 검사: %s' % e
            self.log('이어 받은 traj id=%s 거부 (%s) → 평소처럼 접는다' % (rid, why))
            self._pub_json(self.res_pub, {'ok': False, 'code': 2, 'refused': why, 'why': why, 'id': rid, 'warnings': [], 'chain_refused': True})
            return why

    def _traj_fold(self, p, q_start, passed, failed):
        """끝 접기. 정상 끝: 검사한 '마지막 → 접은 자세' 구간. 멈춤·경보·실패: 지나온 웨이포인트를 거꾸로 → 시작 자세 → 접은 자세.
        멈춘 뒤 traj_fold_pause_s 안에 stop 이 또 오면 (두 번 누름) 접지 않고 그 자리에 둔다."""
        fold_q = [float(v) for v in self.d['fold_q']]
        info = {'done': False}
        if self.maybe_holding and not self.cancel.is_set():
            # 쥔 채로는 접은 자세로 가지 않는다: 접은 모양은 손이 몸 쪽으로 당겨져 매달린 물건이 LIMO 에 부딪힌다 (11/19 실물: 컵이 부딪혀 떨어짐).
            # 그 자리(운반 자세)를 유지하고, 놓기(place) 나 사람이 정한다
            info.update(done=False, why='쥔 채라 접지 않고 그 자리 유지')
            self.log('  ' + info['why'])
            return info
        if self.cancel.is_set():
            seq = self.stop_seq
            time.sleep(float(self.d['traj_fold_pause_s']))
            if self.stop_seq != seq:
                info['why'] = '멈춘 뒤 stop 이 또 와서 접지 않음 (그 자리 유지)'
                self.log('  접기 안 함: ' + info['why'])
                return info
        q, _, _, age = self.state()
        if q is None and not self.dry:
            info['why'] = '관절 상태 없음 → 접기 못 함'
            return info
        if q is None:
            q = passed[-1] if passed else q_start
        if not failed:
            if p['fold'] is None:
                info.update(done=True, why='이미 접은 자세')
                return info
            qs, ts, warn = list(p['fold'].get('qs') or [p['fold']['q']]), list(p['fold'].get('Ts') or [p['fold']['T']]), None
        else:
            qs, ts, warn = arm_traj.reverse_path(passed, q, q_start, fold_q, self.tc)
            if not qs:
                info.update(done=True, why='움직일 것 없음')
                return info
        info.update(path='direct' if not failed else 'reverse', points=len(qs), warn=warn)
        # 매끄러운 궤적 (지금 자세에서 정지 → 정지). 한계를 넘으면 시간을 늘린다
        try:
            times, _, _, sm = arm_traj.smooth_for(q, qs, ts, self.tc)
            # 데몬이 스스로 만든 접기 길도 정상 길과 같은 검사 (한계·바닥·몸통). 걸리면 움직이지 않고 그 자리에서 알린다 (11/19 검토: 예외 길은 검사 없이 갔다)
            bad = arm_traj.smooth_path_bad(sm, dict(self.tc, traj_body_margin=0.0), '접기')   # 몸통 여유는 사람이 보여 준 자세와 같게 0 (상자가 실제보다 큼)
            if bad:
                info.update(done=False, why='접기 길이 검사에 걸려 움직이지 않음: %s' % bad)
                self.log('  ' + info['why'])
                return info
        except arm_traj.TrajRefused as e:
            self.log('  접기 매끄러운 궤적 실패 (%s) → 위치만 보냄' % e)
            sm, times, acc = None, [], 0.0
            for t in ts:
                acc += t
                times.append(acc)
        with self.pub_lock:
            self.cancel.clear()
            self.cancel_why = ''
        self.folding = True
        r = {'op': 'A'}
        self.log('  접기 (%s, %d 점, %.1f s)%s' % (info['path'], len(qs), times[-1], ' - ' + warn if warn else ''))
        self._step_arm({'op': 'A', 't': times[-1], 'times': times, 'qs': qs, 'tol': list(self.tol), 'smooth': sm}, 1.0, r, None)
        self.folding = False
        info.update(done=bool(r.get('ok')) and warn is None, ok=bool(r.get('ok')), t_s=round(times[-1], 2),
                    why=r.get('why', '') or (warn or ''))
        return info

    # ------------------------------------------------------------------ 녹화 (record: true)
    def _rec_start(self, req, p):
        try:
            import arm_recorder
            rid = str(req.get('id') or 'traj').replace('/', '_')[:40]
            rec = arm_recorder.Recorder(self, os.path.join(self.d['rec_dir'], time.strftime('%Y%m%d_%H%M%S_') + rid),
                                        self.d['rec_mjpeg_url'], float(self.d['rec_fps']),
                                        req.get('task') or self.d['rec_task'], float(self.d['rec_max_s']),
                                        meta={'request': req, 'preset': p['preset'], 'object': p['object']})
            rec.start()
            self.recorder = rec
            return rec
        except Exception as e:
            self.log('녹화 시작 실패: %r' % e)
            return None

    def _rec_stop(self, rec):
        self.recorder = None
        try:
            return rec.stop()
        except Exception as e:
            self.log('녹화 끝내기 실패: %r' % e)
            return {'ok': False, 'why': repr(e)}

    def _run_steps(self, steps, scale, conn):
        t0 = time.monotonic()
        out = []
        res = {'ok': True, 'code': 0, 'dry': self.dry, 'scale': scale, 'steps': out}
        self.log('run %d 단계 (scale %.2f)' % (len(steps), scale))
        for i, st in enumerate(steps):
            r = {'i': i + 1, 'op': st['op']}
            out.append(r)
            ts = time.monotonic()
            if self.cancel.is_set():
                r.update(ok=False, why='멈춤 (%s)' % self.cancel_why)
            elif st['op'] == 'A':
                self._step_arm(st, scale, r, conn)
            elif st['op'] == 'G':
                _, g_before, _, _ = self.state()
                self._step_grip(st, r, conn)
                # 12/15 리드: run 의 G 로 연 것도 '놓았다' 로 본다. 예전에는 traj 안의 열기만 maybe_holding 을 지워서,
                # traj 로 쥔 뒤 run G 로 열면 빈손인데도 계속 '쥔 채' → 팔을 안 접고 다음 집기가 '직전 접기 실패' 로 거부됨 (12/15 19:13 실물)
                if r.get('ok') and g_before is not None and st.get('g') is not None and float(st['g']) > g_before + 0.02:
                    self.maybe_holding = False
                    r['released'] = True
            elif st['op'] == 'C':
                _, g, _, _ = self.state()
                r['min'] = st['min']
                if self.dry:
                    r.update(ok=True, skipped='dry run', g=g)
                elif g is None:
                    r.update(ok=False, why='그리퍼 값 없음')
                else:
                    r.update(ok=g >= st['min'], g=round(g, 4))
                    if g < st['min']:
                        r['why'] = '쥠 확인 실패: %.3f < %.3f (빈손?)' % (g, st['min'])
            elif st['op'] == 'M':
                r.update(ok=True, name=st['name'], at_s=round(ts - t0, 3))
            elif st['op'] == 'W':
                if not self.dry:
                    self._wait(st['s'], conn)
                r.update(ok=not self.cancel.is_set(), s=st['s'])
                if self.cancel.is_set():
                    r['why'] = '멈춤 (%s)' % self.cancel_why
            r['elapsed_s'] = round(time.monotonic() - ts, 3)
            self.log('  %d %s %s %.2f s%s' % (i + 1, st['op'], 'OK' if r['ok'] else 'FAIL', r['elapsed_s'],
                                             '' if r['ok'] else ' - ' + r.get('why', '')))
            if not r['ok']:
                stopped = self.cancel.is_set() and not r.get('timeout')
                res.update(ok=False, code=4 if stopped else 3,
                           fail={'step': i + 1, 'op': st['op'], 'why': r.get('why', '')})
                break
        res['total_s'] = round(time.monotonic() - t0, 3)
        q, g, src, _ = self.state()
        res.update(q=None if q is None else [round(v, 4) for v in q], g=None if g is None else round(g, 4), src=src)
        return res

    def _disconnected(self, conn):
        """클라이언트가 사라졌으면 그 이유, 아니면 None. 소켓: 연결 끊김. ROS 입구: 시간 제한 지남."""
        if isinstance(conn, RosClient):
            return conn.gone()
        if conn is None or not self.d['stop_on_disconnect']:
            return None
        try:
            r, _, _ = select.select([conn], [], [], 0)
            gone = bool(r) and conn.recv(1, socket.MSG_PEEK) == b''
        except OSError:
            gone = True
        return '클라이언트 연결 끊김' if gone else None

    def _wait(self, s, conn):
        t_end = time.monotonic() + s
        while time.monotonic() < t_end and not self.cancel.is_set():
            why = self._disconnected(conn)
            if why:
                self.hold(why)
                return
            time.sleep(0.02)

    def _step_arm(self, st, scale, r, conn):
        qs, tol = st['qs'], st['tol']
        T = st['t'] * scale
        goal = qs[-1]
        times = [x * scale for x in st['times']] if st.get('times') else [T * (k + 1) / len(qs) for k in range(len(qs))]
        timeout = T + max(float(self.d['timeout_extra_s']), T * float(self.d['timeout_ratio']))
        r.update(t_req=st['t'], t_traj=round(T, 3), points=len(qs), goal=goal)
        if self.dry:
            self.log('  [DRY] arm %s %d 포인트 %.2f s -> %s (안 보냄)' % (self.arm_topic, len(qs), T, goal))
            r.update(ok=True, arrived=None, dry=True)
            return
        gs = st.get('gs')
        g_new = next((g for g in reversed(gs) if g is not None), None) if gs else None
        if g_new is not None and self.grip_kind != 'arm_joint':
            # 그리퍼가 팔 궤적 밖 (action·forward 방식, 시뮬): 움직이며 열 수 없어 먼저 연다 (빈손일 때만 계획이 g_move 를 받으므로 안전)
            rg = {}
            self._step_grip({'g': g_new, 'ramp': 0.3, 'from': None}, rg, conn)
            r['grip_first'] = {k: rg.get(k) for k in ('ok', 'why')}
            if not rg.get('ok'):
                r.update(ok=False, why='움직이기 전 그리퍼 열기 실패: %s' % rg.get('why', ''))
                return
            gs = None
        q_now, _, _, _ = self.state()
        msg, g_hold = self._arm_traj(qs, times, q_now, (st['smooth'], scale) if st.get('smooth') is not None else None, gs)
        if g_hold is not None:
            r['grip_hold'] = round(g_hold, 4)
        if not self._publish(msg):
            r.update(ok=False, why='멈춤 (%s)' % self.cancel_why)
            return
        if gs and g_new is not None:
            self.grip_goal = g_new   # 이후 팔 궤적·멈춤(hold)이 연 값을 이어 보낸다
            r['grip_move'] = round(g_new, 4)
        t0 = time.monotonic()
        st['t_sent'] = t0
        settle = float(self.d['settle_s'])
        in_since = None
        last_check = 0.0
        # arrive 'settled' (요청에서 고름, 11/19 임시책 A1·E3): 처짐 때문에 목표와 tol 넘게 차이 나도, 팔이 실제로 멈췄고 (관절 속도 settle_v 아래가
        # settle_s 이어짐) 오차가 안전 한계 (tol × settled_tol_mult) 안이면 도착으로 본다. 그 오차를 steady_err 로 남겨 자세별 처짐 표를 만든다.
        settled = st.get('arrive') == 'settled'
        v_eps, mult = float(self.d.get('settle_v', 0.03)), float(self.d.get('settled_tol_mult', 3.0))
        prev_q, prev_t, still_since = None, None, None
        while True:
            time.sleep(0.01)
            now = time.monotonic() - t0
            q, g, src, age = self.state()
            err = [abs(a - b) for a, b in zip(q, goal)] if q else None
            if err:
                r.update(err={j: round(e, 4) for j, e in zip(ARM, err)}, src=src)
            if self.cancel.is_set():
                r.update(ok=False, arrived=False, why='멈춤 (%s)' % self.cancel_why)
                return
            if now - last_check > 0.1:
                last_check = now
                why = self._disconnected(conn)
                if why:
                    self.hold(why)
                    continue
            if q is None or age > float(self.d['max_state_age_s']):
                if self.d['hold_on_fail']:
                    self.hold('관절 상태 끊김')
                r.update(ok=False, arrived=False, timeout=True, why='관절 상태 끊김 (%s s)' % (age and round(age, 2)))
                return
            inside = all(e <= t for e, t in zip(err, tol))
            if settled and q is not None:
                # 속도는 0.3 s 떨어진 두 자세로 잰다: 0.05 s 간격이면 엔코더 흔들림(±0.0015 rad)만으로 0.03 rad/s 가 나와
                # 멈춤 판정이 안 났다 (11/19 실물). prev_q 는 0.3 s 마다 갱신
                if prev_q is None:
                    prev_q, prev_t = list(q), now
                elif now - prev_t >= 0.3:
                    vel = max(abs(a - b) for a, b in zip(q, prev_q)) / (now - prev_t)
                    still_since = (still_since if still_since is not None else prev_t) if vel < v_eps else None
                    prev_q, prev_t = list(q), now
                if (not inside and now >= T and still_since is not None and now - still_since >= max(settle, 0.3)
                        and all(e <= t * mult for e, t in zip(err, tol))):
                    r.update(ok=True, arrived=True, settled=True, q=[round(v, 4) for v in q],
                             steady_err={j: round(b - a, 4) for j, a, b in zip(ARM, goal, q)},
                             worst=ARM[max(range(5), key=lambda k: err[k] / tol[k])])
                    return
            if inside:
                in_since = now if in_since is None else in_since
                if now >= T and now - in_since >= settle:
                    r.update(ok=True, arrived=True, q=[round(v, 4) for v in q],
                             worst=ARM[max(range(5), key=lambda k: err[k] / tol[k])])
                    return
            else:
                in_since = None
            if now > timeout:
                over = {j: round(e, 4) for j, e, t in zip(ARM, err, tol) if e > t}
                why = '시간 초과 %.2f s (궤적 %.2f s): 허용 오차 밖 %s (허용 %s)' % (now, T, over, tol)
                if self.d['hold_on_fail']:
                    self.hold('도착 실패')
                r.update(ok=False, arrived=False, timeout=True, q=[round(v, 4) for v in q], why=why)
                return

    def _step_grip(self, st, r, conn):
        g1, ramp = st['g'], st['ramp']
        T = max(ramp, float(self.s['gripper_time']))
        r.update(target=g1, t_traj=round(T, 3), kind=self.grip_kind)
        if self.dry:
            self.log('  [DRY] gripper (%s) -> %.3f in %.2f s (안 보냄)' % (self.grip_kind, g1, T))
            r.update(ok=True, dry=True)
            return
        fut = None
        if self.grip_kind == 'arm_joint':   # follower_ai: arm_controller 안의 gripper_joint_1 만 (partial goal, 팔은 JTC 가 지금 명령값으로 채움)
            if not self._publish(self._traj([GRIP], [[g1]], [T])):
                r.update(ok=False, why='멈춤 (%s)' % self.cancel_why)
                return
            self.grip_goal = g1   # 막힘으로 일찍 넘어가도 이후 팔 궤적이 이 목표를 계속 보낸다
        # action 방식: 막힘으로 일찍 넘어가도 goal 을 취소하지 않는다. GripperActionController 는 취소되면
        # set_hold_position() = 지금 실제 값을 명령으로 해서 쥔 힘이 풀린다. 막힘(stall)으로 끝난 goal 은 명령을 그대로 둔다.
        elif self.grip_kind == 'action':
            from control_msgs.action import GripperCommand
            if not self.grip_client.wait_for_server(timeout_sec=2.0):
                r.update(ok=False, why='GripperCommand 서버 없음: %s' % self.s['gripper_action'])
                return
            goal = GripperCommand.Goal()
            goal.command.position = float(g1)
            goal.command.max_effort = float(self.s['gripper_max_effort'])
            fut = self.grip_client.send_goal_async(goal)
        elif self.grip_kind == 'forward':
            from std_msgs.msg import Float64MultiArray
            if ramp > 0 and st['from'] is not None:
                n = max(1, int(ramp * 20))
                for k in range(1, n + 1):
                    if self.cancel.is_set():
                        break
                    a = st['from'] + (g1 - st['from']) * k / n
                    self.grip_pub.publish(Float64MultiArray(data=[a, -a]))
                    time.sleep(ramp / n)
            self.grip_pub.publish(Float64MultiArray(data=[g1, -g1]))
        t0 = time.monotonic()
        settle, eps = float(self.d['settle_s']), float(self.d['grip_stall_eps'])
        tol_g = float(self.d['tol_gripper'])
        hist = collections.deque()
        in_since = None
        timeout = T + float(self.d['grip_timeout_extra_s'])
        while True:
            time.sleep(0.01)
            now = time.monotonic() - t0
            if self.cancel.is_set():
                r.update(ok=False, why='멈춤 (%s)' % self.cancel_why)
                return
            why = self._disconnected(conn)
            if why:
                self.hold(why)
                continue
            g, gt = self.grip_sample()
            if g is None:
                if now > timeout:
                    r.update(ok=False, why='그리퍼 값이 안 옴 (%s)' % self.grip_kind)
                    return
                continue
            r['g'] = round(g, 4)
            gt -= t0
            if not hist or gt > hist[-1][0]:      # 새로 들어온 값만 (상태가 잠깐 안 오면 '멈춤'으로 오판하지 않게)
                hist.append((gt, g))
            while hist and hist[0][0] < now - settle:
                hist.popleft()
            if abs(g - g1) <= tol_g:   # 도착: 궤적 시간이 지났고 목표 근처에 settle_s (처음부터 근처였던 경우 오판 방지)
                in_since = now if in_since is None else in_since
                if now >= T and now - in_since >= settle:
                    r.update(ok=True, reason='도착')
                    break
            else:
                in_since = None
            span = (max(h[1] for h in hist) - min(h[1] for h in hist)) if hist else 1.0
            if (now >= float(self.d['grip_stall_min_s']) and len(hist) >= 5 and hist[0][0] <= now - settle + 0.05
                    and now - hist[-1][0] < 0.1 and span < eps):
                r.update(ok=True, reason='멈춤 (막힘/쥠)')
                break
            if fut is not None and fut.done():
                h = fut.result()
                if h is None or not h.accepted:
                    r.update(ok=False, why='그리퍼 goal 거부')
                    return
            if now > timeout:
                r.update(ok=False, why='그리퍼 시간 초과 %.2f s: %.3f (목표 %.3f)' % (now, g, g1))
                return

    # ------------------------------------------------------------------ 다른 명령
    def status(self):
        q, g, src, age = self.state()
        now = time.monotonic()
        with self.st_lock:
            ages = {k: (None if v is None else round(now - v[0], 3)) for k, v in self.st.items()}
            zd = self.zero_dropped
        try:
            from rclpy.utilities import get_rmw_implementation_identifier
            rmw = get_rmw_implementation_identifier()
        except Exception:
            rmw = os.environ.get('RMW_IMPLEMENTATION', '?')
        locks = self.lock_reasons()
        return {'ok': True, 'code': 0, 'alive': True, 'uptime_s': round(now - self.t_start, 1), 'mode': self.mode,
                'dry': self.dry, 'rmw': rmw, 'domain': os.environ.get('ROS_DOMAIN_ID', '0'),
                'arm_topic': self.arm_topic, 'gripper': self.grip_kind, 'scale': self.scale, 'tol': self.tol,
                'arm_subscribers': None if self.pub is None else self.pub.get_subscription_count(),
                'src': src, 'state_age_s': None if age is None else round(age, 3),
                'age_controller_state_s': ages['cs'], 'age_joint_states_s': ages['js'],
                'q': None if q is None else [round(v, 4) for v in q], 'g': None if g is None else round(g, 4),
                'grip_goal': self.grip_goal, 'zero_msgs_dropped': zd, 'enabled': self.enabled, 'busy': self.busy.locked(),
            'phase': getattr(self, 'phase', 'arm'), 'lean': getattr(self, 'lean', False),
                'locked': bool(locks), 'lock_reasons': locks,
                'ros_entry': bool(self.d['ros_entry']), 'ros_run_id': self.ros_run_id, 'alarm': self.alarm_state(),
                'chain_open': self.chain_open, 'chain_queued': self._chain_id(),
                'last_result': None if self.last_result is None else {
                    k: self.last_result.get(k) for k in ('id', 'kind', 'ok', 'code', 'why', 'total_s', 'fail', 'holding_object',
                                                         'grip_pos', 'fold')}}

    def handle(self, req, conn):
        cmd = req.get('cmd')
        if cmd == 'run':
            try:
                res = self.run(req, conn)
            except Refused as e:
                self.log('거부: %s' % e)
                return {'ok': False, 'code': 2, 'refused': str(e)}
            self.last_result = res
            return res
        if cmd == 'traj':
            try:
                res = self.traj(req, conn)
            except Refused as e:
                self.log('traj 거부: %s' % e)
                return {'ok': False, 'code': 2, 'kind': 'traj', 'refused': str(e)}
            self.last_result = res
            return res
        if cmd == 'status':
            return self.status()
        if cmd in ('stop', 'disable'):
            if cmd == 'disable':
                self.enabled = False
            busy = self.busy.locked()
            q = self.hold(cmd)
            return {'ok': True, 'code': 0, 'was_running': busy, 'enabled': self.enabled,
                    'q': None if q is None else [round(v, 4) for v in q]}
        if cmd == 'enable':
            self.enabled = True
            return {'ok': True, 'code': 0, 'enabled': True}
        return {'ok': False, 'code': 2, 'refused': '모르는 cmd %r (run traj status stop disable enable)' % cmd}

    # ------------------------------------------------------------------ ROS 입구 (ROS MCP / rosbridge)
    def _on_ros_run(self, msg):
        """executor 를 막지 않게 run 마다 스레드. 같은 잠금·검사 경로(handle → run)라 동시에 두 개는 'busy' 로 거부된다."""
        threading.Thread(target=self._ros_run, args=(msg.data,), daemon=True).start()

    def _on_ros_traj(self, msg):
        with self.chain_lock:
            if self.chain_open and self.chain_data is None:     # 앞 traj 가 실행·hold 중이고 이어 받기로 했다 → 그 traj 가 끝나며 실행한다
                self.chain_data = msg.data
                return
        threading.Thread(target=self._ros_run, args=(msg.data, 'traj'), daemon=True).start()

    def _ros_run(self, data, cmd='run', after_chain=False):
        rid = None
        try:
            req = json.loads(data)
            if not isinstance(req, dict):
                raise ValueError('JSON 객체가 아님')
            rid = req.get('id')
            client = RosClient(req)
            self.log('ROS %s id=%s' % (cmd, rid))
            res = self.handle(dict(req, cmd=cmd), client)
            res['timeout_s'], res['est_s'] = client.timeout_s, client.est_s
            warns = list(client.warnings)
            if res.get('code') != 2 and cmd == 'traj' and not (res.get('fold') or {}).get('done') and not res.get('chained'):
                warns.append('접기 못 함: %s' % (res.get('fold') or {}).get('why', ''))
            if res.get('code') != 2:
                w = self._fold_warning(res)
                if w:
                    warns.append(w)
            res['warnings'] = warns
        except Exception as e:   # 데몬은 죽지 않는다
            self.log('ROS run 처리 실패: %r' % e)
            res = {'ok': False, 'code': 2, 'refused': 'bad request: %s' % e, 'warnings': []}
        res['id'] = rid
        res['why'] = res.get('refused') or (res.get('fail') or {}).get('why', '') if not res.get('ok') else ''
        for w in res['warnings']:
            self.log('ROS run id=%s 경고: %s' % (rid, w))
        self.last_result = res   # 거부도 남긴다 (status.last_result 로 id·why 확인)
        self._pub_json(self.res_pub, res)
        if res.get('chained'):          # 이어 받은 traj 를 바로 실행. 그것이 거부되면 팔이 뻗은 채 남으므로 든 자세로 보낸다
            data2, self.chain_data = self.chain_data, None
            try:
                data2 = json.dumps(dict(json.loads(data2), _chain_seq=self.chain_seq))
            except (ValueError, TypeError):
                pass
            self._ros_run(data2, 'traj', after_chain=True)
        elif after_chain and res.get('code') == 2 and '이어 받기 전에 stop' in (res.get('why') or ''):
            self.log('이어 받은 traj id=%s 를 stop 때문에 실행 안 함 → 접지 않고 그 자리 (stop 을 따름)' % rid)   # 11/19 2차 검토 #2
        elif after_chain and res.get('code') == 2:
            self.log('이어 받은 traj id=%s 가 거부됨 (%s) → 든 자세로' % (rid, res.get('why')))
            q, _, _, _ = self.state()
            fq = [float(v) for v in self.d['fold_q']]
            # 올리고 → 돌기, 0.9 rad 씩 나눠서 (11/19 사고: 낮은 곳에서 joint1 을 돌리며 접어 컵·수저통을 쳤다)
            pts = [fq] if q is None else arm_traj.fold_points(q, fq, max_step=0.9)
            wps = [{'q': [round(v, 4) for v in pq], 'tag': 'fold%d' % k} for k, pq in enumerate(pts, 1)]
            self._ros_run(json.dumps({'id': '%s_fold' % rid, 'waypoints': wps, 'speed_scale': 0.7}), 'traj')

    def _fold_warning(self, res):
        """ROS 입구 run 이 접은 자세로 끝나지 않았으면 경고 글 (강제하지 않음). 끝 실제 자세 기준."""
        q = res.get('q')
        if q is None:
            return '끝 자세를 모름 (관절 상태 없음) → 접었는지 확인 못 함'
        fq, ft = [float(v) for v in self.d['fold_q']], [float(v) for v in self.d['fold_tol']]
        off = {j: round(a - b, 3) for j, a, b, t in zip(ARM, q, fq, ft) if abs(a - b) > t}
        if off:
            return '접은 자세 %s 로 끝나지 않음 (차이 %s) — 기다리는 동안 팔을 뻗어 두지 말 것 (어깨 ID12 과부하)' % (fq, off)
        return None

    def _on_ros_stop(self, _msg):
        self.log('ROS stop')
        self.hold('stop (ROS)')

    def _pub_json(self, pub, d):
        if pub is None:
            return
        try:
            pub.publish(self.String(data=json.dumps(d, ensure_ascii=False)))
        except Exception as e:
            self.log('ROS 발행 실패: %r' % e)

    def _pub_status(self):
        if self.lean:
            now = time.monotonic()
            if now - self.status_last < 1.0 / max(0.1, float(self.d['drive_status_hz'])):
                return
            self.status_last = now
        try:
            st = self.status()
        except Exception as e:
            st = {'ok': False, 'alive': True, 'error': repr(e)}
        self._pub_json(self.stat_pub, st)

    def close(self):
        if self.recorder is not None:
            self._rec_stop(self.recorder)
        if self.busy.locked():
            self.hold('데몬 종료')
            time.sleep(0.2)
        try:
            self.rclpy.shutdown()          # executor 가 깨어나 끝난다
            self.spin_thread.join(timeout=2.0)
        except Exception:
            pass


def serve(daemon):
    kind, addr = parse_listen(daemon.d['listen'])

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                line = self.rfile.readline(1 << 20)
                req = json.loads(line.decode('utf-8'))
                if not isinstance(req, dict):
                    raise ValueError('JSON 객체가 아님')
                res = daemon.handle(req, self.connection)
            except Exception as e:   # 데몬은 죽지 않는다
                daemon.log('요청 처리 실패: %r' % e)
                res = {'ok': False, 'code': 2, 'refused': 'bad request: %s' % e}
            try:
                self.wfile.write((json.dumps(res, ensure_ascii=False) + '\n').encode('utf-8'))
            except OSError:
                pass

    if kind == 'unix':
        if os.path.exists(addr):
            os.unlink(addr)

        class Server(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
            daemon_threads = True
        srv = Server(addr, Handler)
        os.chmod(addr, 0o600)
    else:
        class Server(socketserver.ThreadingMixIn, socketserver.TCPServer):
            daemon_threads = True
            allow_reuse_address = True
            address_family = socket.AF_INET6 if ':' in addr[0] else socket.AF_INET
        srv = Server(addr, Handler)
    return srv


def main():
    daemon = ArmDaemon()
    srv = serve(daemon)
    done = threading.Event()
    for sg in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sg, lambda *_: done.set())
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    daemon.log('listen %s | arm %s | gripper %s | scale %.2f | tol %s | state %s / %s | RMW %s DOMAIN %s' % (
        daemon.d['listen'], daemon.arm_topic, daemon.grip_kind, daemon.scale, daemon.tol, daemon.d['state_topic'],
        daemon.d['joint_states_topic'], os.environ.get('RMW_IMPLEMENTATION', '(기본)'), os.environ.get('ROS_DOMAIN_ID', '0')))
    t_warn = time.monotonic() + 5.0
    while not done.wait(0.5):
        if t_warn and time.monotonic() > t_warn:
            t_warn = None
            q, _, src, _ = daemon.state()
            if q is None:
                daemon.log('경고: 5 s 동안 관절 상태 없음 - 팔 드라이버가 같은 RMW·ROS_DOMAIN_ID 인지 확인')
            if daemon.pub is not None and daemon.pub.get_subscription_count() == 0:
                daemon.log('경고: %s 에 구독자 없음' % daemon.arm_topic)
    daemon.log('종료')
    srv.shutdown()
    srv.server_close()
    kind, addr = parse_listen(daemon.d['listen'])
    if kind == 'unix':
        try:
            os.unlink(addr)
        except OSError:
            pass
    daemon.close()


if __name__ == '__main__':
    main()

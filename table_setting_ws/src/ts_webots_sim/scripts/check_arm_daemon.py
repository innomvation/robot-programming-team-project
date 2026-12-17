#!/usr/bin/env python3
"""가짜 팔(fake_arm_controller.py) 위에서 팔 명령 데몬(arm_daemon.py)을 시험한다. 실물·화면·GPU 안 씀. 약 2분.

usage (ROS 2 Jazzy 를 source 한 셸에서):
  python3 scripts/check_arm_daemon.py            # ROS_DOMAIN_ID 기본 77, 로그는 임시 폴더 (끝에 경로 출력)
  CHECK_ONLY=14 python3 scripts/check_arm_daemon.py   # traj 시험만
시험: 1 묶음 정상 완료 · 2 예전 방식(arm_seq.py + 확인 echo)과 시간 비교 · 3 클라이언트 왕복 · 4 손목 덜 감/허용 오차 ·
      5 0 메시지 섞임(controller_state 없이 joint_states 만) · 6 잠금 · 7 stop / 연결 끊김 / disable · 8 DRY_RUN · 한계 밖 거부 ·
      11 그리퍼 닫기가 막혀 일찍 넘어간 뒤 들기·stop 에도 그리퍼 '명령' 목표 -0.14 유지 (arm_joint) · 10 action 방식 + goal 취소 안 함 ·
      12 ROS 입구 (/ts/arm/run·stop·result·status: 성공, 접은 자세 경고, busy 거부, stop, 시간 제한 stop, 상한 거부, ros2 topic pub) ·
      13 온도/오류 경보 (/dynamic_joint_states 흉내: 모름이면 안 막음, 45 C 넘으면 거부·실행 중 stop, 식으면 풀림, 오류 비트) ·
      14 traj 관절값 목록 따라가기 (시퀀스 파일 검증, 한계·그리퍼·점프·속도·바닥/몸통 거부, 미리 만든 시퀀스 실행·잡음 판정,
         몸통 관통 경로 거부(14l), min-jerk 궤적(14m), 빈손 판정, stop → 접기, stop 두 번 → 그 자리, 경보 중 거부·실행 중 경보 → 접기, hold 자동 접기, ROS /ts/arm/traj·시간 제한 → 접기,
         녹화 → LeRobot v2.1 변환)
가짜 팔은 JTC 처럼 궤적에 없는 관절을 받은 순간의 명령값으로 채운다 (fake_arm_controller.py 머리말의 근거 링크).
프로세스는 이 스크립트가 띄운 것만 PID 로 끈다.
"""
import atexit
import json
import os
import signal
import statistics
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import arm_cli  # noqa: E402
import arm_traj  # noqa: E402

PY = sys.executable
LOG = os.environ.get('CHECK_LOG') or tempfile.mkdtemp(prefix='armd_check_')
ADDR, DRY_ADDR = 'tcp:127.0.0.1:47877', 'tcp:127.0.0.1:47878'
ENV = dict(os.environ, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '77'), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
           ROBOT_MODE='real', RIO_ARM_TOPIC='/leader/joint_trajectory', RIO_GRIPPER='arm_joint', REAL_CONFIRMED='1',
           PYTHONUNBUFFERED='1', ARMD_LISTEN=ADDR, FAKE_OBJECT='0.42')
ENV.pop('DRY_RUN', None)
HOME_Q = '[0.0,-0.6,0.3,0.3,0.0]'
# 접은 자세는 데몬과 같은 설정 파일에서 읽는다. 상수로 적어 두었더니 b2a8ecd 에서 fold_q 를 '든 기본 자세' 로 바꾼 뒤에도
# 시험은 옛 접은 자세 [0, -1.68, 1.67, 1.20, 0] 를 기대해, 데몬이 바르게 접어도 8개 (12b, 14c~14j) 가 실패로 나왔다 (11/19 확인).
import yaml  # noqa: E402
FOLD = [float(v) for v in yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'arm_daemon.yaml')))['fold_q']]
FOLD_INIT = ','.join(str(v) for v in FOLD) + ',0.55'
BUNDLE = ('A 2.0 [0.0,-0.6,0.3,0.3,0.0];[0.3,-0.3,0.2,0.6,0.0] | A 1.5 [0.5,0.2,0.3,-0.4,0.1] | '
          'A 1.5 [0.0,-0.6,0.3,0.3,0.0] | G 0.60 0 | G 0.30 1.5 0.60 | C 0.35')
procs = {}
checks = []
report = {}


def start(name, args, **extra):
    env = dict(ENV, **extra)
    f = open(os.path.join(LOG, name + '.log'), 'a')
    procs[name] = subprocess.Popen(args, env=env, stdout=f, stderr=subprocess.STDOUT, cwd=HERE)
    return procs[name]


def stop(name):
    p = procs.pop(name, None)
    if p is None or p.poll() is not None:
        return
    p.send_signal(signal.SIGINT)
    try:
        p.wait(5)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()


@atexit.register
def stop_all():
    for n in list(procs):
        stop(n)


def req(d, addr=ADDR, timeout=60):
    return arm_cli.request(d, addr, timeout)


def cli(*a, addr=ADDR):
    t0 = time.monotonic()
    r = subprocess.run([PY, os.path.join(HERE, 'arm_cli.py'), '--addr', addr, '--json'] + list(a),
                       env=ENV, capture_output=True, text=True)
    wall = time.monotonic() - t0
    try:
        return r.returncode, json.loads(r.stdout.strip().splitlines()[-1]), wall
    except (ValueError, IndexError):
        return r.returncode, {'raw': r.stdout + r.stderr}, wall


def rx():
    with open(os.path.join(LOG, 'fake.log')) as f:
        return sum(1 for line in f if line.startswith('RX '))


def check(name, ok, detail=''):
    checks.append((name, bool(ok), detail))
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


def wait_for(fn, timeout=10.0, dt=0.2):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        try:
            v = fn()
            if v:
                return v
        except (OSError, ValueError):
            pass
        time.sleep(dt)
    return None


def start_fake(**extra):
    stop('fake')
    start('fake', [PY, 'fake_arm_controller.py'], **extra)
    ok = wait_for(lambda: (lambda s: s['src'] == ('joint_states' if extra.get('FAKE_NO_CS') else 'controller_state')
                           and s['arm_subscribers'] and s['state_age_s'] < 0.2)(req({'cmd': 'status'})), 15)
    if not ok:
        raise SystemExit('가짜 팔/데몬 상태가 안 들어옴 (로그 %s)' % LOG)


def home():
    r = req({'cmd': 'run', 'seq': 'A 1.0 %s | G 0.55 0' % HOME_Q})
    assert r['ok'], r


SAMPLER = r'''
import sys, time, rclpy
from control_msgs.msg import JointTrajectoryControllerState
rclpy.init(); n = rclpy.create_node('check_ref_sampler'); f = open(sys.argv[1], 'w', buffering=1)
def cb(m):
    if 'gripper_joint_1' in m.joint_names:
        k = list(m.joint_names).index('gripper_joint_1')
        f.write('%.4f %.4f %.4f\n' % (time.monotonic(), m.reference.positions[k], m.feedback.positions[k]))
n.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', cb, 50)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
'''


# ROS MCP/rosbridge 흉내: /ts/arm/run·stop 에 발행하고 /ts/arm/result·status 를 파일에 적는 노드 (stdin: "run <json>" / "stop")
ROSCLI = r'''
import json, sys, threading, time, rclpy
from std_msgs.msg import Empty, String
rclpy.init(); n = rclpy.create_node('check_ros_client'); f = open(sys.argv[1], 'w', buffering=1)
pr = n.create_publisher(String, '/ts/arm/run', 10); ps = n.create_publisher(Empty, '/ts/arm/stop', 10)
def rec(kind):
    return lambda m: f.write(json.dumps({'t': time.monotonic(), 'k': kind, 'd': json.loads(m.data)}, ensure_ascii=False) + '\n')
n.create_subscription(String, '/ts/arm/result', rec('result'), 10)
n.create_subscription(String, '/ts/arm/status', rec('status'), 10)
n.create_subscription(String, '/ts/arm/events', rec('event'), 50)
def stdin():
    for line in sys.stdin:
        cmd, _, arg = line.strip().partition(' ')
        if cmd == 'run':
            pr.publish(String(data=arg))
        elif cmd == 'stop':
            ps.publish(Empty())
        f.write(json.dumps({'t': time.monotonic(), 'k': 'sent', 'd': cmd}) + '\n')
threading.Thread(target=stdin, daemon=True).start()
while pr.get_subscription_count() == 0 or ps.get_subscription_count() == 0:
    rclpy.spin_once(n, timeout_sec=0.1)
f.write(json.dumps({'t': time.monotonic(), 'k': 'ready'}) + '\n')
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
'''


def ros_lines(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def ros_result(path, rid, timeout=30):
    return wait_for(lambda: next((x['d'] for x in ros_lines(path) if x['k'] == 'result' and x['d'].get('id') == rid), None),
                    timeout, 0.05)


def ref_samples(path):
    """[(monotonic t, 그리퍼 명령 reference, 그리퍼 실제)] — 가짜 팔 controller_state (CLOCK_MONOTONIC 은 프로세스끼리 같다)"""
    with open(path) as f:
        return [tuple(float(v) for v in line.split()) for line in f if len(line.split()) == 3]


def last_rx():
    with open(os.path.join(LOG, 'fake.log')) as f:
        lines = [line for line in f if line.startswith('RX ')]
    return lines[-1] if lines else ''


def step_line(st):
    if st['op'] == 'A':
        e = st.get('err') or {}
        return 'A 궤적 %.2f s → %.2f s, 최대 오차 %s' % (
            st['t_traj'], st['elapsed_s'], ', '.join('%s %.3f' % (j[-1], e[j]) for j in sorted(e)))
    if st['op'] == 'G':
        return 'G %.2f → %s (%s) %.2f s' % (st['target'], st.get('g'), st.get('reason', st.get('why')), st['elapsed_s'])
    if st['op'] == 'C':
        return 'C %s >= %s %s' % (st.get('g'), st.get('min'), 'OK' if st['ok'] else 'FAIL')
    return '%s %.2f s' % (st['op'], st['elapsed_s'])


def main():
    try:
        import rclpy  # noqa: F401
    except ImportError:
        raise SystemExit('ROS 2 Jazzy 를 먼저 source 하세요 (source /opt/ros/jazzy/setup.bash)')
    print('로그: %s  (ROS_DOMAIN_ID=%s)' % (LOG, ENV['ROS_DOMAIN_ID']), flush=True)
    start('daemon', [PY, 'arm_daemon.py'])
    start_fake()
    if os.environ.get('CHECK_ONLY') == '14':   # traj 시험만 (약 6분)
        traj_tests()
        return summary()

    # ---- 1. 묶음 정상 완료
    home()
    r = r1 = req({'cmd': 'run', 'seq': BUNDLE})
    check('1 묶음 (팔 3 + 그리퍼 2 + 쥠 확인) 정상 완료', r['ok'] and r['code'] == 0 and len(r['steps']) == 6,
          '전체 %.2f s' % r.get('total_s', 0))
    report['1_steps'] = [step_line(s) for s in r['steps']]
    for s in report['1_steps']:
        print('      ' + s)

    # ---- 2. 예전 방식 vs 도착 판정
    times = {'old': [], 'old_check': [], 'new15': [], 'new10': []}
    for _ in range(2):
        home()
        t0 = time.monotonic()
        p = subprocess.run([PY, 'arm_seq.py', BUNDLE], env=ENV, cwd=HERE, capture_output=True, text=True)
        times['old'].append(time.monotonic() - t0)
        if p.returncode != 0:
            print(p.stdout, p.stderr)
        t0 = time.monotonic()
        subprocess.run(['ros2', 'topic', 'echo', '--once', '/joint_states'], env=ENV, capture_output=True, timeout=30)
        times['old_check'].append(time.monotonic() - t0)
        home()
        code, r, wall = cli('run', BUNDLE)
        times['new15'].append(wall)
        assert code == 0, r
        home()
        code, r, wall = cli('run', BUNDLE, '--scale', '1.0')
        times['new10'].append(wall)
        assert code == 0, r
    m = {k: statistics.mean(v) for k, v in times.items()}
    report['2_times'] = {k: [round(x, 2) for x in v] for k, v in times.items()}
    print('      예전: arm_seq.py %.2f s + 확인 echo %.2f s = %.2f s | 데몬 ×1.5: %.2f s | 데몬 ×1.0: %.2f s (궤적 합 ×1.5 = 10.0 s)'
          % (m['old'], m['old_check'], m['old'] + m['old_check'], m['new15'], m['new10']))
    check('2 도착 판정이 예전 방식보다 빠름 (같은 ×1.5)', m['new15'] < m['old'] + m['old_check'],
          '%.2f s vs %.2f s' % (m['new15'], m['old'] + m['old_check']))

    # ---- 3. 왕복 시간
    rt = []
    for _ in range(20):
        t0 = time.monotonic()
        req({'cmd': 'status'})
        rt.append((time.monotonic() - t0) * 1000)
    rp = [cli('status')[2] * 1000 for _ in range(10)]
    rr = []
    for _ in range(10):
        t0 = time.monotonic()
        req({'cmd': 'run', 'seq': 'M ping'})
        rr.append((time.monotonic() - t0) * 1000)
    rrp = [cli('run', 'M ping')[2] * 1000 for _ in range(10)]
    report['3_rtt_ms'] = {'status_socket': [round(statistics.median(rt), 1), round(max(rt), 1)],
                          'status_cli_process': [round(statistics.median(rp), 1), round(max(rp), 1)],
                          'run_M_socket': [round(statistics.median(rr), 1), round(max(rr), 1)],
                          'run_M_cli_process': [round(statistics.median(rrp), 1), round(max(rrp), 1)]}
    print('      왕복 (중앙값/최대 ms): %s' % report['3_rtt_ms'])
    check('3 클라이언트 왕복 (arm_cli.py 프로세스 status) < 200 ms', statistics.median(rp) < 200,
          '%.0f ms' % statistics.median(rp))

    # ---- 4. 손목 덜 감 → 기본 허용 오차로 도착, 허용 오차를 줄이면 시간 초과로 멈춤
    e4 = [s['err']['joint4'] for s in r1['steps'] if s['op'] == 'A']
    check('4a 손목 0.12 덜 감 + 기본 허용 오차 0.18 → 도착', all(0.08 < e < 0.18 for e in e4),
          'joint4 오차 %s' % [round(e, 3) for e in e4])
    home()
    n0 = rx()
    code, r, wall = cli('run', 'A 1.5 [0.3,-0.3,0.2,0.6,0.0] | A 1.0 %s' % HOME_Q, '--tol', '0.05,0.05,0.05,0.05,0.05')
    time.sleep(0.3)
    s1 = r['steps'][0]
    check('4b 허용 오차 0.05 → 1단계 시간 초과 실패, 2단계 안 보냄 (궤적 + 유지 = 2개만)',
          code == 3 and r['fail']['step'] == 1 and len(r['steps']) == 1 and s1.get('timeout') and rx() - n0 == 2,
          '%.2f s (궤적 2.25 + 여유 1.5), 보낸 궤적 %d, 이유: %s' % (s1['elapsed_s'], rx() - n0, s1.get('why')))

    # ---- 5. 0 메시지 섞임: controller_state 를 끄고 joint_states 만 (3번째마다 전부 0)
    start_fake(FAKE_NO_CS='1', FAKE_ZERO_EVERY='3')
    z0 = req({'cmd': 'status'})['zero_msgs_dropped']
    r = req({'cmd': 'run', 'seq': 'A 1.5 [0.4,-0.4,0.3,0.5,0.0] | A 2.0 [0.0,0.0,0.0,0.0,0.0] | G 0.60 0 | C 0.35'})
    st = req({'cmd': 'status'})
    e_up = r['steps'][1].get('err', {})
    check('5 0 메시지가 섞여도 오판 없음 (joint_states 만, 세우기 [0,0,0,0,0] 포함)',
          r['ok'] and r['src'] == 'joint_states' and st['zero_msgs_dropped'] > z0 and e_up.get('joint4', 0) > 0.05,
          '버린 0 메시지 %d개, 세우기 끝 joint4 실제 오차 %.3f (0 메시지를 썼다면 0.000)' % (
              st['zero_msgs_dropped'] - z0, e_up.get('joint4', 0)))
    start_fake()

    # ---- 6. 잠금
    home()
    start('other_pub', [PY, '-c', "import rclpy; from trajectory_msgs.msg import JointTrajectory; rclpy.init(); "
                        "n = rclpy.create_node('other_teleop'); n.create_publisher(JointTrajectory, '/leader/joint_trajectory', 10); "
                        "rclpy.spin(n)"])
    wait_for(lambda: req({'cmd': 'status'})['locked'], 10)
    n0 = rx()
    code, r, _ = cli('run', 'A 1.0 [0.2,-0.6,0.3,0.3,0.0]')
    check('6a 같은 팔 토픽에 다른 퍼블리셔 → run 거부, 아무것도 안 보냄', code == 2 and '퍼블리셔' in r.get('refused', '')
          and rx() == n0, r.get('refused', ''))
    stop('other_pub')
    wait_for(lambda: not req({'cmd': 'status'})['locked'], 15)
    start('bt_srv', [PY, '-c', "import rclpy; from std_srvs.srv import Trigger; rclpy.init(); n = rclpy.create_node('fake_bt_arm'); "
                     "n.create_service(Trigger, '/ts/fold_arm', lambda q, r: r); rclpy.spin(n)"])
    wait_for(lambda: req({'cmd': 'status'})['locked'], 10)
    code, r, _ = cli('run', 'A 1.0 [0.2,-0.6,0.3,0.3,0.0]')
    check('6b BT 팔 서비스(/ts/fold_arm) 가 보임 → run 거부', code == 2 and '/ts/fold_arm' in r.get('refused', ''),
          r.get('refused', ''))
    stop('bt_srv')
    unlocked = wait_for(lambda: not req({'cmd': 'status'})['locked'], 15)
    code, r, _ = cli('run', 'A 1.0 %s' % HOME_Q)
    check('6c 잠금 원인이 사라지면 다시 run 됨', unlocked and code == 0)

    # ---- 7. stop / 연결 끊김 / disable
    home()
    p = subprocess.Popen([PY, os.path.join(HERE, 'arm_cli.py'), '--addr', ADDR, '--json', 'run', 'A 6.0 [0.8,-0.2,0.4,0.2,0.0]'],
                         env=ENV, stdout=subprocess.PIPE, text=True)
    time.sleep(2.5)
    t0 = time.monotonic()
    req({'cmd': 'stop'})
    stop_ms = (time.monotonic() - t0) * 1000
    out, _ = p.communicate(10)
    r = json.loads(out.strip().splitlines()[-1])
    time.sleep(0.5)
    q1 = req({'cmd': 'status'})['q']
    time.sleep(1.5)
    q2 = req({'cmd': 'status'})['q']
    drift = max(abs(a - b) for a, b in zip(q1, q2))
    check('7a stop 이 동작 중 멈춤 (run 결과 code 4, 그 뒤 안 움직임, 목표 joint1 0.8 에 못 감)',
          p.returncode == 4 and r['code'] == 4 and drift < 0.02 and abs(q1[0] - 0.8) > 0.2,
          'stop 왕복 %.0f ms, 멈춘 joint1 %.3f, 1.5 s 동안 변화 %.4f' % (stop_ms, q1[0], drift))
    home()
    p = subprocess.Popen([PY, os.path.join(HERE, 'arm_cli.py'), '--addr', ADDR, 'run', 'A 6.0 [0.8,-0.2,0.4,0.2,0.0]'],
                         env=ENV, stdout=subprocess.DEVNULL)
    time.sleep(2.0)
    p.kill()
    p.wait()
    time.sleep(0.8)
    st = req({'cmd': 'status'})
    q1 = st['q']
    time.sleep(1.0)
    drift = max(abs(a - b) for a, b in zip(q1, req({'cmd': 'status'})['q']))
    check('7b 클라이언트가 죽으면 (ssh 끊김) 데몬이 멈춤', not st['busy'] and st['last_result']['code'] == 4 and drift < 0.02,
          'last_result %s, 변화 %.4f' % (st['last_result'], drift))
    req({'cmd': 'disable'})
    c1, r1, _ = cli('run', 'M x')
    req({'cmd': 'enable'})
    c2, _, _ = cli('run', 'M x')
    check('7c disable → run 거부, enable → 다시 됨', c1 == 2 and c2 == 0, r1.get('refused', ''))

    # ---- 8. DRY_RUN + 한계 밖 거부
    home()
    start('daemon_dry', [PY, 'arm_daemon.py'], DRY_RUN='1', ARMD_LISTEN=DRY_ADDR, ARMD_NODE_NAME='arm_daemon_dry',
          ARMD_ROS_ENTRY='0')
    wait_for(lambda: req({'cmd': 'status'}, DRY_ADDR)['src'], 10)
    time.sleep(1.0)
    n0 = rx()
    code, r, wall = cli('run', BUNDLE, addr=DRY_ADDR)
    time.sleep(0.5)
    st = req({'cmd': 'status'})
    check('8 DRY_RUN 은 아무것도 안 보냄 (가짜 팔이 받은 궤적 0, 퍼블리셔도 없음 → 진짜 데몬 잠금 안 걸림)',
          code == 0 and r['dry'] and rx() == n0 and not st['locked'] and req({'cmd': 'status'}, DRY_ADDR)['arm_subscribers'] is None,
          '%.2f s, 받은 궤적 %d, code %s, dry %s, 진짜 데몬 잠금 %r, dry 의 arm_subscribers %r' % (
              wall, rx() - n0, code, r.get('dry'), st.get('locked'), req({'cmd': 'status'}, DRY_ADDR).get('arm_subscribers')))
    stop('daemon_dry')
    n0 = rx()
    code, r, _ = cli('run', 'A 1.0 %s | A 1.0 [3.0,0,0,0,0]' % HOME_Q)
    check('9 묶음 안에 한계 밖 자세 → 묶음 전체 거부 (첫 단계도 안 보냄)', code == 2 and rx() == n0, r.get('refused', ''))

    # ---- 11. 그리퍼 닫기가 물건에 막혀 일찍 넘어간 뒤 들기: 그리퍼 '명령' 이 닫기 목표 -0.14 로 남아야 한다
    #      (예전: 들기 궤적에 팔 5관절만 → JTC 가 그리퍼를 그 순간 보간값 +0.15 근처로 채움 → 실물은 느슨하게 쥠)
    home()
    sp = os.path.join(LOG, 'ref11.txt')
    start('sampler', [PY, '-c', SAMPLER, sp])
    wait_for(lambda: os.path.exists(sp) and ref_samples(sp), 15)
    r = req({'cmd': 'run', 'seq': 'G 0.60 0 | G -0.14 1.0 | C 0.35 | A 1.5 [0.0,-0.3,0.2,0.3,0.0]'})
    t_end = time.monotonic()
    time.sleep(0.5)
    g2, a4 = r['steps'][1], r['steps'][3]
    t_a = t_end - a4['elapsed_s']                      # 들기 궤적을 보낸 시각 (근사)
    lift = [x for x in ref_samples(sp) if x[0] > t_a + 0.35]
    late = [x for x in ref_samples(sp) if x[0] > t_end]
    rx11 = last_rx()
    check('11a 닫기 막힘(일찍 끝남) → 들기 동안·뒤에도 그리퍼 명령 -0.14 유지',
          r['ok'] and '멈춤' in g2.get('reason', '') and g2['elapsed_s'] < g2['t_traj'] and a4.get('grip_hold') == -0.14
          and 'gripper_joint_1' in rx11 and 'gripper_joint_1=-0.140' in rx11
          and lift and max(x[1] for x in lift) < -0.13 and late and abs(late[-1][1] + 0.14) < 0.005,
          'G 막힘 %.2f s (궤적 %.2f s), 들기 시작 0.35 s 뒤부터 명령 최대 %.3f, 끝 명령 %.3f / 실제 %.3f' % (
              g2['elapsed_s'], g2['t_traj'], max(x[1] for x in lift) if lift else float('nan'),
              late[-1][1] if late else float('nan'), late[-1][2] if late else float('nan')))
    report['11_lift'] = {'g_step': step_line(g2), 'rx': rx11.strip()}
    req({'cmd': 'stop'})
    time.sleep(0.8)
    rx11b, late = last_rx(), ref_samples(sp)
    check('11b stop 의 자세 유지 궤적에도 그리퍼 명령 -0.14', 'gripper_joint_1=-0.140' in rx11b and abs(late[-1][1] + 0.14) < 0.005,
          rx11b.strip()[-60:])
    stop('sampler')
    home()

    # ---- 12. ROS 입구 (/ts/arm/run·stop·result·status) — ROS MCP 가 rosbridge 로 쓰는 길
    home()
    rp = os.path.join(LOG, 'ros12.jsonl')
    rc = subprocess.Popen([PY, '-c', ROSCLI, rp], env=ENV, stdin=subprocess.PIPE, text=True,
                          stdout=open(os.path.join(LOG, 'roscli.log'), 'a'), stderr=subprocess.STDOUT)
    procs['roscli'] = rc

    def rsend(line):
        rc.stdin.write(line + '\n')
        rc.stdin.flush()

    def rrun(rid, seq, **kw):
        rsend('run ' + json.dumps(dict(id=rid, seq=seq, **kw)))

    wait_for(lambda: any(x['k'] == 'ready' for x in ros_lines(rp)), 15)
    t0 = time.monotonic()
    rrun('r1', 'A 1.0 [0.2,-0.6,0.3,0.3,0.0] | G 0.55 0 | M done')
    r = ros_result(rp, 'r1')
    check('12a ROS run 성공 (/ts/arm/run → /ts/arm/result, 같은 경로·결과 형식), 접은 자세 아님 경고',
          r and r['ok'] and r['code'] == 0 and len(r['steps']) == 3 and r['why'] == '' and r['timeout_s'] > 1.5
          and any('접은 자세' in w for w in r['warnings']),
          '%.2f s, timeout_s %s, 예상 %s, 경고 %s' % (time.monotonic() - t0, r and r['timeout_s'], r and r['est_s'],
                                                  r and [w[:30] for w in r['warnings']]))
    rrun('r2', 'A 2.0 [%s]' % ','.join(str(v) for v in FOLD))
    r = ros_result(rp, 'r2')
    check('12b 접은 자세로 끝나면 경고 없음', r and r['ok'] and not r['warnings'], r and str(r['warnings']))
    st = [x for x in ros_lines(rp) if x['k'] == 'status']
    span = st[-1]['t'] - st[0]['t'] if len(st) > 1 else 0
    check('12c /ts/arm/status 약 5 Hz (busy, 잠금, 그리퍼 목표 포함)',
          len(st) >= 3 and 3.5 < (len(st) - 1) / span < 7.5 and all(k in st[-1]['d'] for k in ('busy', 'lock_reasons', 'grip_goal')),
          '%d 개 / %.1f s' % (len(st), span))
    home()
    rrun('r3', 'A 6.0 [0.8,-0.2,0.4,0.2,0.0]')
    wait_for(lambda: req({'cmd': 'status'})['busy'], 5, 0.05)
    rrun('r4', 'A 1.0 %s' % HOME_Q)
    r4 = ros_result(rp, 'r4', 10)
    n0 = rx()
    code, rs, _ = cli('run', 'M x')
    check('12d 실행 중 새 ROS run → busy 거부 (소켓 run 도 거부), 아무것도 안 보냄',
          r4 and r4['code'] == 2 and r4['why'].startswith('busy') and 'r3' in r4['why'] and code == 2 and rx() == n0,
          r4 and r4['why'])
    time.sleep(1.0)
    rsend('stop')
    r3 = ros_result(rp, 'r3', 10)
    time.sleep(0.5)
    q1 = req({'cmd': 'status'})['q']
    time.sleep(1.5)
    q2 = req({'cmd': 'status'})['q']
    drift = max(abs(a - b) for a, b in zip(q1, q2))
    check('12e /ts/arm/stop → 동작 중 멈춤 (code 4), 그 뒤 안 움직임',
          r3 and r3['code'] == 4 and 'stop (ROS)' in r3['why'] and drift < 0.02 and abs(q1[0] - 0.8) > 0.2,
          '%s, joint1 %.3f, 변화 %.4f' % (r3 and r3['why'], q1[0], drift))
    home()
    t0 = time.monotonic()
    rrun('r5', 'A 6.0 [0.8,-0.2,0.4,0.2,0.0]', timeout_s=2.0)
    r5 = ros_result(rp, 'r5', 15)
    el = time.monotonic() - t0
    time.sleep(0.5)
    q1 = req({'cmd': 'status'})['q']
    time.sleep(1.0)
    drift = max(abs(a - b) for a, b in zip(q1, req({'cmd': 'status'})['q']))
    check('12f timeout_s 2.0 (rosbridge 끊김 대비) 지나면 stop (code 4), 짧다는 경고',
          r5 and r5['code'] == 4 and '시간 제한' in r5['why'] and 1.9 < el < 3.0 and drift < 0.02
          and any('timeout_s' in w for w in r5['warnings']),
          '%.2f s, %s' % (el, r5 and r5['why']))
    rrun('r6', 'W 40')
    r6 = ros_result(rp, 'r6', 5)
    rsend('run {not json')
    bad = ros_result(rp, None, 5)
    check('12g 예상 시간이 상한 30 s 를 넘으면 거부, 깨진 JSON 은 거부 (데몬 안 죽음)',
          r6 and r6['code'] == 2 and '상한' in r6['why'] and bad and bad['code'] == 2 and req({'cmd': 'status'})['alive'],
          '%s / %s' % (r6 and r6['why'], bad and bad['why'][:40]))
    t0 = time.monotonic()
    p = subprocess.run(['ros2', 'topic', 'pub', '--once', '-w', '1', '/ts/arm/run', 'std_msgs/msg/String',
                        '{data: \'{"id": "cli1", "seq": "A 1.0 %s"}\'}' % HOME_Q], env=ENV, capture_output=True, text=True,
                       timeout=30)
    r = ros_result(rp, 'cli1', 15)
    check('12h 다른 프로세스(ros2 topic pub, rosbridge 처럼 JSON 문자열)로 보낸 run 도 동작', r and r['ok'],
          '%.2f s (ros2 CLI 시작 포함)' % (time.monotonic() - t0))
    stop('roscli')
    home()

    # ---- 13. 온도/오류 경보 (/dynamic_joint_states 의 Present Temperature, Hardware Error Status)
    al = req({'cmd': 'status'})['alarm']
    check('13a 경보 값이 안 오면 state=unknown, run 은 안 막음 (위 시험들이 그 상태로 통과)',
          al['state'] == 'unknown' and not al['reasons'], str({k: al[k] for k in ('state', 'temp_known')}))
    mf = os.path.join(LOG, 'motor13.txt')

    def motor(text):
        with open(mf, 'w') as f:
            f.write(text)

    def alarm_is(state):
        return wait_for(lambda: req({'cmd': 'status'})['alarm']['state'] == state, 8, 0.1)

    motor('')
    start_fake(FAKE_DJS='1', FAKE_MOTOR_FILE=mf)
    alarm_is('ok')
    al = req({'cmd': 'status'})['alarm']
    check('13b 값이 오면 state=ok, 온도 읽음, raw 65497 → -39 (부호 처리)',
          al['state'] == 'ok' and al['temp_c'].get('dxl12') == 30 and al['other'].get('dxl12', {}).get('Present Load') == -39,
          'dxl12 온도 %s, Present Load %s' % (al['temp_c'].get('dxl12'), al['other'].get('dxl12')))
    home()
    motor('dxl12 temp 50\n')
    warned = alarm_is('warn')
    al = req({'cmd': 'status'})['alarm']
    code, r, _ = cli('run', 'A 1.0 %s' % HOME_Q)
    check('13c0 온도 50 C (45~55) → 경고만 (state warn, warnings 에 dxl12 50), run 은 됨, temp_max_c 50',
          warned and 'dxl12 50' in ' '.join(al['warnings']) and al['temp_max_c'] == 50 and code == 0, str(al['warnings']))
    motor('dxl12 temp 58\n')
    alarm_is('alarm')
    n0 = rx()
    code, r, _ = cli('run', 'A 1.0 [0.2,-0.6,0.3,0.3,0.0]')
    check('13c 온도 58 C >= 55 → 새 run 이유와 함께 거부, 아무것도 안 보냄',
          code == 2 and '온도 경보' in r.get('refused', '') and 'dxl12 58' in r.get('refused', '') and rx() == n0,
          r.get('refused', ''))
    motor('dxl12 temp 53\n')
    time.sleep(1.0)
    still = req({'cmd': 'status'})['alarm']['state']
    motor('dxl12 temp 41\n')
    cleared = alarm_is('ok')
    code, r, _ = cli('run', 'A 1.0 %s' % HOME_Q)
    check('13d 53 C 는 아직 경보 (되풀이 방지 3 C), 52 C 이하로 식으면 풀리고 run 됨',
          still == 'alarm' and cleared and code == 0, '53 C: %s' % still)
    p = subprocess.Popen([PY, os.path.join(HERE, 'arm_cli.py'), '--addr', ADDR, '--json', 'run', 'A 6.0 [0.8,-0.2,0.4,0.2,0.0]'],
                         env=ENV, stdout=subprocess.PIPE, text=True)
    time.sleep(2.0)
    motor('dxl12 temp 56\n')
    out, _ = p.communicate(10)
    r = json.loads(out.strip().splitlines()[-1])
    time.sleep(0.5)
    q1 = req({'cmd': 'status'})['q']
    time.sleep(1.0)
    drift = max(abs(a - b) for a, b in zip(q1, req({'cmd': 'status'})['q']))
    check('13e 실행 중 온도가 넘으면 stop (code 4, 이유에 온도), 그 뒤 안 움직임',
          r['code'] == 4 and '온도 경보' in r['fail']['why'] and drift < 0.02 and abs(q1[0] - 0.8) > 0.2,
          '%s, 변화 %.4f' % (r['fail']['why'][:60], drift))
    motor('')
    alarm_is('ok')
    motor('dxl12 err 32\n')
    alarm_is('alarm')
    code, r, _ = cli('run', 'A 1.0 %s' % HOME_Q)
    ok1 = code == 2 and '0x20' in r.get('refused', '') and '과부하' in r.get('refused', '')
    motor('')
    cleared = alarm_is('ok')
    code2, _, _ = cli('run', 'A 1.0 %s' % HOME_Q)
    check('13f Hardware Error Status 0x20 (과부하) → 거부, 0 으로 돌아오면 다시 됨', ok1 and cleared and code2 == 0,
          r.get('refused', ''))
    stop('fake')
    stale = wait_for(lambda: req({'cmd': 'status'})['alarm']['state'] == 'unknown', 8, 0.2)
    check('13g 경보 값이 끊기면 (경보가 꺼져 있었으면) unknown 으로', stale)
    start_fake()

    # ---- 14. traj
    traj_tests()

    # ---- 10. 그리퍼 action 방식 (omx_f.launch.py: arm_controller 5관절 + GripperCommand 액션)
    stop('daemon')
    act = dict(RIO_ARM_TOPIC='/arm_controller/joint_trajectory', RIO_GRIPPER='action', ARMD_LISTEN='tcp:127.0.0.1:47879')
    start('daemon_action', [PY, 'arm_daemon.py'], **act)
    stop('fake')
    start('fake', [PY, 'fake_arm_controller.py'], FAKE_TOPIC='/arm_controller/joint_trajectory', FAKE_GRIPPER_ACTION='1')
    a10 = 'tcp:127.0.0.1:47879'
    wait_for(lambda: (lambda s: s['src'] == 'controller_state' and s['arm_subscribers'] and s['g'] is not None)(
        req({'cmd': 'status'}, a10)), 15)
    r = req({'cmd': 'run', 'seq': 'A 1.0 %s | G 0.60 0 | G 0.30 0 | C 0.35' % HOME_Q}, a10)
    check('10 그리퍼 action 방식 (/gripper_controller/gripper_cmd) 도 도착/멈춤 판정', r['ok'],
          ' | '.join(step_line(x) for x in r['steps']))
    r = req({'cmd': 'run', 'seq': 'A 1.0 [0.0,-0.3,0.2,0.3,0.0] | C 0.35'}, a10)
    with open(os.path.join(LOG, 'fake.log')) as f:
        flog = f.read()
    check('10b action 방식: 막힘으로 넘어가도 그리퍼 goal 을 취소하지 않음, 팔 궤적은 5관절만',
          r['ok'] and 'CANCEL' not in flog and 'gripper_joint_1' not in last_rx(), last_rx().strip()[:60])
    stop('daemon_action')

    return summary()


def summary():
    stop_all()
    with open(os.path.join(LOG, 'report.json'), 'w') as f:
        json.dump({'checks': checks, **report}, f, ensure_ascii=False, indent=1)
    n_ok = sum(1 for c in checks if c[1])
    print('SUMMARY: %d/%d PASS  (로그·report.json: %s)' % (n_ok, len(checks), LOG))
    return 0 if n_ok == len(checks) else 1


def near_fold(q, tol=0.25):
    return q is not None and all(abs(a - b) <= t for a, b, t in zip(q, FOLD, [0.2, 0.15, 0.15, tol, 0.3]))


MJPEG = r'''
import sys, time, http.server
jpg = open(sys.argv[1], 'rb').read()
class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while True:
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(jpg) + jpg + b'\r\n')
                time.sleep(1 / 30.)
        except OSError:
            pass
http.server.ThreadingHTTPServer(('127.0.0.1', int(sys.argv[2])), H).serve_forever()
'''


def traj_tests():
    """14: traj (관절값 목록 따라가기). 가짜 팔은 접은 자세에서 시작, 그리퍼 0.42 에서 물건에 막힘 (FAKE_OBJECT)."""
    def treq(d, timeout=200):
        return req(dict(d, cmd='traj'), timeout=timeout)

    def why(r):
        return r.get('refused') or (r.get('fail') or {}).get('why', '')

    # 14a 시퀀스 파일 검증 (ROS 없이): 모든 시퀀스가 접은 자세에서 시작해 한계·속도·점프·바닥/몸통 검사를 통과
    c = arm_traj.settings()
    bad, n, est = [], 0, {}
    for name, w, _ in arm_traj.check_all_presets(FOLD, c):
        if w:
            bad.append((name, w))
            continue
        for kw in ({'speed_scale': 1.0}, {'speed_scale': 0.3}, {'speed_scale': 0.3, 'put_back': False}, {'until': 'lift'},
                   {'dx': 0.01, 'dz': -0.01}, {'dz': 0.01}):
            n += 1
            try:
                p = arm_traj.plan(dict(kw, preset=name), FOLD, 0.55, FOLD, c, 0.70)
                if kw == {'speed_scale': 0.3}:
                    est[name] = p['est_s']
            except arm_traj.TrajRefused as e:
                bad.append((name, kw, str(e)))
    names = sorted(est)
    check('14a 시퀀스 파일 %d 개 × 변형 6 (속도 1.0/0.3, 안 되놓기, until lift, dx/dz 오프셋) 모두 검사 통과' % len(names),
          not bad and len(names) >= 8, '%d 계획, 0.3 예상 %s' % (n, {k: est[k] for k in names}) if not bad else str(bad[:3]))
    report['14_presets_est_s_at_0.3'] = est

    start_fake(FAKE_INIT=FOLD_INIT)
    n0 = rx()
    rs = [treq({'waypoints': [{'q': [0.0, -1.70, 1.67, 1.20, 0.0]}]}),
          treq({'waypoints': [{'q': FOLD, 'g': 0.9}]}),
          treq({'waypoints': [{'q': [1.4, -1.68, 1.67, 1.20, 0.0]}]}),
          treq({'waypoints': [{'q': [0.0, -1.68, 1.67, 1.20, 1.0], 't': 0.4}]}),
          treq({'waypoints': [{'q': [0.0, -1.0, 1.6, 1.5, 0.0]}]}),
          treq({'waypoints': [{'q': [1.57, 1.4, -0.3, 0.6, 0.0]}]}),
          treq({'waypoints': [{'q': FOLD}], 'speed_scale': 1.5}),
          treq({'waypoints': [{'q': [0.0, -1.2, 1.67, 1.20, 0.0]}], 'end': 'hold', 'hold_s': 11})]
    time.sleep(0.3)
    keys = ['joint2=-1.7000 outside', '그리퍼 0.900', '최대 점프', '속도', 'LIMO 몸통', '바닥', 'speed_scale', 'hold_s']
    okk = [r['code'] == 2 and k in why(r) for r, k in zip(rs, keys)]
    check('14b 실행 전 거부: 관절 한계(joint2 -1.70) · 그리퍼 0.9 · 점프 1.4 · 속도 2.5 rad/s · 몸통 · 바닥 · speed_scale 1.5 · hold_s 11, 아무것도 안 보냄',
          all(okk) and rx() == n0, ' | '.join(why(r)[:38] for r in rs) if not all(okk) else '보낸 궤적 %d' % (rx() - n0))

    # 14l 웨이포인트는 각각 괜찮지만 그 사이 보간 경로가 LIMO 앞 머리(카메라·라이다 덮개)를 지나감 → 거부 (limo_body.py 상자, 팔 전체)
    n0 = rx()
    fold_mid = [0.0 + (-0.51 - 0.0) / 2, (-1.68 - 0.05) / 2, (1.67 + 0.7) / 2, (1.20 + 1.22) / 2, 1.07 / 2]
    r_ok = None
    try:
        r_ok = arm_traj.plan({'waypoints': [{'q': fold_mid}, {'q': [-0.51, -0.05, 0.7, 1.22, 1.07]}]}, FOLD, 0.55, FOLD, c, 0.70)
    except arm_traj.TrajRefused as e:
        r_ok = str(e)
    r = treq({'waypoints': [{'q': fold_mid}, {'q': [-0.51, -0.05, 0.7, 1.22, 1.07]}, {'q': [0.21, 0.43, 0.51, 0.13, 0.51]}]})
    time.sleep(0.3)
    check('14l 몸통 관통 경로 거부: 웨이포인트 3개 각각은 통과하지만 2→3 보간 경로가 LIMO 앞 머리 보호 상자 안 → code 2, 아무것도 안 보냄',
          isinstance(r_ok, dict) and r['code'] == 2 and '중간' in why(r) and 'LIMO 몸통 보호 상자' in why(r) and rx() == n0,
          '앞 두 개만: %s / 셋: %s' % ('OK' if isinstance(r_ok, dict) else r_ok, why(r)[:120]))

    # 14m 매끄러운 궤적 (min-jerk / 5차 다항식). 계산: 위치만 보내면 JTC 선형 보간이라 웨이포인트에서 속도가 꺾임 → 얼마나 꺾였는지,
    # 새 궤적은 묶음 시작·끝 속도·가속 0, 웨이포인트에서 속도 연속, 보간된 실제 궤적의 최대 속도·가속이 한계 안인지
    kink_lin, worst, bad_m = 0.0, [0.0, 0.0], []
    for name in names:
        p = arm_traj.plan({'preset': name}, FOLD, 0.55, FOLD, c, 0.70)
        for st in [x for x in p['steps'] if x['kind'] == 'arm']:
            sm = st['smooth']
            pts, tt = [st['q0']] + st['qs'], [0.0] + st['times']
            sl = [[(b[j] - a[j]) / (t1 - t0) for j in range(5)] for a, b, t0, t1 in zip(pts, pts[1:], tt, tt[1:])]
            sl = [[0.0] * 5] + sl + [[0.0] * 5]
            kink_lin = max(kink_lin, max(abs(b[j] - a[j]) for a, b in zip(sl, sl[1:]) for j in range(5)))
            for t in tt[1:-1]:
                v0, v1 = sm.eval(t - 1e-6)[1], sm.eval(t + 1e-6)[1]
                if max(abs(x - y) for x, y in zip(v0, v1)) > 1e-3:
                    bad_m.append((name, '속도 끊김', t))
            for t in (0.0, sm.T):
                _, v, a = sm.eval(t)
                if max(map(abs, v + a)) > 1e-9:
                    bad_m.append((name, '끝 속도·가속 0 아님', t))
            vm, am, _, _ = sm.peaks()
            worst = [max(worst[0], max(x / float(y) for x, y in zip(vm, c['traj_vmax']))),
                     max(worst[1], max(x / float(y) for x, y in zip(am, c['traj_amax'])))]
    check('14m min-jerk 궤적 (시퀀스 %d 개): 묶음 시작·끝 속도·가속 0, 웨이포인트 속도 연속, 실제 궤적 최대 속도·가속 ≤ 한계' % len(names),
          not bad_m and worst[0] <= 1.0 + 1e-6 and worst[1] <= 1.0 + 1e-6,
          '위치만(선형)이면 웨이포인트 속도 꺾임 최대 %.2f rad/s → 새 궤적 0. 한계 대비 최대 속도 %.0f%%, 가속 %.0f%% %s' % (
              kink_lin, worst[0] * 100, worst[1] * 100, bad_m[:2] if bad_m else ''))
    report['14m'] = {'linear_kink_max_rad_s': round(kink_lin, 3), 'peak_v_ratio': round(worst[0], 3), 'peak_a_ratio': round(worst[1], 3)}

    # 14c 미리 만든 시퀀스 (컵 2, 쥐고 들기까지) → 잡음 true, 끝은 접기
    t0 = time.monotonic()
    n_c = rx()
    r = treq({'preset': 'cup_2', 'until': 'lift'})
    j = [x for x in r.get('judgements', []) if '닫은 뒤' in x['at']]
    q5 = [ln for ln in open(os.path.join(LOG, 'fake.log')) if ln.startswith('RX ')][n_c:]
    q5 = [ln for ln in q5 if "'joint1'" in ln]      # 팔 궤적만 (그리퍼만 보내는 G 는 위치만)
    check('14m2 데몬이 보낸 팔 궤적에 velocities·accelerations 가 들어감 (가짜 팔이 5차 다항식으로 따라감)',
          q5 and all('quintic=1' in ln for ln in q5), (q5[-1].strip()[-60:] if q5 else '없음'))
    check('14c 시퀀스 cup_2 (until lift) 실행 → 닫은 뒤 holding_object true (그리퍼 0.42), 끝 접은 자세',
          r['ok'] and j and j[-1]['holding_object'] is True and r['holding_object'] is True and r['fold']['done']
          and near_fold(r['q']), '%.1f s (예상 %.1f), 판정 %s, 접기 %s' % (
              time.monotonic() - t0, r.get('est_s', 0), [(x['at'][-8:], x['holding_object'], x['grip_pos']) for x in r.get('judgements', [])],
              r.get('fold')))
    report['14c'] = {k: r.get(k) for k in ('total_s', 'est_s', 'judgements', 'fold', 'q')}

    # 14d 시퀀스 전체 (되놓기 포함, 접시는 기준 없음 → null + 값 기록)
    t0 = time.monotonic()
    r = treq({'preset': 'plate_1'})
    check('14d 시퀀스 plate_1 전체 (보여주기·되놓기) → 접시는 판정 null (확인 필요) + 그리퍼 값 기록, 끝 접은 자세',
          r['ok'] and r['holding_object'] is None and r['grip_pos'] is not None and '확인 필요' in r['judgements'][0]['note']
          and near_fold(r['q']), '%.1f s (예상 %.1f), 판정 %d 번' % (time.monotonic() - t0, r.get('est_s', 0), len(r.get('judgements', []))))

    # 14e 빈손: 물건 없음 → 그리퍼 -0.14 까지 닫힘 → false
    start_fake(FAKE_INIT=FOLD_INIT, FAKE_OBJECT='')
    r = treq({'preset': 'cup_2', 'until': 'grasp'})
    check('14e 빈손 (물건 없음) → holding_object false, 끝 접기', r['ok'] and r['holding_object'] is False and near_fold(r['q']),
          '그리퍼 %s, %s' % (r.get('grip_pos'), r['judgements'][-1]['note'] if r.get('judgements') else ''))
    start_fake(FAKE_INIT=FOLD_INIT)

    # 14f 실행 중 stop → 멈춤 (code 4) → 지나온 길 거꾸로 → 접기
    import threading
    box = {}
    th = threading.Thread(target=lambda: box.update(r=treq({'preset': 'cup_1'})))
    th.start()
    time.sleep(5.0)
    q_stop = req({'cmd': 'status'})['q']
    req({'cmd': 'stop'})
    th.join(120)
    r = box.get('r', {})
    check('14f 실행 중 stop → code 4, 거꾸로 접기 (reverse) 로 접은 자세', r.get('code') == 4 and r['fold'].get('path') == 'reverse'
          and r['fold']['done'] and near_fold(r['q']), 'stop 때 q %s, 접기 %s' % (q_stop, r.get('fold')))

    # 14g stop 두 번 (0.5 s 안) → 접지 않고 그 자리
    box = {}
    th = threading.Thread(target=lambda: box.update(r=treq({'preset': 'cup_1'})))
    th.start()
    time.sleep(5.0)
    req({'cmd': 'stop'})
    time.sleep(0.15)
    req({'cmd': 'stop'})
    th.join(60)
    r = box.get('r', {})
    q1 = req({'cmd': 'status'})['q']
    time.sleep(1.0)
    drift = max(abs(a - b) for a, b in zip(q1, req({'cmd': 'status'})['q']))
    check('14g stop 두 번 → 접지 않고 그 자리 유지', r.get('code') == 4 and not r['fold']['done'] and drift < 0.02 and not near_fold(q1),
          '%s, 변화 %.4f' % (r.get('fold', {}).get('why'), drift))
    r = treq({'waypoints': [{'q': FOLD}]}) if not near_fold(q1) else {}
    # 그 자리에서 접기 (일반 traj 로): 큰 점프면 거부되므로 데몬이 만든 길을 쓰려고 stop → 다시 traj 대신 until 0 을 쓸 수 없어 run 으로
    if not r.get('ok'):
        req({'cmd': 'run', 'seq': 'A 4.0 [%s]' % ','.join(str(v) for v in FOLD)})

    # 14h 경보 중 거부, 실행 중 경보 → 멈추고 (경보 때문에 다시 멈추지 않고) 접기
    mf = os.path.join(LOG, 'motor14.txt')
    with open(mf, 'w') as f:
        f.write('dxl12 temp 58\n')
    start_fake(FAKE_INIT=FOLD_INIT, FAKE_DJS='1', FAKE_MOTOR_FILE=mf)
    wait_for(lambda: req({'cmd': 'status'})['alarm']['state'] == 'alarm', 8, 0.1)
    n0 = rx()
    r1 = treq({'preset': 'cup_2', 'until': 'lift'})
    ok1 = r1['code'] == 2 and '온도 경보' in why(r1) and rx() == n0
    with open(mf, 'w') as f:
        f.write('dxl12 temp 40\n')
    wait_for(lambda: req({'cmd': 'status'})['alarm']['state'] == 'ok', 8, 0.1)
    box = {}
    th = threading.Thread(target=lambda: box.update(r=treq({'preset': 'cup_2', 'until': 'lift'})))
    th.start()
    time.sleep(4.0)
    with open(mf, 'w') as f:
        f.write('dxl12 temp 57\n')
    th.join(90)
    r = box.get('r', {})
    check('14h 경보 중 traj 거부 (아무것도 안 보냄), 실행 중 57 C → 멈춤 (code 4) 후 접기 (경보 중에도 접기는 끝까지)',
          ok1 and r.get('code') == 4 and '온도 경보' in why(r) and r['fold']['done'] and near_fold(r['q']),
          '%s / %s / 접기 %s' % (why(r1)[:30], why(r)[:40], r.get('fold')))
    with open(mf, 'w') as f:
        f.write('')
    wait_for(lambda: req({'cmd': 'status'})['alarm']['state'] == 'ok', 8, 0.1)   # 켜진 경보는 새 값이 와야 풀림
    start_fake(FAKE_INIT=FOLD_INIT)

    # 14i end hold → hold_s 뒤 자동 접기
    t0 = time.monotonic()
    r = treq({'waypoints': [{'q': [0.0, -1.0, 1.2, 1.0, 0.0]}], 'end': 'hold', 'hold_s': 2.0})
    el = time.monotonic() - t0
    check('14i end hold, hold_s 2 → 2 s 기다린 뒤 자동 접기', r['ok'] and r['fold']['done'] and r['fold']['path'] == 'direct'
          and near_fold(r['q']) and el > 2.0 + r['fold']['t_s'], '%.1f s, 접기 %.1f s' % (el, r['fold']['t_s']))

    # 14j ROS /ts/arm/traj → /ts/arm/result, timeout_s 지나면 멈추고 접기
    rp = os.path.join(LOG, 'ros14.jsonl')
    rcli = ROSCLI.replace("'/ts/arm/run'", "'/ts/arm/traj'")
    rc = subprocess.Popen([PY, '-c', rcli, rp], env=ENV, stdin=subprocess.PIPE, text=True,
                          stdout=open(os.path.join(LOG, 'roscli14.log'), 'a'), stderr=subprocess.STDOUT)
    procs['roscli14'] = rc
    wait_for(lambda: any(x['k'] == 'ready' for x in ros_lines(rp)), 15)
    rc.stdin.write('run ' + json.dumps({'id': 't1', 'preset': 'spoon_1', 'until': 'grasp', 'speed_scale': 0.5}) + '\n')
    rc.stdin.flush()
    r = ros_result(rp, 't1', 90)
    ok1 = r and r['ok'] and r['kind'] == 'traj' and r['why'] == '' and r['fold']['done'] and r['timeout_s'] > r['est_s']
    rc.stdin.write('run ' + json.dumps({'id': 't2', 'preset': 'cup_1', 'timeout_s': 4.0}) + '\n')
    rc.stdin.flush()
    r2 = ros_result(rp, 't2', 90)
    lr = req({'cmd': 'status'})['last_result'] or {}
    check('14j ROS /ts/arm/traj → result (같은 id), timeout_s 4 → 멈추고 거꾸로 접기, status.last_result 에 id·why',
          ok1 and lr.get('id') == 't2' and '시간 제한' in (lr.get('why') or '') and r2 and r2['code'] == 4 and '시간 제한' in r2['why'] and r2['fold']['done'] and near_fold(r2['q']),
          't1 %.1f s (timeout %s), t2 %s / %s' % (r and r['total_s'], r and r['timeout_s'], r2 and r2['why'][:30], r2 and r2['fold']))

    # 14o arrive settled (임시책 A1·E3): 가짜 팔 손목이 0.12 덜 감 → 허용 오차 0.05 로는 도착이 안 나지만, 멈췄고 0.15 안이면 도착 + 처짐 기록
    qo = [0.2, -1.0, 1.2, 0.3, 0.0]     # 손목이 접은 자세(0.94)에서 0.6 넘게 움직여야 가짜 팔이 0.12 덜 감
    ro_tol = treq({'waypoints': [{'q': qo}], 'tol': [0.05] * 5, 'end': 'fold'})
    ro_set = treq({'waypoints': [{'q': qo}], 'tol': [0.05] * 5, 'end': 'fold', 'arrive': 'settled'})
    s0 = (ro_set.get('steps') or [{}])[0]
    check('14o arrive settled: 처짐(손목 0.12 덜 감)으로 tol 0.05 밖이어도 멈췄으면 도착 + steady_err 기록, 기본(tol)은 그대로 실패',
          ro_tol.get('code') == 3 and ro_set.get('ok') and s0.get('settled') and abs(abs((s0.get('steady_err') or {}).get('joint4', 0)) - 0.12) < 0.03,
          'tol: code %s / settled: ok %s, steady_err %s, %.1f s' % (ro_tol.get('code'), ro_set.get('ok'), s0.get('steady_err'), s0.get('elapsed_s') or 0))

    # 14p 앞 요청에서 쥔 채 끝났으면 다음 요청의 g_move (움직이며 열기) 를 받지 않고 서서 연다 (11/19 검토 #8)
    QA2, QB2 = [0.0, -1.0, 1.2, 1.0, 0.0], [0.3, -1.0, 1.2, 1.0, 0.0]
    rk = treq({'waypoints': [{'q': QA2, 'g': 0.6}, {'q': QA2, 'g': -0.14, 'grip_t': 1.0}], 'object': 'cup', 'end': 'fold'})   # 가짜 물건 0.42 에서 막힘 → 쥠
    rm1 = treq({'waypoints': [{'q': QA2}, {'q': QB2, 'g': 0.6, 'g_move': True}], 'end': 'fold'})
    rm2 = treq({'waypoints': [{'q': QA2}, {'q': QB2, 'g': 0.6, 'g_move': True}], 'end': 'fold'})
    ops = lambda r_: [x['op'] for x in (r_.get('steps') or [])]  # noqa: E731
    check('14p 쥔 채 끝난 뒤의 요청: 움직이며 열기를 안 받고 서서 엶 (G 단계 따로) → 연 뒤 요청은 다시 움직이며 엶',
          rk.get('holding_object') is True and 'G' in ops(rm1) and 'G' not in ops(rm2) and rm1.get('ok') and rm2.get('ok'),
          '쥠 %s, 다음 %s, 그다음 %s' % (rk.get('holding_object'), ops(rm1), ops(rm2)))

    # 14n 이어 받기 대기열 (임시책 C1) + 단계 이벤트 (C2) + 움직이며 그리퍼 열기 (g_move, E1), 11/19
    QA, QB = [0.0, -1.0, 1.2, 1.0, 0.0], [0.3, -1.0, 1.2, 1.0, 0.0]
    def tsend(d):
        rc.stdin.write('run ' + json.dumps(d) + '\n'); rc.stdin.flush()
    tsend({'id': 'c1', 'waypoints': [{'q': QA}, {'q': QB, 'g': 0.60, 'g_move': True}], 'end': 'hold', 'hold_s': 4.0, 'chain': True})
    time.sleep(0.6)                      # c1 이 아직 움직이는 중 (예전 데몬은 여기서 busy 거부)
    tsend({'id': 'c2', 'waypoints': [{'q': QA}], 'end': 'fold'})
    r1, r2 = ros_result(rp, 'c1', 60), ros_result(rp, 'c2', 60)
    evs = [x['d'] for x in ros_lines(rp) if x['k'] == 'event' and x['d'].get('id') == 'c1']
    phases = [e['phase'] for e in evs]
    check('14n1 움직이는 중에 보낸 다음 traj 를 받아 두었다가 hold 에서 바로 이어 감 (busy 거부 없음), 단계 이벤트 start→step→hold→end',
          r1 and r1['ok'] and r1.get('chained') and r2 and r2['ok'] and r2['fold']['done']
          and phases[:1] == ['start'] and 'step_end' in phases and 'hold' in phases and phases[-1:] == ['end']
          and not any(s_['op'] == 'G' for s_ in r1['steps']),
          'c1 chained %s, 단계 %s, c2 %s, 이벤트 %s' % (r1 and r1.get('chained'), r1 and [s_['op'] for s_ in r1['steps']],
                                                     r2 and r2.get('why'), phases))
    tsend({'id': 'c3', 'waypoints': [{'q': QB, 't': 3.0}, {'q': QA, 't': 3.0}], 'end': 'hold', 'hold_s': 4.0, 'chain': True})
    time.sleep(0.6)
    tsend({'id': 'c4', 'waypoints': [{'q': QB}], 'end': 'fold'})
    time.sleep(0.6)
    rc.stdin.write('stop\n'); rc.stdin.flush()
    r3, r4 = ros_result(rp, 'c3', 60), ros_result(rp, 'c4', 60)
    check('14n2 앞 traj 가 멈추면 받아 둔 다음 traj 는 실행하지 않고 그 id 로 거부 결과 (기다리는 쪽이 안다), 앞 traj 는 접음',
          r3 and r3['code'] == 4 and r3['fold']['done'] and r4 and r4['code'] == 2 and r4.get('chain_refused'),
          'c3 code %s, c4 %s' % (r3 and r3['code'], r4 and (r4.get('code'), r4.get('why', '')[:50])))
    stop('roscli14')

    # 14k 녹화: 가짜 MJPEG 서버 → record true → 프레임·행 → (있으면) LeRobot v2.1 변환
    jpg = os.path.join(LOG, 'frame.jpg')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'lavfi', '-i', 'testsrc=size=640x480', '-frames:v', '1', jpg], check=True)
    start('mjpeg', [PY, '-c', MJPEG, jpg, '47890'])
    stop('daemon')
    start('daemon', [PY, 'arm_daemon.py'], ARMD_REC_MJPEG_URL='http://127.0.0.1:47890/stream.mjpg',
          ARMD_REC_DIR=os.path.join(LOG, 'rec'))
    wait_for(lambda: req({'cmd': 'status'})['src'] == 'controller_state', 15)
    r = treq({'preset': 'chopsticks_1', 'until': 'grasp', 'record': True, 'task': 'pick up chopsticks'})
    rec = r.get('record') or {}
    conv = None
    venv = os.path.expanduser('~/lerobot-venv/bin/python')
    if rec.get('ok') and os.path.exists(venv):
        ds = os.path.join(LOG, 'ds14')
        p = subprocess.run([venv, '-I', os.path.join(HERE, 'rec_to_lerobot.py'), ds, rec['dir']], capture_output=True, text=True)
        info = json.load(open(os.path.join(ds, 'meta', 'info.json'))) if p.returncode == 0 else {}
        conv = (p.returncode == 0 and info.get('codebase_version') == 'v2.1' and info.get('total_frames') == rec['frames']
                and os.path.exists(os.path.join(ds, 'videos', 'chunk-000', 'observation.images.wrist', 'episode_000000.mp4')))
        if not conv:
            print(p.stdout[-500:], p.stderr[-500:])
    check('14k record true → 손목 영상 + follower 관절 + 보낸 명령 (controller reference) 녹화, LeRobot v2.1 로 변환',
          r['ok'] and rec.get('ok') and rec['frames'] > 30 * (r['total_s'] - 1.5) * 0.8 and conv is not False,
          '프레임 %s / %.1f s, 변환 %s' % (rec.get('frames'), r.get('total_s', 0), {None: '건너뜀 (lerobot-venv 없음)', True: 'OK'}.get(conv, 'FAIL')))
    stop('mjpeg')


if __name__ == '__main__':
    sys.exit(main())

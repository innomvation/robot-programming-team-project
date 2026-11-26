#!/usr/bin/env python3
"""BT 단계 /ts/phase 시험 + 실물 실행 스크립트가 흉내 서버를 켜지 않는지 시험 (11/26 리드). test_phase.sh 가 부른다. 약 40초.

A. 실물 실행 (limo/run_bt_limo.sh): 가짜 폴더 ($B) 를 만들어 mock_servers.py·main.py 자리에 표시만 남기는 대역을 두고 돌린다.
   ① 아무것도 안 붙이면 흉내 서버를 안 켠다  ② 예전 MOCK_ARM=1 도 무시한다  ③ MOCK=1 일 때만 켜고 큰 경고를 찍는다
   ④ 실물 실행은 TS_FURNITURE (시험 전용 places.yaml 서는 자리) 를 넘기지 않는다.
B. 단계 순서: 흉내 서버 + BT 로 1자리·컵 1개 주문을 돌리고 /ts/phase 를 (transient_local 로) 받아 적는다.
   기대: idle → drive → arm → drive → arm → drive → idle (식기함 서기 → 찾기·집기 → 자리 서기 → 놓기·접기 → 홈 → 끝).
   바뀔 때만 내야 하므로 같은 값이 연달아 오면 실패. 도중에 새로 붙은 구독자도 지금 단계를 바로 받아야 한다 (transient_local).
"""
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.realpath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, HERE)
results = []


def check(name, ok, detail=''):
    results.append(ok)
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


# ---------------------------------------------------------------- A. 실물 실행 스크립트 ----------------------------------------------
def make_fake_b(root):
    b = os.path.join(root, 'bt')
    for d in ('ws/install', 'ts_task_manager/config', 'ts_task_manager/scenarios/table_setting', 'ts_task_manager/scripts',
              'py_bt_ros/scenarios'):
        os.makedirs(os.path.join(b, d), exist_ok=True)
    shutil.copy(os.path.join(PKG, 'limo', 'run_bt_limo.sh'), b)
    shutil.copy(os.path.join(PKG, 'config', 'places.yaml'), os.path.join(b, 'ts_task_manager/config'))
    open(os.path.join(b, 'ws/install/setup.bash'), 'w').close()
    # 대역: 흉내 서버가 켜지면 표시 파일을 남긴다. BT (main.py) 는 받은 환경만 찍고 끝낸다
    with open(os.path.join(b, 'ts_task_manager/scripts/mock_servers.py'), 'w') as f:
        f.write('import os\nopen(os.environ["FAKE_MARK"], "w").write("mock started\\n")\n')
    with open(os.path.join(b, 'ts_task_manager/scripts/ts_arm_bt_bridge.py'), 'w') as f:
        f.write('import os\nopen(os.environ["FAKE_MARK"] + ".bridge", "w").write("ARM_OFF=%s\\n" % os.environ.get("ARM_OFF"))\n')
    with open(os.path.join(b, 'py_bt_ros/main.py'), 'w') as f:
        f.write('import os\nimport time\ntime.sleep(0.5)\nprint("FAKE_BT TS_FURNITURE=%s ARM_OFF=%s SKIP_PICK=%s" % ('
                'os.environ.get("TS_FURNITURE"), os.environ.get("ARM_OFF"), os.environ.get("SKIP_PICK")))\n')
    home = os.path.join(root, 'home')
    os.makedirs(os.path.join(home, '.config/ts_demo'), exist_ok=True)
    with open(os.path.join(home, '.config/ts_demo/poses.yaml'), 'w') as f:
        f.write('poses:\n  home: [0.1, 0.2, 0.0]\n')
    return b, home


def run_limo(b, home, extra):
    mark = os.path.join(b, 'mock.mark')
    for f in (mark, mark + '.bridge'):
        if os.path.exists(f):
            os.remove(f)
    env = {k: v for k, v in os.environ.items() if k not in ('MOCK', 'MOCK_ARM', 'TS_FURNITURE', 'ARM_OFF', 'SKIP_PICK')}
    env.update({'HOME': home, 'FAKE_MARK': mark, 'TS_FURNITURE': 'places'})   # 바깥에 남은 시험 값이 실물로 새지 않는지도 본다
    env.update(extra)
    p = subprocess.run(['bash', os.path.join(b, 'run_bt_limo.sh')], env=env, capture_output=True, text=True, timeout=60)
    time.sleep(1.0)       # 뒤로 띄운 흉내 서버 대역이 표시를 남길 시간
    run_limo.bridge = open(mark + '.bridge').read().strip() if os.path.exists(mark + '.bridge') else None
    return p.returncode, p.stdout + p.stderr, os.path.exists(mark)


def part_a():
    root = tempfile.mkdtemp(prefix='ts_phase_limo_')
    try:
        b, home = make_fake_b(root)
        rc, out, mock = run_limo(b, home, {})
        check('A1 기본 실행은 흉내 서버를 안 켬', rc == 0 and not mock and '흉내 팔 서버 안 켬' in out, f'rc={rc} mock={mock}')
        check('A4 실물 실행은 TS_FURNITURE 를 넘기지 않음', 'FAKE_BT TS_FURNITURE=None' in out, out.strip().splitlines()[-1:])
        check('A5 기본 실행은 진짜 팔 다리를 켜고 모드를 찍음', run_limo.bridge == 'ARM_OFF=0' and '=== BT 팔 모드: 진짜 팔' in out,
              f'bridge={run_limo.bridge}')
        rc, out, mock = run_limo(b, home, {'ARM_OFF': '1'})
        check('A6 ARM_OFF=1 은 흉내 서버 없이 다리·BT 에 팔 끔을 넘김', rc == 0 and not mock and run_limo.bridge == 'ARM_OFF=1'
              and 'ARM_OFF=1' in out and '팔 끔' in out, f'rc={rc} mock={mock} bridge={run_limo.bridge}')
        rc, out, mock = run_limo(b, home, {'SKIP_PICK': '1'})
        check('A7 SKIP_PICK=1 은 다리를 켜고 BT 에 넘김', rc == 0 and not mock and run_limo.bridge is not None
              and 'SKIP_PICK=1' in out and '집기·놓기 건너뜀' in out, f'rc={rc} bridge={run_limo.bridge}')
        rc, out, mock = run_limo(b, home, {'MOCK_ARM': '1'})
        check('A2 예전 MOCK_ARM=1 은 무시', rc == 0 and not mock and '무시' in out, f'rc={rc} mock={mock}')
        rc, out, mock = run_limo(b, home, {'MOCK': '1'})
        check('A3 MOCK=1 일 때만 켜고 크게 경고', rc == 0 and mock and '###  MOCK=1' in out, f'rc={rc} mock={mock}')
        check('A8 MOCK=1 이면 진짜 팔 다리는 안 켬 (같은 이름을 둘이 띄우지 않음)', run_limo.bridge is None, f'bridge={run_limo.bridge}')
        if not all(results):
            print(out)
    finally:
        shutil.rmtree(root, ignore_errors=True)


# ---------------------------------------------------------------- B. 단계 순서 -------------------------------------------------------
def part_b():
    os.environ.setdefault('ROS_DOMAIN_ID', '77')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    import bt_test_cases as T

    rclpy.init()
    node = rclpy.create_node('ts_phase_test')
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    seq, late = [], []
    node.create_subscription(String, '/ts/phase', lambda m: seq.append(m.data), qos)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            ex.spin_once(timeout_sec=0.05)
    th = threading.Thread(target=spin, daemon=True)
    th.start()

    def late_join():
        # 주문 도중 (단계가 셋 넘게 바뀐 뒤) 새 구독자를 붙인다 → 지금 단계를 바로 받아야 한다
        t_end = time.monotonic() + 120
        while len(seq) < 3 and time.monotonic() < t_end:
            time.sleep(0.05)
        late.append(('now', seq[-1] if seq else None))
        node.create_subscription(String, '/ts/phase', lambda m: late.append(('got', m.data)), qos)
    lj = threading.Thread(target=late_join, daemon=True)
    lj.start()

    run = T.run_case('phase', 'one_item', {'TS_ITEMS': 'cup'}, table=1, seats=1, timeout=120)
    time.sleep(0.5)
    stop.set()
    th.join(timeout=2)
    expected = ['idle', 'drive', 'arm', 'drive', 'arm', 'drive', 'idle']
    rec = run.record or {}
    check('B0 주문 끝 (1자리 컵 1개 성공)', bool(run.done_line()) and rec.get('done') == 1, run.done_line()[:80])
    check('B1 단계 순서', seq == expected, ' → '.join(seq))
    check('B2 바뀔 때만 냄 (연달아 같은 값 없음)', all(a != b for a, b in zip(seq, seq[1:])), str(seq))
    now = [v for k, v in late if k == 'now']
    got = [v for k, v in late if k == 'got']
    check('B3 도중에 붙은 구독자가 지금 단계를 바로 받음 (transient_local)', bool(got) and bool(now) and got[0] in seq[2:],
          f'붙을 때 {now} 처음 받은 값 {got[:1]}')
    # 단계와 실제 동작이 맞나: 팔 동작 (find/pick/place/fold) 은 arm 동안, 주행 (nav/dock/spin) 은 drive 동안 시작했나
    bt_phase = [(t, x.split(': ')[-1]) for t, x in run.bt if x.startswith('단계 /ts/phase:')]
    bad = []
    for kind, _gid, t, _ in [(e[1], e[2], e[3], e[4]) for e in run.starts()]:
        before = [p for tp, p in bt_phase if tp <= t + 0.05]
        want = 'arm' if kind in ('find', 'pick', 'place', 'fold', 'carry') else 'drive'
        if not before or before[-1] != want:
            bad.append(f'{kind}@{t:.2f}:{before[-1] if before else None}')
    check('B4 동작마다 맞는 단계에서 시작', not bad and bool(run.starts()), ', '.join(bad[:5]))
    node.destroy_node()
    rclpy.try_shutdown()


def main():
    print('== A. 실물 실행 스크립트 (run_bt_limo.sh) ==', flush=True)
    part_a()
    print('== B. /ts/phase 단계 순서 (흉내 서버 + BT, 1자리 컵) ==', flush=True)
    part_b()
    n = sum(results)
    print(f'\n결과: {n}/{len(results)} 통과')
    return 0 if n == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())

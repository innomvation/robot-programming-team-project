#!/usr/bin/env python3
"""BT + 진짜 팔 다리 (ts_arm_bt_bridge.py) + 가짜 팔 (fake_arm_daemon.py, 진짜 팔 JSON 약속) 시험. test_bridge.sh 가 부른다. 약 2분.
주행 (Nav2·도킹) 만 흉내 서버 (MOCK_ONLY=nav,dock,spin,clear) 가 맡고, 찾기·집기·놓기·접기는 다리 → 가짜 팔로 간다.

시나리오:
  one_item   컵 1개 끝까지: scan → get (scan 이 고른 object_id) → place (x·y·yaw) 순서, 팔이 일하는 중에 명령 없음, 주행과 팔이 겹치지 않음
  alarm_pick 집기 중간 경보: 다리가 /ts/arm/stop 을 보내고 ERR_ARM_ALARM, BT 는 팔 정리 실패 → 안전 잠금, 경보 뒤 주행·팔 명령 없음
  busy_wait  scan 결과 뒤에도 팔이 3 s busy: 다리가 기다렸다가 get 을 보냄 (일하는 중에 보내지 않음), 컵 성공
  pick_skip  SKIP_PICK=1: scan 은 하고 get·place 는 안 보냄, 식탁 도킹·홈까지 가고 "건너뜀 1개"
  arm_off    ARM_OFF=1: 팔에 아무 요청도 안 감, 식탁 도킹·홈까지
  place_unreachable  손목 노드 IK 가 놓을 점을 거부: ERR_UNREACHABLE, 그리퍼 안 엶, 쥔 채 다시 집지 않음
  alarm_place 놓기 중간 경보: /ts/arm/stop, ERR_ARM_ALARM, 안전 잠금, 경보 뒤 동작 없음
  park_only  PLACE_MODE=park_only (2개 주문): 하나만 집고 자리 옆 주차까지, place 안 보냄, 남은 작업 뺌, 다음 주문은 거절
사용: test_bridge.py [시나리오 ...]. 로그: $TS_TEST_DIR/bridge/<시나리오>/{bt,mock,arm,bridge}.log (기본 /tmp/ts_bt_tests)
"""
import os
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from bt_test_cases import Run  # noqa: E402

BASE = os.environ.get('TS_TEST_DIR', '/tmp/ts_bt_tests')
results = []


def check(name, ok, detail=''):
    results.append(ok)
    print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)


def run(name, env, seats=1, timeout=120, after=None, mid=None):
    d = os.path.join(BASE, 'bridge', name)
    os.makedirs(os.path.join(d, 'runs'), exist_ok=True)
    for f in ('bt.log', 'mock.log', 'arm.log', 'bridge.log', 'runs/runs.jsonl'):
        if os.path.exists(os.path.join(d, f)):
            os.remove(os.path.join(d, f))
    e = {k: v for k, v in os.environ.items() if k not in ('ARM_OFF', 'SKIP_PICK', 'TS_ARM_OFF', 'TS_PICK_SKIP', 'PLACE_MODE', 'TS_PLACE_MODE', 'TS_ITEMS')}
    e.update({'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '78'), 'MOCK_TIME': '0.15', 'FAKE_ARM_TIME': '0.15',
              'TS_LOG_DIR': os.path.join(d, 'runs'), 'PYTHONUNBUFFERED': '1', 'TS_FURNITURE': 'places', 'TS_ITEMS': 'cup',
              'MOCK_ONLY': 'nav,dock,spin,clear', 'FAKE_ARM_ODOM': '/fake_arm/odom',
              'TS_ARM_BRIDGE_CFG': '{"odom_topic": "/fake_arm/odom", "fold_min_t": 0.5, "stop_wait_s": 5.0}'})
    e.update({k: str(v) for k, v in env.items()})
    procs = []
    files = {k: open(os.path.join(d, k + '.log'), 'w') for k in ('mock', 'arm', 'bridge', 'bt')}
    try:
        for k, cmd in (('mock', [sys.executable, '-u', os.path.join(HERE, 'mock_servers.py')]),
                       ('arm', [sys.executable, '-u', os.path.join(HERE, 'fake_arm_daemon.py')]),
                       ('bridge', [sys.executable, '-u', os.path.join(HERE, 'ts_arm_bt_bridge.py')]),
                       ('bt', ['bash', os.path.join(HERE, 'run_bt.sh')])):
            procs.append(subprocess.Popen(cmd, env=e, stdout=files[k], stderr=subprocess.STDOUT))
        time.sleep(4)
        subprocess.run([sys.executable, os.path.join(HERE, 'order.py'), '1', str(seats)], env=e, check=True, stdout=subprocess.DEVNULL)
        if mid is not None:          # 주문 하는 중에 할 일 (지연 s, 함수(env))
            time.sleep(mid[0])
            mid[1](e)
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if 'MISSION_DONE' in open(os.path.join(d, 'bt.log'), encoding='utf-8', errors='replace').read() or procs[-1].poll() is not None:
                break
            time.sleep(0.5)
        time.sleep(1.5)          # 끝난 뒤 더 움직이는지 본다
        if after is not None:
            after(e)
        alive = procs[2].poll() is None
    finally:
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        for f in files.values():
            f.close()
    r = Run(d)
    arm = open(os.path.join(d, 'arm.log'), encoding='utf-8', errors='replace').read()
    r.arm_raw = arm
    r.bridge_raw = open(os.path.join(d, 'bridge.log'), encoding='utf-8', errors='replace').read()
    r.events += [(m.group(1), m.group(2), int(m.group(3)) + 100000, float(m.group(4)), m.group(5)) for m in
                 re.finditer(r'MOTION (\S+) (\w+)#(\d+) t=([\d.]+) ?(.*)$', arm, re.M)]
    r.reqs = re.findall(r'REQ (\w+) ', arm)
    r.req_lines = re.findall(r'REQ (\w+) (.*)$', arm, re.M)
    r.protocol = re.findall(r'PROTOCOL (.*)$', arm, re.M)
    r.bridge_alive = alive
    return r


def common(name, r):
    check(f'{name}: 끝까지 (MISSION_DONE)', bool(r.done_line()), r.done_line()[:160])
    check(f'{name}: 팔이 일하는 중·경보 중에 팔 명령 없음', not r.protocol, r.protocol[:3])
    check(f'{name}: 다리가 살아 있음', r.bridge_alive)
    check(f'{name}: 주행·팔 동작이 겹치지 않음', not r.overlaps(), r.overlaps()[:3])


def t_one_item():
    r = run('one_item', {})
    common('one_item', r)
    cmds = [c for c in r.reqs if c in ('scan', 'get', 'place')]
    check('one_item: scan → get → place 순서', cmds == ['scan', 'get', 'place'], cmds)
    get = next((x for c, x in r.req_lines if c == 'get'), '')
    place = next((x for c, x in r.req_lines if c == 'place'), '')
    scan = next((x for c, x in r.req_lines if c == 'scan'), '')
    check('one_item: scan 에 side, get 에 scan 이 고른 object_id (carry)', '"side": "left"' in scan and '"object_id": "paper_cup#1"' in get
          and '"mode": "carry"' in get, get[:120])
    check('one_item: place 에 x·y·yaw·z_top·side', all(f'"{k}"' in place for k in ('x', 'y', 'yaw', 'z_top', 'side', 'preset')), place[:160])
    check('one_item: 성공 1개', '성공 1개' in r.done_line() and '실패 0개' in r.done_line())


def t_alarm_pick():
    r = run('alarm_pick', {'FAKE_ARM_ALARM_DURING': 'get'})
    common('alarm_pick', r)
    check('alarm_pick: 다리가 /ts/arm/stop 을 보냄', 'STOP' in r.arm_raw and '/ts/arm/stop' in r.bridge_raw)
    check('alarm_pick: 집기 결과 ERR_ARM_ALARM (error_code 7)', r.has(r'집기 실패.*error_code 7'), r.lines('집기 실패')[:1])
    check('alarm_pick: 팔 정리 실패 → 안전 잠금, 중단', r.has('안전 잠금') and '중단' in r.done_line(), r.lines('안전 잠금')[:1])
    m = re.search(r'\[(\d+\.\d+)\].*경보 \(가짜\)', r.arm_raw)
    t_alarm = float(m.group(1)) if m else float('inf')
    after = [e for e in r.events if e[0] == '시작' and e[3] > t_alarm]
    check('alarm_pick: 경보 뒤 주행·팔 동작 시작 없음', m is not None and not after, [f'{e[1]}#{e[2]}' for e in after][:3])
    n_after = len(re.findall(r'REQ ', r.arm_raw[m.end():])) if m else -1
    check('alarm_pick: 경보 뒤 팔 요청 없음', n_after == 0, f'{n_after}개')


def t_busy_wait():
    r = run('busy_wait', {'FAKE_ARM_BUSY_AFTER_SCAN_S': '3'})
    common('busy_wait', r)
    check('busy_wait: 다리가 busy 를 보고 기다렸다 보냄', '끝날 때까지 기다림' in r.bridge_raw and '팔 일 끝남' in r.bridge_raw)
    check('busy_wait: 성공 1개', '성공 1개' in r.done_line())


def t_pick_skip():
    r = run('pick_skip', {'SKIP_PICK': '1'})
    common('pick_skip', r)
    check('pick_skip: scan 은 하고 get·place 는 안 보냄', 'scan' in r.reqs and 'get' not in r.reqs and 'place' not in r.reqs, r.reqs)
    check('pick_skip: 식탁 도킹까지 감', len(r.starts('dock')) >= 2, f'도킹 {len(r.starts("dock"))}번')
    check('pick_skip: 결과에 건너뜀 1개', '건너뜀 1개 (skip)' in r.done_line())
    check('pick_skip: 홈으로', r.has('이동: home') or r.has(r'GoTo\[home\]'), r.lines('home')[-1:])


def t_arm_off():
    r = run('arm_off', {'ARM_OFF': '1'})
    common('arm_off', r)
    check('arm_off: 팔에 요청이 하나도 안 감', not r.reqs, r.reqs)
    check('arm_off: 다리도 팔 끔', '팔 끔 (ARM_OFF)' in r.bridge_raw)
    check('arm_off: 식탁 도킹까지 감', len(r.starts('dock')) >= 2, f'도킹 {len(r.starts("dock"))}번')
    check('arm_off: 결과에 건너뜀 1개', '건너뜀 1개 (off)' in r.done_line())


def t_place_unreachable():
    r = run('place_unreachable', {'FAKE_ARM_PLACE_UNREACHABLE': '1'})
    common('place_unreachable', r)
    check('place_unreachable: 놓기 결과 ERR_UNREACHABLE (error_code 3), 쥔 채', r.has(r'놓기 실패, 아직 쥐고 있음.*error_code 3'),
          r.lines('놓기 실패')[:1])
    check('place_unreachable: 그리퍼를 연 적 없음 (가짜 팔 place 동작 없음)', not r.starts('place'), len(r.starts('place')))
    check('place_unreachable: 쥔 채 다시 집지 않음 (get 1번)', r.reqs.count('get') == 1, r.reqs)


def t_alarm_place():
    r = run('alarm_place', {'FAKE_ARM_ALARM_DURING': 'place'})
    common('alarm_place', r)
    check('alarm_place: /ts/arm/stop 과 ERR_ARM_ALARM (error_code 7)', '/ts/arm/stop' in r.bridge_raw and r.has(r'놓기 실패.*error_code 7'),
          r.lines('놓기 실패')[:1])
    check('alarm_place: 안전 잠금, 중단', r.has('안전 잠금') and '중단' in r.done_line())
    m = re.search(r'\[(\d+\.\d+)\].*경보 \(가짜\)', r.arm_raw)
    t_alarm = float(m.group(1)) if m else float('inf')
    after = [e for e in r.events if e[0] == '시작' and e[3] > t_alarm]
    check('alarm_place: 경보 뒤 주행·팔 동작 시작 없음', m is not None and not after, [f'{e[1]}#{e[2]}' for e in after][:3])


def t_park_only():
    def second_order(e):
        subprocess.run([sys.executable, os.path.join(HERE, 'order.py'), '1', '1'], env=e, stdout=subprocess.DEVNULL)
        time.sleep(1.5)
    r = run('park_only', {'PLACE_MODE': 'park_only', 'TS_ITEMS': 'plate,cup'}, after=second_order)
    common('park_only', r)
    check('park_only: get 1번, place 안 보냄', r.reqs.count('get') == 1 and 'place' not in r.reqs, r.reqs)
    check('park_only: 식탁 도킹까지 감', len(r.starts('dock')) >= 2, f'도킹 {len(r.starts("dock"))}번')
    check('park_only: 결과에 주차만 1개, 남은 작업 1개 뺌', '주차만 1개' in r.done_line() and '뺀 작업 1개' in r.done_line(), r.done_line()[:200])
    check('park_only: 쥔 채 끝나 다음 주문 거절', r.has('주문 거절: 앞 주문 \\(park_only\\)'), r.lines('주문 거절')[:1])


def t_need_move_side():
    # 11/26 실물 2차: 접시가 ① 에서 판 안쪽 깊이 (물체 자리 몰랐음, get need_move). 가짜 팔은 처음 get 을 need_move (map (0.30, 0.13) =
    # places.yaml ② holder_s2 에서만 닿음) 로 답하고, scan 은 물체 위치·reach 를 안 준다. 그리퍼는 반쯤 열린 채 시작 (scan 전 닫기)
    r = run('need_move_side', {'FAKE_ARM_NEED_MOVE': '0.30:0.13:1', 'FAKE_ARM_G0': '0.35'})
    common('need_move_side', r)
    check('need_move_side: scan 전에 반쯤 열린 그리퍼를 닫음 (run G 0.02)', 'run' in r.reqs and r.reqs.index('run') < r.reqs.index('scan'), r.reqs)
    check('need_move_side: 안 닿음 → ② 반대 긴 옆면으로 옮김', r.has('② 반대 긴 옆면 로 바로 옮김'), r.lines('옮김')[:1])
    check('need_move_side: 옮긴 뒤 다시 scan → get 성공', [c for c in r.reqs if c in ('scan', 'get', 'place')] == ['scan', 'get', 'scan', 'get', 'place'],
          r.reqs)
    check('need_move_side: 성공 1개', '성공 1개' in r.done_line())


def t_no_leave_on_prediction():
    # 11/26 실물 4차: 예측 자리 (물체 map) 로는 ① 에서 안 닿는다고 나왔지만 실제로는 ① 가장자리 근처라 집을 수 있었다.
    # 가짜 팔: scan 물체 map (0.30, 0.00) = ① holder_s1 에서 판 안쪽 20 cm (예측 0.16 넘음), reach 없음 (접시처럼). get 은 ① 에서 성공
    r = run('no_leave_on_prediction', {'FAKE_ARM_OBJ_XYZ': '0.30:0.0', 'TS_ITEMS': 'plate'})
    common('no_leave_on_prediction', r)
    check('no_leave: 예측은 기록만 (안 닿음이라 나와도)', r.has(r'팔 닿기 예측 \(기록만.*holder_s1 깊이 20 cm.*안 닿음.*진짜 집기를 먼저 함'),
          r.lines('팔 닿기 예측')[:1])
    check('no_leave: 옆면을 바꾸지 않음, get 한 번에 성공', not r.has('바로 옮김') and r.reqs.count('get') == 1 and len(r.starts('dock')) == 2,
          f'{r.reqs}, 도킹 {len(r.starts("dock"))}번')
    check('no_leave: 물체 자리 기록 (base_link·map·자세·식기함)', '자리: 팔 목록 xyz' in r.bridge_raw and '→ map (0.300, 0.000)' in r.bridge_raw)
    check('no_leave: 성공 1개', '성공 1개' in r.done_line())


def t_get_not_found():
    # 11/26 실물: get 이 내려가기·닫기 전에 "못 찾음" (error 9) 으로 실패했는데 grip_goal 로 '쥐고 있음' 이라 다시 시도를 못 했다
    r = run('get_not_found', {'FAKE_ARM_GET_NOT_FOUND': '1'})
    common('get_not_found', r)
    check('get_not_found: 닫기 전 실패 → 빈손 (error_code 8)', r.has(r'집기 실패 \(get 실패 \(그리퍼 닫기 전, 빈손\).*쥐고 있음=False.*error_code 8'),
          r.lines('집기 실패')[:1])
    check('get_not_found: 다른 방법으로 다시 get → 성공', r.reqs.count('get') >= 2 and '성공 1개' in r.done_line(), r.reqs)


def t_demo_stop():
    # 11/26 실물: /ts/demo/stop 을 세 번 보내도 BT 가 다음 시도를 시작했다. 집기 중에 멈춤 → 팔 stop, 하던 goal 취소, 주문 끝, 다시 시도 없음
    stop_t = {}

    def stop(e):
        stop_t['t'] = time.time()
        subprocess.run(['ros2', 'topic', 'pub', '--once', '-w', '1', '/ts/demo/stop', 'std_msgs/msg/Empty', '{}'], env=e,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20)
    r = run('demo_stop', {'FAKE_ARM_TIME': '0.6'}, mid=(9.0, stop))
    check('demo_stop: 주문이 "중단: 정지 요청" 으로 끝남', '정지 요청' in r.done_line(), r.done_line()[:160])
    check('demo_stop: 팔에 /ts/arm/stop', 'STOP' in r.arm_raw and '앱 멈춤' in r.bridge_raw)
    late = [e for e in r.events if e[0] == '시작' and e[3] > stop_t.get('t', 0) + 1.5]
    check('demo_stop: 멈춤 뒤 주행·팔 동작 시작 없음 (팔 정리·홈도 안 함)', 't' in stop_t and not late, [f'{e[1]}#{e[2]}' for e in late][:4])
    check('demo_stop: 다리가 살아 있고 잠금 아님', r.bridge_alive and not r.has('안전 잠금'), r.lines('안전 잠금')[:1])


CASES = {'one_item': t_one_item, 'alarm_pick': t_alarm_pick, 'busy_wait': t_busy_wait, 'pick_skip': t_pick_skip, 'arm_off': t_arm_off,
         'place_unreachable': t_place_unreachable, 'alarm_place': t_alarm_place, 'park_only': t_park_only, 'need_move_side': t_need_move_side,
         'no_leave_on_prediction': t_no_leave_on_prediction, 'get_not_found': t_get_not_found,
         'demo_stop': t_demo_stop}

if __name__ == '__main__':
    for n in (sys.argv[1:] or list(CASES)):
        print(f'== {n} ==', flush=True)
        CASES[n]()
    print(f'\n결과: {sum(results)}/{len(results)} 통과')
    sys.exit(0 if all(results) else 1)

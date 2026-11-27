#!/usr/bin/env python3
"""[시뮬 전용] BT 의 진짜 Dock 노드 (bt_nodes.Dock: 도킹 전 접근 + Nav2 DockRobot) 를 Webots 에서 식기함 ① 옆면에 한 번 돌린다 (11/27 리드).

  python3 sim_bt_dock_test.py --mode new      # 판 끝까지 나눠 가며 확인 (dock.iterative true)
  python3 sim_bt_dock_test.py --mode old      # 11/26 한 번만 맞추기 (dock.iterative false, 실물 rollback/bt-2015-good 과 같음)
  python3 sim_bt_dock_test.py --mode raw      # 도킹 전 동작 없이 바로 DockRobot (11/26 20:32 실물 실패 때와 같음: 시뮬이 실물을 닮았나 확인)
  (run_sim_bt_dock.sh 가 Webots·Nav2 (도킹 서버·자리 찾기)·바퀴 명령 바꿈·참값 위치를 먼저 띄움. 도메인 77)

가구 = 실물 지도 (~/limo_run_analysis/furnmap_1126/map_proposed.yaml, 'home' 틀 = Webots 세상 틀). 크기 식기함 0.60x0.40, 식탁 0.65x0.61.
시작 자세 = 11/26 20:32 실패한 도킹을 시작할 때 로봇 자세를 ① 옆면 주차 자리 기준으로 잰 값 (bag dockdiag_1126_202503, start_pose_2032.py:
  지도 기준 앞뒤 -0.971 m, 옆 -0.059 m, 방향 -9.3°). 같은 상대 자세로 Webots 식기함 옆에 놓는다.
BT 트리 전체가 아니라 Dock 노드 하나만 돈다 (GoTo·Turn 없이 대기 자리에서 바로). 결과는 참값으로 잰다: 주차 자리 기준 앞뒤·옆·방향, 몸-가구 최소 거리.
"""
import argparse
import asyncio
import json
import math
import os
import sys
import time
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
TM = os.path.abspath(os.path.join(HERE, '..', '..', 'ts_task_manager'))
SCN = os.path.join(TM, 'scenarios', 'table_setting')
PY_BT_ROS = os.path.expanduser(os.environ.get('PY_BT_ROS', '~/py_bt_ros'))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['new', 'old', 'raw'], default='new')
    ap.add_argument('--start', default='-0.971,-0.059,-9.3', help='주차 자리 기준 앞뒤 m, 옆 m (+ = 판 쪽), 방향 도')
    ap.add_argument('--holder', default='1.6455,-1.7403,0.07777', help='map_proposed.yaml 식기함 x,y,yaw(rad)')
    ap.add_argument('--table', default='0.884,-3.1998,0.08806', help='map_proposed.yaml 식탁 x,y,yaw(rad)')
    ap.add_argument('--log', default=os.path.expanduser('~/limo_run_analysis/sim_dock_iter_1127/sim_runs.log'))
    ap.add_argument('--no-layout', action='store_true', help='배치·LIMO 옮기기 없이 지금 자리에서')
    a = ap.parse_args()
    os.environ['TS_CFG'] = json.dumps({'dock': {'iterative': a.mode == 'new', 'start_xy': [0.0, 0.0]}})
    sys.path[:0] = [PY_BT_ROS, SCN]
    from modules.utils import set_config
    set_config(os.path.join(SCN, 'config.yaml'))
    import bt_nodes as B
    from modules.base_bt_nodes import Status
    from modules.ros_bridge import ROSBridge
    from std_msgs.msg import String
    from nav2_msgs.srv import ClearEntireCostmap

    br = ROSBridge.get('ts_sim_bt_dock_test')
    node = br.node
    agent = SimpleNamespace(ros_bridge=br, blackboard={})
    os.makedirs(os.path.dirname(a.log), exist_ok=True)
    logf = open(a.log, 'a')

    def log(s):
        line = '%s [%s] %s' % (time.strftime('%m-%d %H:%M:%S'), a.mode, s)
        print(line, flush=True)
        logf.write(line + '\n'); logf.flush()

    S = {'truth': None, 'ev': []}
    node.create_subscription(String, '/ts/sim/truth', lambda m: S.__setitem__('truth', json.loads(m.data)), 10)
    node.create_subscription(String, '/ts/sim/event', lambda m: S['ev'].append(json.loads(m.data)), 10)
    node.create_subscription(String, '/ts/status', lambda m: log('BT: ' + m.data), 50)
    cmd = node.create_publisher(String, '/ts/sim/cmd', 10)

    hx, hy, hyaw = (float(v) for v in a.holder.split(','))
    tx, ty, tyaw = (float(v) for v in a.table.split(','))
    sides = B.furniture_sides(hx, hy, hyaw, B.CFG['dock']['sizes']['holder'])
    s1 = min([s for s in sides if s[0].startswith('long')], key=lambda s: math.hypot(s[1], s[2]))   # ① 출발 (0,0) 쪽 긴 면
    _, px, py, ph, length, far = s1
    al, la, dy = (float(v) for v in a.start.split(','))
    sx = px + al * math.cos(ph) - la * math.sin(ph)
    sy = py + al * math.sin(ph) + la * math.cos(ph)
    syaw = wrap(ph + math.radians(dy))
    log('== 시작 (%s): 식기함 (%.3f, %.3f, %.1f°) ① 주차 자리 (%.3f, %.3f, %.1f°), 시작 자세 앞뒤 %+.3f 옆 %+.3f 방향 %+.1f° = (%.3f, %.3f, %.1f°)' % (
        {'new': '판 끝까지 나눠 확인', 'old': '11/26 한 번만 맞추기', 'raw': '도킹 전 동작 없이 바로 DockRobot (20:32 실물과 같음)'}[a.mode], hx, hy, math.degrees(hyaw), px, py, math.degrees(ph), al, la, dy, sx, sy, math.degrees(syaw)))

    t0 = time.time()
    while S['truth'] is None and time.time() - t0 < 60:
        time.sleep(0.1)
    if S['truth'] is None:
        log('참값 (/ts/sim/truth) 이 안 옴 -> 끝'); return 2
    # 팔 접기 자세 (드라이버가 켜질 때 팔이 앞으로 누워 라이다를 가림. webots_demo_episodes.py stow_arm 과 같은 값)
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    ap_ = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
    jt = JointTrajectory(); jt.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
    pt = JointTrajectoryPoint(); pt.positions = [0.0, -0.798, 0.983, 0.939, 0.0]; pt.time_from_start = Duration(sec=2)
    jt.points = [pt]
    t1 = time.time()
    while ap_.get_subscription_count() == 0 and time.time() - t1 < 10:
        time.sleep(0.2)
    for _ in range(3):
        ap_.publish(jt); time.sleep(0.3)
    if not a.no_layout:
        lid = int(time.time()) % 100000
        ok = False
        for _ in range(5):
            cmd.publish(String(data=json.dumps({'op': 'layout', 'id': lid, 'start': [sx, sy, syaw], 'holder': [hx, hy, hyaw],
                                                'table': [tx, ty, tyaw], 'items': {}, 'clutter': {}})))
            t1 = time.time()
            while time.time() - t1 < 4 and not ok:
                ok = any(e.get('ev') == 'layout_done' and e.get('id') == lid for e in S['ev'])
                time.sleep(0.1)
            if ok:
                break
        if not ok:
            log('감독이 배치를 안 받음 -> 끝'); return 2
        # 화면: 식기함 옆을 비스듬히 위에서
        ex, ey = px + 1.4 * math.sin(ph) - 0.5 * math.cos(ph), py - 1.4 * math.cos(ph) - 0.5 * math.sin(ph)
        cmd.publish(String(data=json.dumps({'op': 'view', 'eye': [ex, ey, 1.7], 'target': [px - 0.45 * math.cos(ph), py - 0.45 * math.sin(ph), 0.0]})))
        time.sleep(2.5)
        for srv in ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap'):
            c = node.create_client(ClearEntireCostmap, srv)
            if c.wait_for_service(timeout_sec=3.0):
                c.call_async(ClearEntireCostmap.Request())
        time.sleep(2.0)                      # 참값 위치 (sim_truth_localizer) 가 멈춘 자세로 map->odom 을 고침

    def truth_rel():
        L = S['truth']['limo']
        dx, dy_ = L[0] - px, L[1] - py
        return (dx * math.cos(ph) + dy_ * math.sin(ph), -dx * math.sin(ph) + dy_ * math.cos(ph), math.degrees(wrap(L[2] - ph)))

    r0 = truth_rel()
    log('참값 시작: 앞뒤 %+.3f m, 옆 %+.1f cm, 방향 %+.1f°' % (r0[0], r0[1] * 100, r0[2]))
    B.init_phase(agent)
    io = B.robot_io(agent)
    t0 = time.time()
    while B.FURN['list'] is None and time.time() - t0 < 10:       # 가구 목록 (참값 위치 노드) 으로 서는 자리를 다시 씀
        B.refresh_places(agent); time.sleep(0.2)
    if B.FURN['list'] is None:
        log('가구 목록이 안 옴 -> 끝'); return 2
    e = B.PLACES['holder_spots']['holder_s1']['approach']
    log('BT 가 계산한 ① 주차 자리 (%.3f, %.3f, %.1f°)' % (e['x'], e['y'], e['yaw_deg']))
    bb = {'plan': {'spot': 'holder_s1'}, 'task': {'item': 'plate'}}
    dock = B.Dock('Dock', agent, 'holder')
    if a.mode == 'raw':
        # 20:32 실물처럼 도킹 전 동작 없이 바로 DockRobot. 자리 찾기에 이번 자리만 먼저 알리고 새 측정 (최대 2 s) 을 기다림
        rw = {}

        def raw_ready(agent_, bb_):
            now = time.monotonic()
            if not rw:
                dock._ask_detector(io, bb_ and B.station_entry(bb_, 'holder'), now); rw['t'] = now
            det = io.get('det')
            return (det is not None and det[0] > rw['t'] + 0.5) or now - rw['t'] > 2.5
        dock.ready = raw_ready
    loop = asyncio.new_event_loop()
    t0 = time.time()
    track = []
    st = Status.RUNNING
    while time.time() - t0 < 240:
        st = loop.run_until_complete(dock.run(agent, bb))
        if S['truth']:
            track.append((time.time() - t0,) + truth_rel())
        if st in (Status.SUCCESS, Status.FAILURE):
            break
        time.sleep(0.1)
    io['cmd'].publish(B.Twist())
    time.sleep(1.5)
    r = truth_rel()
    cm = S['truth'].get('clear_min')
    ok = st == Status.SUCCESS and abs(r[1]) <= 0.02 and abs(r[2]) <= 3.0 and abs(r[0]) <= 0.05
    log('RESULT %s: Dock %s (%s), 참값 끝 자세: 앞뒤 %+.3f m, 옆 %+.1f cm, 방향 %+.1f°, 몸-가구 최소 %.1f cm, %.0f s -> %s' % (
        a.mode, st.name if hasattr(st, 'name') else st, bb.get('last_error') or '-', r[0], r[1] * 100, r[2],
        (cm if cm is not None else float('nan')) * 100, time.time() - t0, '성공 (옆 2 cm·방향 3°·앞뒤 5 cm 안)' if ok else '실패'))
    with open(os.path.splitext(a.log)[0] + '_track_%s_%s.json' % (a.mode, time.strftime('%H%M%S')), 'w') as f:
        json.dump(track, f)
    logf.close()
    os._exit(0 if ok else 1)                 # rclpy 스레드 정리 없이 끝 (끝낼 때 core 덤프 방지)


if __name__ == '__main__':
    sys.exit(main())

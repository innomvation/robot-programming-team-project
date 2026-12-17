#!/usr/bin/env python3
"""손목 카메라 스스로 보정 사진 찍기 (11/19 리드 요청). 체커보드(9x6, 25 mm)를 식기함 가운데에 평평하게 두고 실행하면
팔이 전체 보기 자세 둘레 23 자세(높이 그대로, joint1 ±0.2, 손목 숙임·굴림만)를 돌며 /tmp/ts_vision/scal_NN.jpg 를 찍는다.
어디서: physical_ai_server 컨테이너 (Jazzy). 먼저 /tmp/scal_go.json (visual_req.overview_go 결과) 이 있어야 한다.
11/19 결과: 18/23 장, 재투영 RMS 0.14 px, 손으로 든 보정과 1 px 안으로 같음.
"""
# 이어 받기(chain) 로 자세마다 접지 않고 다음으로. 마지막은 hold 뒤 데몬이 스스로 접는다. physical_ai_server 안에서 (Jazzy).
import json, time, os, itertools, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('self_calib')
pub_t = n.create_publisher(String, '/ts/arm/traj', 10); pub_v = n.create_publisher(String, '/ts/arm/vision_req', 10)
st = {}; res = {}
n.create_subscription(String, '/ts/arm/status', lambda m: st.update(json.loads(m.data)), 10)
n.create_subscription(String, '/ts/arm/result', lambda m: (lambda d: res.__setitem__(d.get('id'), d))(json.loads(m.data)), 10)
def spin(t):
    t0 = time.time()
    while time.time() - t0 < t: rclpy.spin_once(n, timeout_sec=0.05)
spin(2.0)
base = [1.5447, -1.0262, -0.3958, 1.50, 0.0368]
poses = []
for dj1, dj4, dq5 in itertools.product((-0.2, -0.1, 0.0, 0.1, 0.2), (-0.35, -0.15, 0.0), (-0.4, 0.0, 0.4)):
    poses.append([round(base[0] + dj1, 4), base[1], base[2], round(min(1.50, base[3] + dj4), 4), round(base[4] + dq5, 4)])
poses = poses[::2]          # 45 → 23 자세
run = time.strftime('%H%M%S'); ok = 0
go = json.load(open('/tmp/scal_go.json')); go['id'] = 'scal_%s_go' % run      # 전체 보기 자세로 먼저 (올리고 → 돌기), 이어 받기로
pub_t.publish(String(data=json.dumps(go)))
t0 = time.time()
while time.time() - t0 < 40:
    spin(0.2)
    if st.get('ros_run_id') == go['id'] and st.get('q') and max(abs(a - b) for a, b in zip(st['q'], base)) < 0.15: break
print('전체 보기 자세 도착', st.get('q'), flush=True); spin(1.0)
for k, q in enumerate(poses):
    rid = 'scal_%s_%02d' % (run, k)
    pub_t.publish(String(data=json.dumps({'id': rid, 'waypoints': [{'q': q}], 'speed_scale': 0.5, 'end': 'hold', 'hold_s': 8, 'chain': True,
                                          'body_margin': 0.0, 'tol': [0.12, 0.15, 0.12, 0.2, 0.15], 'arrive': 'settled'})))
    t0 = time.time()
    while time.time() - t0 < 20:
        spin(0.1)
        if res.get(rid) and not res[rid].get('ok'):
            print(k, '거부/실패', res[rid].get('why')); break
        if st.get('ros_run_id') == rid and st.get('q') and max(abs(a - b) for a, b in zip(st['q'], q)) < 0.2 and not st.get('busy') is None:
            break
    spin(2.0)                          # 멈춤(settled) 판정까지
    if not (st.get('q') and max(abs(a - b) for a, b in zip(st['q'], q)) < 0.25):
        print(k, '자세에 없음 → 그만둠 (접혔을 수 있음)', st.get('q')); break
    pub_v.publish(String(data=json.dumps({'cmd': 'snap', 'id': 'scal_%02d' % k})))
    spin(1.0)
    ok += os.path.exists('/tmp/ts_vision/scal_%02d.jpg' % k)
    print(k, q, '사진' if os.path.exists('/tmp/ts_vision/scal_%02d.jpg' % k) else '사진 없음', flush=True)
print('끝: 사진 %d / %d' % (ok, len(poses)))

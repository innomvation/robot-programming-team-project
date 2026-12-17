#!/usr/bin/env python3
"""쥐기 기준 사진을 힘이 들어간 실제 실행 자세에서 다시 찍는다 (11/19). 손으로 잡아 준 자세(힘 뺌)는 힘이 들어가면 처져서
(손목 0.064 rad) 사진이 달라, 쥐기 직전 확인이 매번 22 mm 어긋났다. 컵을 그대로 둔 채 실행: 전체 보기 → 컵 위 → 쥐기 자세에서 멈춤 → 사진.
usage (physical_ai_server, Jazzy): python3 regrasp_ref.py cup_1   → /tmp/ts_vision/cup1_grasp_ref_run.jpg (상자는 따로 grasp_ref.box 에 넣음)
"""
from std_msgs.msg import String
sys.path.insert(0, '/root/ts_vision/scripts'); import visual_req as vr
preset = sys.argv[1]; TD = '/root/ts_vision/config/visual_teach/'
T = json.load(open(TD + '%s_taught.json' % preset)); ov = json.load(open(TD + 'overview_ref.json'))
rclpy.init(); n = rclpy.create_node('regrasp_ref'); pt = n.create_publisher(String, '/ts/arm/traj', 10); pv = n.create_publisher(String, '/ts/arm/vision_req', 10)
st = {}; n.create_subscription(String, '/ts/arm/status', lambda m: st.update(json.loads(m.data)), 10)
def spin(t):
    t0 = time.time()
    while time.time() - t0 < t: rclpy.spin_once(n, timeout_sec=0.05)
t0 = time.time()
while not st.get('q') and time.time() - t0 < 10: spin(0.2)
if not st.get('q'): sys.exit('팔 상태가 안 옴 → 그만둠')
if 0.2 < float(st.get('g') or 0) < 0.55: sys.exit('그리퍼 %.2f: 무언가 쥐고 있음 → 그만둠 (먼저 놓기)' % float(st['g']))   # 11/19 사고
gq = T['grasp_ref']['q']; run = time.strftime('%H%M%S')
go = vr.overview_go('rg_%s_go' % run, ov['q'], st['q']); pt.publish(String(data=json.dumps(go)))
t0 = time.time()
while time.time() - t0 < 50:
    spin(0.2)
    if st.get('ros_run_id') == go['id'] and max(abs(a - b) for a, b in zip(st['q'], go['waypoints'][-1]['q'])) < 0.15: break
spin(1.0)
dn = vr.overview_descend('rg_%s_d' % run, go['waypoints'][-1]['q'], gq); pt.publish(String(data=json.dumps(dn)))
t0 = time.time()
while time.time() - t0 < 60:
    spin(0.2)
    if st.get('ros_run_id') == dn['id'] and max(abs(a - b) for a, b in zip(st['q'], gq)) < 0.1: break
spin(2.5)
pv.publish(String(data=json.dumps({'cmd': 'snap', 'id': '%s_grasp_ref_run' % preset.replace('_', '')}))); spin(1.5)
print('쥐기 자세 실제 관절', [round(v, 4) for v in st['q']], '사진', os.path.exists('/tmp/ts_vision/%s_grasp_ref_run.jpg' % preset.replace('_', '')))

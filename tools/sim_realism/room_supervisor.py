"""[시뮬 전용] 시연장 월드의 참값(/ts/sim/truth)을 내고, /tmp/ts_room_snap 파일이 생기면 위에서 본 사진을 저장."""
import json, math, os, sys
from controller import Supervisor
import rclpy
from std_msgs.msg import String
sup = Supervisor(); dt = int(sup.getBasicTimeStep())
cam = sup.getDevice('top'); cam.enable(500)
rclpy.init(); n = rclpy.create_node('ts_room_supervisor'); pub = n.create_publisher(String, '/ts/sim/truth', 10)
def pose(name):
    nd = sup.getFromDef(name); p = nd.getPosition(); R = nd.getOrientation(); return [p[0], p[1], math.atan2(R[3], R[0])]
last = 0.0
while sup.step(dt) != -1:
    t = sup.getTime()
    if t - last >= 0.1:
        last = t
        pub.publish(String(data=json.dumps({'t': t, 'limo': pose('LIMO'), 'holder': pose('HOLDER'), 'table': pose('TABLE'), 'items': {k: {'xyz': [100.0, 100.0, 0.0], 'state': 'away'} for k in ('plate', 'cup', 'spoon', 'chopsticks', 'plate2', 'cup2', 'spoon2', 'chopsticks2')}, 'people': []})))
    f = '/tmp/ts_room_snap'
    if os.path.exists(f):
        path = open(f).read().strip(); cam.saveImage(path, 95); os.remove(f)
    g = '/tmp/ts_room_nudge'
    if os.path.exists(g):                      # 접근 시작에서 옆 dlat m (+ 왼쪽), 방향 dyaw 도 어긋나게 옮김
        dlat, dyaw = (float(v) for v in open(g).read().split()); os.remove(g)
        x, y, h = pose('LIMO'); nd = sup.getFromDef('LIMO'); p = nd.getPosition()
        nd.getField('translation').setSFVec3f([x - dlat * math.sin(h), y + dlat * math.cos(h), p[2]])
        nd.getField('rotation').setSFRotation([0, 0, 1, h + math.radians(dyaw)])
        nd.resetPhysics()

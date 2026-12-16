"""[시뮬 전용] 감독 (Webots extern controller): 참값 /ts/sim/truth + 식기 옮기기 + 영상 녹화.

- /ts/sim/truth (String JSON, 10 Hz): limo·holder·table 참값 자세, items (식기 지금 자리·상태)
- /ts/sim/item_cmd (String JSON) 를 받아 식기 노드를 옮긴다 (sim_act_runner.py 가 보냄):
    {"op": "pick", "item": "plate"}                      → 쥠: 그때부터 LIMO 등 위 (base_link 기준 carry 자리) 를 따라감
    {"op": "place", "item": "plate", "x":, "y":, "z":, "yaw":}  → 세상 틀 (= map) 그 자리에 둠
- 영상: 환경 변수 SIM_MOVIE=경로.mp4 이면 시작 때 Webots 녹화 (movieStartRecording), /tmp/ts_sim1216_movie_stop 파일이 생기면 끝냄.
"""
import json
import math
import os

import rclpy
from controller import Supervisor
from std_msgs.msg import String

sup = Supervisor()
dt = int(sup.getBasicTimeStep())
rclpy.init()
n = rclpy.create_node('ts_room_supervisor_1216')
pub = n.create_publisher(String, '/ts/sim/truth', 10)
ITEMS = {k: sup.getFromDef('ITEM_' + k.upper()) for k in ('plate', 'cup', 'chopsticks')}
state = {k: 'holder' for k in ITEMS}
CARRY = {'plate': (-0.05, 0.0, 0.33), 'cup': (-0.05, 0.06, 0.33), 'chopsticks': (-0.05, -0.06, 0.33)}   # base_link 기준, LIMO 등 위
cmds = []
n.create_subscription(String, '/ts/sim/item_cmd', lambda m: cmds.append(json.loads(m.data)), 10)


def pose(name):
    nd = sup.getFromDef(name)
    p = nd.getPosition()
    R = nd.getOrientation()
    return [p[0], p[1], math.atan2(R[3], R[0])]


def put(item, x, y, z, yaw):
    nd = ITEMS[item]
    nd.getField('translation').setSFVec3f([x, y, z])
    nd.getField('rotation').setSFRotation([0, 0, 1, yaw])


movie = os.environ.get('SIM_MOVIE')
if movie:
    sup.movieStartRecording(movie, 1280, 720, 0, 90, 1, False)
    print('녹화 시작', movie, flush=True)
last = 0.0
while sup.step(dt) != -1:
    rclpy.spin_once(n, timeout_sec=0)
    while cmds:
        c = cmds.pop(0)
        it = c.get('item')
        if it not in ITEMS or ITEMS[it] is None:
            print('모르는 식기', c, flush=True)
            continue
        if c.get('op') == 'pick':
            state[it] = 'held'
        elif c.get('op') == 'place':
            state[it] = 'table'
            put(it, float(c['x']), float(c['y']), float(c['z']), float(c.get('yaw', 0.0)))
        print('식기', c, flush=True)
    L = pose('LIMO')
    for it, st in state.items():
        if st == 'held':
            ox, oy, oz = CARRY[it]
            cs, sn = math.cos(L[2]), math.sin(L[2])
            put(it, L[0] + cs * ox - sn * oy, L[1] + sn * ox + cs * oy, oz, L[2])
    t = sup.getTime()
    if t - last >= 0.1:
        last = t
        items = {}
        for k, nd in ITEMS.items():
            p = nd.getPosition()
            items[k] = {'xyz': [round(v, 4) for v in p], 'state': state[k]}
        pub.publish(String(data=json.dumps({'t': t, 'limo': L, 'holder': pose('HOLDER'), 'table': pose('TABLE'), 'items': items, 'people': []})))
    if movie and os.path.exists('/tmp/ts_sim1216_movie_stop'):
        os.remove('/tmp/ts_sim1216_movie_stop')
        sup.movieStopRecording()
        print('녹화 끝 요청', flush=True)
        movie = None

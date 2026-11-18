#!/usr/bin/env python3
"""손목 카메라 노드(wrist_vision_node)에 명령 하나를 보내고 끝날 때까지 진행을 찍는다. Claude·MCP 없이 LIMO 안에서 바로 쓰려고 만들었다 (11/19).
어디서: physical_ai_server 컨테이너 안 (Jazzy, 노드와 같은 도메인·Fast DDS UDPv4). 데스크탑에서는 limo_arm.sh 가 대신 불러 준다.
usage:
  vision_cli.py '{"cmd":"taught_set","preset":"cup_2","key":"look"}'      JSON 그대로
  vision_cli.py taught_set preset=cup_2 key=look                          이름=값 (숫자·true/false 는 알아서)
  vision_cli.py stop                                                       팔 멈춤 (/ts/arm/stop) — 노드 명령이 아니라 데몬에 바로
옵션 (환경 변수): VC_TIMEOUT 기다릴 최대 초 (기본 240)
끝: 결과 JSON 을 한 줄로 찍고, ok 가 true 면 종료 코드 0, 아니면 1. Ctrl+C 를 누르면 팔 멈춤을 보낸 뒤 끝낸다."""
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String


def parse(argv):
    if argv and argv[0] == '--b64':          # limo_arm.sh 가 ssh 너머로 따옴표가 깨지지 않게 인자 목록을 base64 JSON 으로 넘긴다
        import base64
        argv = json.loads(base64.b64decode(argv[1]).decode())
    if not argv:
        print(__doc__); sys.exit(2)
    if argv[0].startswith('{'):
        return json.loads(argv[0])
    req = {'cmd': argv[0]}
    for a in argv[1:]:
        k, _, v = a.partition('=')
        try:
            req[k] = json.loads(v)
        except ValueError:
            req[k] = v
    return req


def main():
    req = parse(sys.argv[1:])
    rclpy.init()
    n = Node('vision_cli_%d' % os.getpid())
    stop = n.create_publisher(Empty, '/ts/arm/stop', 10)
    if req['cmd'] == 'stop':
        for _ in range(5):
            stop.publish(Empty()); rclpy.spin_once(n, timeout_sec=0.1)
        print('팔 멈춤 보냄'); return 0
    req.setdefault('id', '%s_%s' % (req['cmd'][:6], time.strftime('%H%M%S')))
    got = {}
    n.create_subscription(String, '/ts/arm/vision', lambda m: got.__setitem__('v', m.data), 10)
    pub = n.create_publisher(String, '/ts/arm/vision_req', 10)
    t0 = time.time()
    while 'v' not in got and time.time() - t0 < 10:      # 노드가 보일 때까지 (상태는 0.2 s 마다 나온다)
        rclpy.spin_once(n, timeout_sec=0.1)
    if 'v' not in got:
        print(json.dumps({'ok': False, 'why': '/ts/arm/vision 이 안 들어옴 (wrist_vision.sh status)'}, ensure_ascii=False)); return 1
    pub.publish(String(data=json.dumps(req)))
    print('보냄: %s' % json.dumps(req, ensure_ascii=False), flush=True)
    timeout, note = float(os.environ.get('VC_TIMEOUT', 240)), None
    try:
        while time.time() - t0 < timeout:
            rclpy.spin_once(n, timeout_sec=0.1)
            try:
                v = json.loads(got.get('v') or '{}')
            except ValueError:
                continue
            if v.get('id') != req['id']:
                continue
            if v.get('ok') is None:
                if v.get('note') != note:
                    note = v.get('note'); print('  %5.1f s  %s' % (time.time() - t0, note), flush=True)
                continue
            print(json.dumps(v, ensure_ascii=False)); return 0 if v.get('ok') else 1
        print(json.dumps({'ok': False, 'why': '%.0f s 안에 끝나지 않음 (노드는 계속 하고 있을 수 있음)' % timeout}, ensure_ascii=False)); return 1
    except KeyboardInterrupt:
        for _ in range(5):
            stop.publish(Empty()); rclpy.spin_once(n, timeout_sec=0.1)
        print('Ctrl+C → 팔 멈춤 보냄'); return 130
    finally:
        n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())

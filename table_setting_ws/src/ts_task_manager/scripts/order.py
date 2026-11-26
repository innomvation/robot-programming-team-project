#!/usr/bin/env python3
"""주문 보내기: order.py 1 2  → "1번 테이블 2자리 세팅" 을 /ts/order 로 한 번 보낸다 (BT가 받을 때까지 최대 5초 기다림).
물건 이름을 뒤에 붙이면 그것만: order.py 1 1 컵 접시  /  order.py 1 1 cup,plate"""
import sys
import time

import rclpy
from std_msgs.msg import String

if len(sys.argv) < 2:
    print('usage: order.py TABLE [SEATS] [물건 ...]   예: order.py 1 2 / order.py 1 1 컵 접시')
    sys.exit(1)
rclpy.init()
node = rclpy.create_node('ts_order')
pub = node.create_publisher(String, '/ts/order', 10)
end = time.monotonic() + 5.0


def bt_listening():
    # BT 노드 (space_bt_bridge) 가 듣고 있어야 한다. 팔 다리도 /ts/order 를 들어서 (앱 멈춤 풀기) 구독 수만 보면 BT 보다 먼저 보낼 수 있다
    return any(i.node_name == 'space_bt_bridge' for i in node.get_subscriptions_info_by_topic('/ts/order'))


while not bt_listening() and time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
time.sleep(0.3)                     # 구독이 보인 뒤 연결이 맞춰질 때까지 잠깐
if not bt_listening():
    print('BT가 /ts/order 를 듣고 있지 않습니다 (run_bt.sh 가 켜져 있나요?)')
    sys.exit(2)
text = ' '.join(sys.argv[1:])
pub.publish(String(data=text))
time.sleep(0.3)
print(f'주문 보냄: "{text}"')
node.destroy_node()
rclpy.shutdown()

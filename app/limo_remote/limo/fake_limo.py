#!/usr/bin/env python3
"""가짜 LIMO (데스크탑 시험 전용). 앱이 보낸 주문·정지를 받아, 진짜 실행기처럼 상태와 음성 문장을 보낸다.
- /ts/order 를 받으면 /ts/say 로 "주문 받음: …" 을 말하고, 물건 4개를 단계별로 진행하는 척 /ts/demo/status 를 1초마다 보낸다.
- /ts/demo/stop 을 받으면 바로 멈추고 state=stopped, /ts/say "비상 정지".
반드시 ROS_DOMAIN_ID(0 아님)와 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 로 돌린다 (진짜 LIMO 에 가지 않게).
"""
import json
import os
import sys

import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import Empty, String

if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or os.environ.get('ROS_DOMAIN_ID', '0') == '0':
    sys.exit('STOP: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 와 ROS_DOMAIN_ID(0 아님)를 먼저 설정')

PLAN = [(it, st) for it in ['plate', 'cup', 'spoon', 'chopsticks'] for st in ['holder', 'pick', 'table', 'place']]


class FakeLimo(Node):
    def __init__(self):
        super().__init__('fake_limo')
        self.status = self.create_publisher(String, '/ts/demo/status', 10)
        self.say = self.create_publisher(String, '/ts/say', 10)
        self.create_subscription(String, '/ts/order', self.on_order, 10)
        self.create_subscription(Empty, '/ts/demo/stop', self.on_stop, 10)
        self.i, self.state = 0, 'idle'
        self.create_timer(1.0, self.tick)

    def speak(self, text):
        self.say.publish(String(data=text))
        self.get_logger().info('say: ' + text)

    def on_order(self, m):
        self.speak('주문 받음: ' + m.data)
        self.i, self.state = 0, 'running'

    def on_stop(self, _):
        if self.state != 'stopped':
            self.speak('비상 정지')
        self.state = 'stopped'

    def tick(self):
        d = {'state': self.state, 'step': '', 'item': '', 'result': '', 'message': ''}
        if self.state == 'running':
            it, st = PLAN[self.i]
            d.update(step=st, item=it, result='ok' if st == 'place' else '')
            self.i += 1
            if self.i >= len(PLAN):
                self.state = 'done'
                self.speak('세팅을 마쳤습니다')
        self.status.publish(String(data=json.dumps(d, ensure_ascii=False)))


rclpy.init()
try:
    rclpy.spin(FakeLimo())
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass

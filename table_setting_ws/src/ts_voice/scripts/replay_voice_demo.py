"""음성 토픽에만 가상 진행 사건을 보낸다. 실제 주문·팔·주행 명령은 발행하지 않는다."""
import time,json
import rclpy
from std_msgs.msg import String
rclpy.init();n=rclpy.create_node('voice_validation_sender')
ps={name:n.create_publisher(String,name,10) for name in ('/ts/say','/ts/status','/ts/say_urgent')}
until=time.monotonic()+10
while not all(p.get_subscription_count() for p in ps.values()):
 rclpy.spin_once(n,timeout_sec=.1)
 if time.monotonic()>until:raise RuntimeError('구독 연결 없음')
events=[('/ts/say','1번 테이블 1명 세팅 주문을 확인했습니다.'),('/ts/say','1번 테이블 세팅을 시작합니다.'),('/ts/status','작업 시작: cup → table1_seat1 (남은 작업 0개)'),('/ts/status','이동: holder_b (0.00, 0.00, 0°)'),('/ts/status','집음: cup (이동 자세)'),('/ts/status','이동: seat (0.00, 0.00, 0°)'),('/ts/status','작업 성공: cup → table1_seat1'),('/ts/status','이동: home (0.00, 0.00, 0°)'),('/ts/say','1번 테이블 세팅을 완료했습니다.'),('/ts/say',json.dumps({'key':'help','args':{'text':'식기함에 컵이 없어 1번 테이블 1번 자리, 1번 테이블 2번 자리에 컵을 놓지 못했습니다. 컵을 직접 놓아 주세요.'}},ensure_ascii=False))]
for topic,text in events:
 ps[topic].publish(String(data=text));rclpy.spin_once(n,timeout_sec=.25)
print('발행 완료',len(events))
n.destroy_node();rclpy.shutdown()

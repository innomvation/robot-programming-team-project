import sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import String
rclpy.init()
n = Node('send_order_tmp')
pub = n.create_publisher(String, '/ts/order', 10)
t0 = time.time()
while pub.get_subscription_count() < 2 and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
print('구독자 %d 명 연결 (%.1f s 대기)' % (pub.get_subscription_count(), time.time() - t0), flush=True)
if pub.get_subscription_count() < 2:
    print('구독자가 모두 연결되지 않아 보내지 않음'); raise SystemExit(2)
time.sleep(0.5)
pub.publish(String(data=sys.argv[1]))
print('보냄: %r' % sys.argv[1], flush=True)
t1 = time.time()
while time.time() - t1 < 3.0:
    rclpy.spin_once(n, timeout_sec=0.1)
n.destroy_node(); rclpy.shutdown()

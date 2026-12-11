#!/usr/bin/env python3
"""위치 추정에 로봇 위치를 한 번 알려 준다 (RViz '2D Pose Estimate' 와 같은 /initialpose). usage: send_home_pose.py X Y YAW_RAD
로봇이 실제로 그 자리에 있다고 사람이 확인한 뒤에만 쓴다 (틀린 위치를 넣으면 위치 추정이 어긋난다)."""
import sys, time, math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
x, y, yaw = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
rclpy.init()
n = Node('send_home_pose')
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
t0 = time.time()
while pub.get_subscription_count() < 1 and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
print('구독자 %d 명' % pub.get_subscription_count())
m = PoseWithCovarianceStamped()
m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = x, y
m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
c = [0.0] * 36
c[0] = c[7] = 0.25
c[35] = 0.0685
m.pose.covariance = c
for _ in range(3):
    m.header.stamp = n.get_clock().now().to_msg()
    pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.3)
    time.sleep(0.3)
print('initialpose 전송: x %.3f y %.3f yaw %.1f°' % (x, y, math.degrees(yaw)))
n.destroy_node()
rclpy.shutdown()

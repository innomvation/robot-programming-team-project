# republish /scan as /scan_fixed with angle_max matching the number of readings (slam_toolbox drops mismatched scans)
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
class F(Node):
    def __init__(s):
        super().__init__("scan_fix"); s.p = s.create_publisher(LaserScan, "/scan_fixed", qos_profile_sensor_data)
        s.create_subscription(LaserScan, "/scan", s.cb, qos_profile_sensor_data)
    def cb(s, m):
        m.angle_max = m.angle_min + m.angle_increment * (len(m.ranges) - 1)
        if m.intensities and len(m.intensities) != len(m.ranges): m.intensities = []
        s.p.publish(m)
rclpy.init(); rclpy.spin(F())

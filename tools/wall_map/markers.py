#!/usr/bin/env python3
"""room_1204 지도 위에 식기함·식탁(예정)·장애물을 RViz 마커로 띄운다. 좌표는 지도(map) 기준 m."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

# 이름, 가운데 x, y, 크기 x, y, 높이, 색 (r, g, b)
ITEMS = [
    ('식기함 (예정)', 2.21, -0.03, 0.84, 0.60, 0.45, (1.0, 0.3, 0.3)),
    ('식탁 (예정)', 5.47, -0.56, 0.84, 0.78, 0.45, (0.3, 0.5, 1.0)),
    ('장애물 C', 4.35, -0.95, 0.30, 0.30, 0.60, (0.2, 0.8, 0.2)),
    ('장애물 D', 2.72, -1.18, 0.30, 0.30, 0.60, (1.0, 0.6, 0.1)),
]


class Pub(Node):
    def __init__(self):
        super().__init__('room_markers')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/room_markers', qos)
        self.create_timer(1.0, self.send)

    def send(self):
        arr = MarkerArray()
        for i, (name, x, y, sx, sy, h, (r, g, b)) in enumerate(ITEMS):
            box = Marker()
            box.header.frame_id = 'map'
            box.ns, box.id = 'objects', i
            box.type = Marker.CUBE if '장애물' not in name else Marker.CYLINDER
            box.pose.position.x, box.pose.position.y, box.pose.position.z = x, y, h / 2
            box.pose.orientation.w = 1.0
            box.scale.x, box.scale.y, box.scale.z = sx, sy, h
            box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, 0.6
            text = Marker()
            text.header.frame_id = 'map'
            text.ns, text.id = 'labels', i
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, h + 0.25
            text.pose.orientation.w = 1.0
            text.scale.z = 0.22
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = f'{name} ({x:.2f}, {y:.2f})'
            arr.markers += [box, text]
        start = Marker()
        start.header.frame_id = 'map'
        start.ns, start.id = 'start', 0
        start.type = Marker.ARROW
        start.pose.orientation.w = 1.0
        start.scale.x, start.scale.y, start.scale.z = 0.4, 0.08, 0.08
        start.color.r, start.color.b, start.color.a = 0.7, 0.9, 1.0
        arr.markers.append(start)
        self.pub.publish(arr)


rclpy.init()
rclpy.spin(Pub())

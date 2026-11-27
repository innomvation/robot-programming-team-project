#!/usr/bin/env python3
"""dockdiag_1126 bag 을 읽어 필요한 토픽을 npz/json 으로 (분석용)."""
import json, math, sys, pickle
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag = sys.argv[1]; out = sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ['/cmd_vel', '/ts/nav2/cmd_vel', '/odometry/filtered', '/detected_dock_pose', '/ts/dock/expected', '/dock_pose',
        '/ts/localizer/map_to_odom', '/ts/localizer/furniture_list', '/ts/phase', '/ts/localizer/state']
D = {k: [] for k in want}
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
while r.has_next():
    topic, data, t = r.read_next()
    if topic not in D:
        continue
    m = deserialize_message(data, get_message(types[topic]))
    ts = t * 1e-9
    if topic in ('/cmd_vel', '/ts/nav2/cmd_vel'):
        D[topic].append((ts, m.linear.x, m.angular.z))
    elif topic == '/odometry/filtered':
        p = m.pose.pose
        D[topic].append((ts, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y, yaw(p.orientation),
                         m.twist.twist.linear.x, m.twist.twist.angular.z))
    elif types[topic].endswith('PoseStamped'):
        p = m.pose
        D[topic].append((ts, m.header.frame_id, p.position.x, p.position.y, yaw(p.orientation)))
    else:
        D[topic].append((ts, m.data))
pickle.dump(D, open(out, 'wb'))
for k, v in D.items():
    print(k, len(v))

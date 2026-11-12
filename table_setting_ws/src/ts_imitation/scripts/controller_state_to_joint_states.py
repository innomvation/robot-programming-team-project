#!/usr/bin/env python3
"""LIMO OMX 팔로워 피드백을 Cyclo 전용 JointState 토픽으로 복사한다.

LIMO의 /joint_states에는 팔 이외의 발행자가 섞일 수 있다. 이 노드는
/arm_controller/controller_state의 실제 feedback.positions만 사용한다.
팔에 명령을 보내지 않는다.

팔 컨테이너(Jazzy)에서 실행:
  python3 controller_state_to_joint_states.py
출력:
  /ts_imitation/arm_joint_states (sensor_msgs/msg/JointState)
"""

import math

JOINTS = (
    'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1',
)


def ordered_positions(joint_names, positions):
    """필수 6관절이 모두 있고 값이 유효할 때만 순서대로 반환한다."""
    if len(joint_names) != len(positions) or len(set(joint_names)) != len(joint_names):
        return None
    by_name = dict(zip(joint_names, positions))
    if any(name not in by_name for name in JOINTS):
        return None
    values = [float(by_name[name]) for name in JOINTS]
    return values if all(math.isfinite(value) for value in values) else None


def main():
    import rclpy
    from control_msgs.msg import JointTrajectoryControllerState
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    class ArmStateBridge(Node):
        def __init__(self):
            super().__init__('ts_imitation_arm_state_bridge')
            self.publisher = self.create_publisher(
                JointState, '/ts_imitation/arm_joint_states', 10
            )
            self.subscription = self.create_subscription(
                JointTrajectoryControllerState,
                '/arm_controller/controller_state',
                self.on_state,
                10,
            )
            self.invalid_count = 0

        def on_state(self, msg):
            values = ordered_positions(msg.joint_names, msg.feedback.positions)
            if values is None:
                self.invalid_count += 1
                if self.invalid_count == 1 or self.invalid_count % 100 == 0:
                    self.get_logger().warning(
                        '팔로워 피드백의 6관절 이름·위치를 확인할 수 없어 발행하지 않음 '
                        f'(누적 {self.invalid_count}회)'
                    )
                return

            out = JointState()
            out.header = msg.header
            if out.header.stamp.sec == 0 and out.header.stamp.nanosec == 0:
                out.header.stamp = self.get_clock().now().to_msg()
            out.name = list(JOINTS)
            out.position = values
            self.publisher.publish(out)

    rclpy.init()
    node = ArmStateBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

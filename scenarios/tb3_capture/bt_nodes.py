"""Receive an RViz goal and save the robot's starting pose."""

from copy import deepcopy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from modules.base_bt_nodes import (
    BTNodeList,
    Node,
    Status,
    Sequence,
    Fallback,
    ReactiveSequence,
    ReactiveFallback,
)
from modules.base_bt_nodes_ros import ActionWithROSAction, ConditionWithROSTopics


CUSTOM_ACTION_NODES = ["SaveHomePose", "MoveToGoal"]
CUSTOM_CONDITION_NODES = ["GoalReceived"]
BTNodeList.ACTION_NODES.extend(CUSTOM_ACTION_NODES)
BTNodeList.CONDITION_NODES.extend(CUSTOM_CONDITION_NODES)


class GoalReceived(ConditionWithROSTopics):
    """Wait for a goal that has not already finished or failed."""

    def __init__(self, name, agent):
        super().__init__(name, agent, [(PoseStamped, "/bt/goal_pose", "goal")])

    def _predicate(self, agent, blackboard):
        goal = self._cache.get("goal")
        if goal is None or goal is blackboard.get("handled_goal_pose"):
            return False
        blackboard["goal_pose"] = goal
        blackboard["home_pose"] = None
        self.ros.node.get_logger().info(
            f"Goal received on /bt/goal_pose: frame={goal.header.frame_id}, "
            f"x={goal.pose.position.x:.3f}, y={goal.pose.position.y:.3f}"
        )
        return True

    async def run(self, agent, blackboard):
        status = await super().run(agent, blackboard)
        if status == Status.FAILURE:
            # No new goal is an idle/waiting state, not a mission failure.
            self.status = Status.RUNNING
            blackboard[self.name]["status"] = self.status
            return self.status
        return status


class SaveHomePose(Node):
    """Save the latest AMCL pose in map coordinates before navigation starts."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Action"
        self.ros = agent.ros_bridge
        self._latest_pose = None
        self._subscription = self.ros.node.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._remember_pose,
            QoSProfile(
                depth=1,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                reliability=QoSReliabilityPolicy.RELIABLE,
            ),
        )

    def _remember_pose(self, message):
        self._latest_pose = message

    async def run(self, agent, blackboard):
        if self._latest_pose is None:
            self.status = Status.RUNNING
            return self.status

        home = PoseStamped()
        home.header = deepcopy(self._latest_pose.header)
        home.pose = deepcopy(self._latest_pose.pose.pose)
        blackboard["home_pose"] = home
        self.ros.node.get_logger().info(
            f"Home pose saved: frame={home.header.frame_id}, "
            f"x={home.pose.position.x:.3f}, y={home.pose.position.y:.3f}"
        )
        self.status = Status.SUCCESS
        return self.status


class MoveToGoal(ActionWithROSAction):
    """Send blackboard['goal_pose'] to Nav2 once and wait for its result."""

    def __init__(self, name, agent):
        super().__init__(name, agent, (NavigateToPose, "/navigate_to_pose"))
        self._active_goal_pose = None
        self._rejection_reason = None

    def _build_goal(self, agent, blackboard):
        pose = blackboard.get("goal_pose")
        if not isinstance(pose, PoseStamped) or not pose.header.frame_id:
            self.ros.node.get_logger().error("goal_pose must be a PoseStamped with a frame_id")
            blackboard["handled_goal_pose"] = pose
            blackboard["nav_result"] = "invalid_goal"
            return None

        self._active_goal_pose = pose
        request = NavigateToPose.Goal()
        # Keep RViz's simulation-time stamp; the bridge node does not set use_sim_time.
        request.pose = deepcopy(pose)
        self.ros.node.get_logger().info("Sending goal to /navigate_to_pose")
        return request

    def _on_goal_response(self, future):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._rejection_reason = str(exc)
            self._phase = "rejected"
            return
        if not goal_handle.accepted:
            self._rejection_reason = "Nav2 rejected the goal"
            self._phase = "rejected"
            return
        self._goal_handle = goal_handle
        self._result_future = goal_handle.get_result_async()
        self._phase = "running"

    async def run(self, agent, blackboard):
        if self._phase == "rejected":
            blackboard["handled_goal_pose"] = self._active_goal_pose
            blackboard["nav_result"] = "rejected"
            self.ros.node.get_logger().error(self._rejection_reason or "Nav2 goal failed")
            self._phase = "idle"
            self.status = Status.FAILURE
            return self.status
        return await super().run(agent, blackboard)

    def _interpret_result(self, result, agent, blackboard, status_code=None):
        blackboard["handled_goal_pose"] = self._active_goal_pose
        if status_code == GoalStatus.STATUS_SUCCEEDED:
            blackboard["nav_result"] = "succeeded"
            self.ros.node.get_logger().info("Nav2 goal succeeded")
            return Status.SUCCESS

        if status_code == GoalStatus.STATUS_CANCELED:
            blackboard["nav_result"] = "canceled"
        else:
            blackboard["nav_result"] = "aborted"
        self.ros.node.get_logger().error(f"Nav2 goal failed: {blackboard['nav_result']}")
        return Status.FAILURE

    def halt(self):
        # The Sequence halts its children after a completed result. Do not cancel
        # a goal that Nav2 has already completed.
        if self._phase in ("sending", "running"):
            super().halt()
        self._goal_handle = None
        self._result_future = None
        self._phase = "idle"

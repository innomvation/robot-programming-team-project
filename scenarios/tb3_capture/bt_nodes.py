"""Receive an RViz goal and save the robot's starting pose."""

from copy import deepcopy

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

from modules.base_bt_nodes import Node, Status
from modules.base_bt_nodes_ros import ConditionWithROSTopics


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
            10,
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

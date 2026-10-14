"""Receive an RViz goal and save the robot's starting pose."""

from copy import deepcopy
import math
import threading
import time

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
    AlwaysSuccess,
)
from modules.base_bt_nodes_ros import ActionWithROSAction, ConditionWithROSTopics


CUSTOM_ACTION_NODES = ["SaveHomePose", "MoveToGoal", "Return", "CaptureImage"]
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


class Return(ActionWithROSAction):
    """Navigate to blackboard['home_pose']; async callbacks never tick the BT.

    Timeouts use wall-clock seconds. The bridge must continue spinning after
    halt() so cancellation and late goal acceptance can be handled.
    """

    def __init__(self, name, agent):
        super().__init__(name, agent, (NavigateToPose, '/navigate_to_pose'))
        self._lock = threading.RLock()
        self._attempt = None
        self._pending = []
        self.server_timeout = 10.0
        self.response_timeout = 10.0
        self.navigation_timeout = 180.0

    def _build_goal(self, agent, blackboard):
        pose = blackboard.get('home_pose')
        if not isinstance(pose, PoseStamped) or not pose.header.frame_id:
            raise ValueError('home_pose must be PoseStamped with a frame_id')
        pose = deepcopy(pose)
        p, q = pose.pose.position, pose.pose.orientation
        if not all(math.isfinite(n) for n in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):
            raise ValueError('home_pose contains NaN or infinity')
        norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if not math.isfinite(norm) or norm < 1e-12:
            raise ValueError('home_pose quaternion must be nonzero')
        q.x /= norm; q.y /= norm; q.z /= norm; q.w /= norm
        # Latest available transform: no wall/simulation timestamp mismatch.
        pose.header.stamp.sec = 0
        pose.header.stamp.nanosec = 0
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.behavior_tree = ''
        return goal

    def _complete(self, attempt, result, message):
        attempt['done'] = True
        attempt['outcome'] = result
        attempt['message'] = message

    def _cancel(self, attempt):
        attempt['interrupted'] = True
        if attempt['handle'] is not None and not attempt['done'] and not attempt['cancel_sent']:
            try:
                future = attempt['handle'].cancel_goal_async()
                attempt['cancel_sent'] = True
                future.add_done_callback(lambda f: self._cancel_response(attempt, f))
            except Exception as exc:
                self.ros.node.get_logger().error(f'Return cancel request failed: {exc}')

    def _cancel_response(self, attempt, future):
        with self._lock:
            try:
                response = future.result()
                if not response.goals_canceling and not attempt['done']:
                    self.ros.node.get_logger().warning('Return cancel not accepted; waiting for terminal result')
            except Exception as exc:
                self.ros.node.get_logger().error(f'Return cancel response failed: {exc}')

    def _goal_response(self, attempt, future):
        with self._lock:
            try:
                handle = future.result()
                if not handle.accepted:
                    self._complete(attempt, 'rejected', 'Nav2 rejected the return goal')
                    return
                attempt['handle'] = handle
                result = handle.get_result_async()
                attempt['result_future'] = result
                result.add_done_callback(lambda f: self._result_response(attempt, f))
                if attempt['interrupted']:
                    self._cancel(attempt)
            except Exception as exc:
                self._complete(attempt, 'error', f'Nav2 goal response error: {exc}')

    def _result_response(self, attempt, future):
        with self._lock:
            try:
                response = future.result()
                attempt['action_status'] = response.status
                result = {GoalStatus.STATUS_SUCCEEDED:'succeeded',
                          GoalStatus.STATUS_CANCELED:'canceled',
                          GoalStatus.STATUS_ABORTED:'aborted'}.get(response.status, 'error')
                if attempt['interrupted'] and result == 'succeeded':
                    result = 'interrupted'
                self._complete(attempt, result, f'Nav2 return result: {result}')
            except Exception as exc:
                self._complete(attempt, 'error', f'Nav2 return result error: {exc}')

    def _publish_status(self, blackboard, status, outcome=None, message=None):
        self.status = status
        blackboard[self.name] = {'status': status}
        if outcome is not None:
            blackboard['return_result'] = outcome
            blackboard['return_error'] = message or ''
            self.ros.node.get_logger().info(f'Return: {outcome}: {message or ""}')
        return status

    async def run(self, agent, blackboard):
        with self._lock:
            now = time.monotonic()
            if self._attempt is None:
                self._attempt = dict(started=now, sent=None, handle=None,
                                     done=False, interrupted=False, cancel_sent=False,
                                     outcome=None, message='', action_status=None)
                try:
                    self._attempt['goal'] = self._build_goal(agent, blackboard)
                except Exception as exc:
                    self._complete(self._attempt, 'invalid_home', str(exc))
            attempt = self._attempt
            if attempt['done']:
                return self._publish_status(
                    blackboard, Status.SUCCESS if attempt['outcome']=='succeeded' else Status.FAILURE,
                    attempt['outcome'], attempt['message'])
            self._pending = [a for a in self._pending if not a['done']]
            if self._pending:
                if now-attempt['started'] >= self.server_timeout:
                    self._complete(attempt,'previous_goal_pending','Previous return goal has not terminated')
                    return self._publish_status(blackboard,Status.FAILURE,attempt['outcome'],attempt['message'])
                return self._publish_status(blackboard,Status.RUNNING)
            if attempt['sent'] is None:
                if not self.client.server_is_ready():
                    if now-attempt['started'] >= self.server_timeout:
                        self._complete(attempt,'server_timeout','Nav2 action server unavailable')
                        return self._publish_status(blackboard,Status.FAILURE,attempt['outcome'],attempt['message'])
                    return self._publish_status(blackboard,Status.RUNNING)
                try:
                    # Set sent time before callback registration; immediate responses are safe.
                    attempt['sent'] = now
                    future = self.client.send_goal_async(attempt['goal'])
                    attempt['send_future'] = future
                    future.add_done_callback(lambda f: self._goal_response(attempt, f))
                    self.ros.node.get_logger().info('Return: sending home_pose to /navigate_to_pose')
                except Exception as exc:
                    self._complete(attempt,'error',f'Nav2 send error: {exc}')
                    return self._publish_status(blackboard,Status.FAILURE,attempt['outcome'],attempt['message'])
            elif attempt['handle'] is None and now-attempt['sent'] >= self.response_timeout:
                self._cancel(attempt)
                return self._publish_status(blackboard,Status.FAILURE,'response_timeout','Late acceptance will be canceled')
            elif now-attempt['sent'] >= self.navigation_timeout:
                self._cancel(attempt)
                return self._publish_status(blackboard,Status.FAILURE,'navigation_timeout','Cancellation requested')
            if attempt['done']:
                return self._publish_status(blackboard,Status.SUCCESS if attempt['outcome']=='succeeded' else Status.FAILURE,
                                            attempt['outcome'],attempt['message'])
            return self._publish_status(blackboard,Status.RUNNING)

    def halt(self):
        with self._lock:
            attempt = self._attempt
            if attempt is not None and not attempt['done']:
                self._cancel(attempt)
                if attempt['sent'] is not None:
                    self._pending.append(attempt)
            self._attempt = None
            self.status = None

    @property
    def pending_navigation(self):
        with self._lock:
            attempts = self._pending + ([self._attempt] if self._attempt else [])
            return any(a['sent'] is not None and not a['done'] for a in attempts)


from std_srvs.srv import Trigger
from modules.base_bt_nodes_ros import ActionWithROSService


class CaptureImage(ActionWithROSService):
    """Call /capture_image (std_srvs/Trigger) once and wait for the saved photo.

    The capture_service package's capture_image_server node saves the latest
    camera image and returns its path in response.message. Timeouts use
    wall-clock seconds so a missing or stuck server ends in FAILURE instead of
    RUNNING forever.
    """

    def __init__(self, name, agent):
        super().__init__(name, agent, (Trigger, "/capture_image"))
        self.server_timeout = 10.0
        self.response_timeout = 5.0
        self._started = None

    def _build_request(self, agent, blackboard):
        return Trigger.Request()

    def _interpret_response(self, response, agent, blackboard):
        if response.success:
            self.ros.node.get_logger().info(f"Photo saved: {response.message}")
            return Status.SUCCESS
        self.ros.node.get_logger().error(f"Photo capture failed: {response.message}")
        return Status.FAILURE

    def _fail(self, reason):
        self.ros.node.get_logger().error(f"CaptureImage: {reason}")
        self.halt()
        self.status = Status.FAILURE
        return self.status

    async def run(self, agent, blackboard):
        now = time.monotonic()
        if self._started is None:
            self._started = now

        if not self._sent:
            if not self.client.service_is_ready():
                if now - self._started >= self.server_timeout:
                    return self._fail("/capture_image service unavailable")
                self.status = Status.RUNNING
                return self.status
            self._future = self.client.call_async(self._build_request(agent, blackboard))
            self._sent = True
            self._started = now
            self.status = Status.RUNNING
            return self.status

        if self._future.done():
            try:
                response = self._future.result()
            except Exception as exc:
                return self._fail(f"service call error: {exc}")
            self.status = self._interpret_response(response, agent, blackboard)
            self.halt()
            return self.status

        if now - self._started >= self.response_timeout:
            return self._fail("no response from /capture_image")
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        # Services cannot be canceled; a late response is simply ignored.
        super().halt()
        self._future = None
        self._started = None

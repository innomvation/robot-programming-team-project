"""Role 2: Return and Nav2 failure handling for the team's py_bt_ros scenario.

Integration owner registers Return in CUSTOM_ACTION_NODES / BTNodeList and
merges this class with role 1/3 classes. No registration lists are changed here.
"""
from copy import deepcopy
import math
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from modules.base_bt_nodes import Status
from modules.base_bt_nodes_ros import ActionWithROSAction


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

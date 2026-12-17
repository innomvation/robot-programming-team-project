#!/usr/bin/env python3
"""Robot I/O in one place: drive (cmd_vel), odom, arm (joint trajectory) and gripper, for the sim or the real robot.

Mode: ROBOT_MODE=sim|real (default: `mode` in config/robot_io.yaml). One key: RIO_<KEY>=value (e.g. RIO_ODOM_TOPIC=/odom).
  sim : /diffdrive_controller/cmd_vel TwistStamped, /diffdrive_controller/odom, gripper Float64MultiArray [g1, g2]
  real: /cmd_vel Twist, /odom (both 확인 필요), gripper GripperCommand action (omx_f) or gripper_joint_1 inside
        arm_controller (RIO_GRIPPER=arm_joint, omx_f_follower_ai)
Safety (real mode):
  - DRY_RUN=1 prints every command and sends nothing (any mode). Odom is faked by integrating the commands and kept
    in $DRY_RUN_STATE between processes (`robot_io.py reset-dry` puts it back to 0, 0, 0).
  - speed limits (max_linear / max_angular) clamp every cmd_vel, the arm moves arm_time_scale times slower
  - Ctrl+C, SIGTERM or any exception: zero velocity is sent before the process ends (atexit)
  - a 'yes' prompt before the first motion of a process unless REAL_CONFIRMED=1 (run_one_chopstick.sh asks once)
  - arm targets outside the real joint limits (omx_ik.check_limits) and gripper openings above gripper_open_max are refused
Plain rclpy only (ROS 2 Humble and Jazzy).

usage (CLI):
  robot_io.py info         print the mode and the settings in use
  robot_io.py stop         send zero velocity (a few times)
  robot_io.py confirm      ask 'yes' once (exit 1 otherwise)
  robot_io.py reset-dry    reset the fake odom of DRY_RUN
"""
import atexit
import json
import math
import os
import signal
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
CONFIG = os.path.join(HERE, '..', 'config', 'robot_io.yaml')
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


def settings():
    import yaml
    with open(os.environ.get('ROBOT_IO_CONFIG') or CONFIG) as f:
        c = yaml.safe_load(f)
    mode = os.environ.get('ROBOT_MODE') or c.get('mode', 'sim')
    if mode not in ('sim', 'real'):
        raise SystemExit('ROBOT_MODE must be sim or real, not %r' % mode)
    s = dict(c[mode])
    prof = os.environ.get('ROBOT_PROFILE')
    if prof:   # 11-02: e.g. ROBOT_PROFILE=fast -> the keys of `real_fast` override `real` (proposal, not the default)
        key = '%s_%s' % (mode, prof)
        if key not in c:
            raise SystemExit('ROBOT_PROFILE=%s: no section %r in robot_io.yaml' % (prof, key))
        s.update(c[key])
        s['profile'] = key
    for k, v in list(s.items()):
        e = os.environ.get('RIO_' + k.upper())
        if e is not None:
            s[k] = (e.lower() in ('1', 'true', 'yes')) if isinstance(v, bool) else type(v)(e) if v is not None else e
    s['mode'] = mode
    s['dry'] = os.environ.get('DRY_RUN', '0') == '1'
    return s


def rclpy_qos_best_effort():
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def dry_state_path():
    return os.environ.get('DRY_RUN_STATE') or os.path.join(tempfile.gettempdir(), 'ts_dry_odom_%d.json' % os.getuid())


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RobotIO:
    def __init__(self, name, odom=True):
        self.s = settings()
        self.mode, self.dry = self.s['mode'], self.s['dry']
        self.tag = '[%s%s]' % ('DRY ' if self.dry else '', self.mode)
        self.pose = {}
        self.last_odom_at = None
        self._moved = False
        self._confirmed = os.environ.get('REAL_CONFIRMED') == '1' or not self.s.get('confirm') or self.dry
        self._last_print = 0.0
        self._last_cmd = None
        self._closed = False
        import rclpy
        self.rclpy = rclpy
        if not rclpy.ok():
            try:   # keep the context alive on Ctrl+C so the zero velocity can still be sent
                from rclpy.signals import SignalHandlerOptions
                rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            except (ImportError, TypeError):
                rclpy.init()
        self.node = rclpy.create_node(name)
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
        atexit.register(self.close)
        self._pub_vel = self._pub_arm = self._pub_grip = self._grip_client = None
        if self.s['cmd_vel_stamped']:
            from geometry_msgs.msg import TwistStamped as V
        else:
            from geometry_msgs.msg import Twist as V
        self._V = V
        if not self.dry:
            self._pub_vel = self.node.create_publisher(V, self.s['cmd_vel_topic'], 10)
        if odom:
            if self.dry:
                self._load_dry()
            else:
                from nav_msgs.msg import Odometry
                self.node.create_subscription(Odometry, self.s['odom_topic'], self._on_odom, 10)

    # ---------------- odom
    def _on_odom(self, m):
        p = m.pose.pose
        self.pose.update(x=p.position.x, y=p.position.y, yaw=_yaw(p.orientation))
        self.last_odom_at = time.monotonic()

    def _load_dry(self):
        try:
            with open(dry_state_path()) as f:
                self.pose.update(json.load(f))
        except (OSError, ValueError):
            self.pose.update(x=0.0, y=0.0, yaw=0.0)
        self._t_dry = time.time()

    def _save_dry(self):
        if self.dry and 'x' in self.pose:
            with open(dry_state_path(), 'w') as f:
                json.dump({k: self.pose[k] for k in ('x', 'y', 'yaw')}, f)

    def wait_odom(self, timeout=10.0):
        t_end = time.time() + timeout
        while 'yaw' not in self.pose and time.time() < t_end:
            self.spin_once(0.1)
        return 'yaw' in self.pose

    def spin_once(self, timeout=0.0):
        if self.dry:
            if timeout:
                time.sleep(min(timeout, 0.001))
            return
        self.rclpy.spin_once(self.node, timeout_sec=timeout)

    # ---------------- safety
    def confirm(self):
        if self._confirmed:
            return
        msg = ('\n*** REAL ROBOT: the next command moves the LIMO / OMX-F. Clear the area, keep a hand on the e-stop.\n'
               '*** cmd_vel %s, arm %s, gripper %s. Type yes to continue: ' % (
                   self.s['cmd_vel_topic'], self.s['arm_topic'], self.s['gripper']))
        try:
            with open('/dev/tty', 'r+') as tty:
                tty.write(msg); tty.flush()
                ans = tty.readline().strip()
        except OSError:
            raise SystemExit('real mode needs a terminal for the confirmation (or REAL_CONFIRMED=1)')
        if ans != 'yes':
            raise SystemExit('not confirmed, nothing sent')
        self._confirmed = True

    def log(self, text):
        print('%s %s' % (self.tag, text), flush=True)

    # ---------------- drive
    def cmd_vel(self, vx=0.0, wz=0.0):
        lim_v, lim_w = float(self.s['max_linear']), float(self.s['max_angular'])
        vx, wz = max(-lim_v, min(lim_v, vx)), max(-lim_w, min(lim_w, wz))
        if vx or wz:
            self.confirm()
            self._moved = True
        if self.dry:
            now = time.time()
            dt = min(now - self._t_dry, 0.2) if 'x' in self.pose else 0.0
            if self._last_cmd and 'x' in self.pose:     # integrate the previous command (unicycle)
                v0, w0 = self._last_cmd
                self.pose['yaw'] += w0 * dt
                self.pose['x'] += v0 * dt * math.cos(self.pose['yaw'])
                self.pose['y'] += v0 * dt * math.sin(self.pose['yaw'])
            self._t_dry = now
            if (vx or wz) and (self._last_cmd in (None, (0.0, 0.0)) or now - self._last_print > 1.0):
                self.log('cmd_vel %s vx=%+.3f wz=%+.3f' % (self.s['cmd_vel_topic'], vx, wz))
                self._last_print = now
            self._last_cmd = (vx, wz)
            return
        m = self._V()
        t = m.twist if self.s['cmd_vel_stamped'] else m
        t.linear.x, t.angular.z = float(vx), float(wz)
        self._pub_vel.publish(m)
        self._last_cmd = (vx, wz)

    def stop(self, n=10, dt=0.05):
        if self.dry:
            if self._last_cmd not in (None, (0.0, 0.0)):
                self.cmd_vel(0.0, 0.0)
                self.log('cmd_vel 0 (stop)  fake odom x=%.4f y=%.4f yaw=%.2f' % (
                    self.pose.get('x', 0), self.pose.get('y', 0), math.degrees(self.pose.get('yaw', 0))))
            self._last_cmd = (0.0, 0.0)
            self._save_dry()
            return
        for _ in range(n):
            self.cmd_vel(0.0, 0.0)
            time.sleep(dt)

    # ---------------- arm
    def _arm_pub(self):
        if self._pub_arm is None and not self.dry:
            from trajectory_msgs.msg import JointTrajectory
            self._pub_arm = self.node.create_publisher(JointTrajectory, self.s['arm_topic'], 10)
            self._wait_sub(self._pub_arm, self.s['arm_topic'])
        return self._pub_arm

    def _wait_sub(self, pub, topic, timeout=5.0):
        t_end = time.time() + timeout
        while pub.get_subscription_count() == 0 and time.time() < t_end:
            time.sleep(0.05)
        if pub.get_subscription_count() == 0:
            if self.mode == 'real':
                raise RuntimeError('no subscriber on %s (controller not running?)' % topic)
            self.log('warning: no subscriber on %s yet' % topic)

    def _traj(self, names, q, t):
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        msg = JointTrajectory()
        msg.joint_names = list(names)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.time_from_start.sec = int(t)
        p.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        msg.points = [p]
        return msg

    def arm(self, q, t=2.0, wait=True):
        """Move joint1..5 to q in t seconds (scaled by arm_time_scale), then wait t."""
        import omx_ik
        q = [float(v) for v in q]
        if len(q) != 5:
            raise ValueError('arm needs 5 joint values, got %d' % len(q))
        omx_ik.check_limits(q)          # raises ValueError outside the real joint limits
        t = float(t) * float(self.s['arm_time_scale'])
        self.log('arm %s [%s] in %.1f s' % (self.s['arm_topic'], ', '.join('%.4f' % v for v in q), t))
        if self.dry:
            return
        self.confirm()
        pub = self._arm_pub()
        msg = self._traj(ARM_JOINTS, q, t)
        for i in range(int(self.s['arm_repeat'])):
            if i:
                time.sleep(0.5)
            pub.publish(msg)
        if wait:
            time.sleep(t)

    def arm_path(self, qs, t=2.0, wait=True):
        """Move joint1..5 through the poses qs (one trajectory, points evenly spaced over t, scaled by arm_time_scale),
        published once (the subscriber is confirmed first). 11-02: replaces one process + 3 re-publishes per pose."""
        import omx_ik
        qs = [[float(v) for v in q] for q in qs]
        for q in qs:
            if len(q) != 5:
                raise ValueError('arm needs 5 joint values, got %d' % len(q))
            omx_ik.check_limits(q)
        t = float(t) * float(self.s['arm_time_scale'])
        self.log('arm %s %d point(s) in %.2f s -> [%s]' % (self.s['arm_topic'], len(qs), t, ', '.join('%.4f' % v for v in qs[-1])))
        if self.dry:
            return
        self.confirm()
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        msg = JointTrajectory()
        msg.joint_names = list(ARM_JOINTS)
        for i, q in enumerate(qs):
            p = JointTrajectoryPoint()
            p.positions = q
            tt = t * (i + 1) / len(qs)
            p.time_from_start.sec = int(tt)
            p.time_from_start.nanosec = int(round((tt - int(tt)) * 1e9))
            msg.points.append(p)
        self._arm_pub().publish(msg)
        if wait:
            time.sleep(t)

    def joint_position(self, name, timeout=3.0):
        """Latest position of one joint from joint_states_topic (default /joint_states), None if none arrives."""
        if self.dry:
            return None
        from sensor_msgs.msg import JointState
        box = {}
        sub = self.node.create_subscription(JointState, self.s.get('joint_states_topic', '/joint_states'),
                                            lambda m: box.update(zip(m.name, m.position)), 10)
        t_end = time.time() + timeout
        while name not in box and time.time() < t_end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(sub)
        return box.get(name)

    def now(self):
        """Sim time from /clock when TS_CLOCK=sim (check scripts), else wall time."""
        if os.environ.get('TS_CLOCK') != 'sim' or self.dry:
            return time.time()
        from rosgraph_msgs.msg import Clock
        box = {}
        sub = self.node.create_subscription(Clock, '/clock', lambda m: box.update(t=m.clock.sec + m.clock.nanosec * 1e-9),
                                            rclpy_qos_best_effort())
        t_end = time.time() + 3.0
        while 't' not in box and time.time() < t_end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(sub)
        return box.get('t', 0.0)

    # ---------------- gripper
    def gripper(self, g1, g2=None, ramp=0.0, g_from=None):
        """gripper_joint_1 position (rad; + = open). g2 only for the sim forward controller (default -g1).
        ramp > 0 (s): move slowly from g_from (11-02 paper cups: a fast close kicked the 5 g cup out of the fingers);
        forward controller = interpolated targets at 20 Hz, arm_joint = trajectory time, action = final target only."""
        g1 = float(g1)
        g2 = -g1 if g2 is None else float(g2)
        ramp = float(ramp or 0.0)
        cap = float(self.s['gripper_open_max'])
        if g1 > cap + 1e-9:
            raise ValueError('gripper %.3f above gripper_open_max %.3f (refused)' % (g1, cap))
        kind = self.s['gripper']
        if kind == 'forward':
            self.log('gripper %s [%.3f, %.3f]' % (self.s['gripper_topic'], g1, g2))
        elif kind == 'action':
            self.log('gripper action %s position=%.3f max_effort=%.1f' % (
                self.s['gripper_action'], g1, float(self.s['gripper_max_effort'])))
        elif kind == 'arm_joint':
            self.log('gripper %s gripper_joint_1=%.3f in %.1f s' % (self.s['arm_topic'], g1, max(ramp, float(self.s['gripper_time']))))
        else:
            raise ValueError('unknown gripper type %r (forward | action | arm_joint)' % kind)
        if self.dry:
            return
        self.confirm()
        if kind == 'forward':
            from std_msgs.msg import Float64MultiArray
            if self._pub_grip is None:
                self._pub_grip = self.node.create_publisher(Float64MultiArray, self.s['gripper_topic'], 10)
                self._wait_sub(self._pub_grip, self.s['gripper_topic'])
            if ramp > 0 and g_from is not None:
                n = max(1, int(ramp * 20))
                for i in range(1, n + 1):
                    a = float(g_from) + (g1 - float(g_from)) * i / n
                    self._pub_grip.publish(Float64MultiArray(data=[a, -a if g2 == -g1 else g2]))
                    time.sleep(ramp / n)
            m = Float64MultiArray(data=[g1, g2])
            for i in range(int(self.s['gripper_repeat'])):
                if i:
                    time.sleep(0.2)
                self._pub_grip.publish(m)
        elif kind == 'action':
            self._gripper_action(g1)
        else:   # follower_ai: partial goal with only gripper_joint_1 (allow_partial_joints_goal: true)
            t = max(ramp, float(self.s['gripper_time']))
            self._arm_pub().publish(self._traj(['gripper_joint_1'], [g1], t))
            time.sleep(t)

    def _gripper_action(self, pos, timeout=8.0):
        from rclpy.action import ActionClient
        from control_msgs.action import GripperCommand
        if self._grip_client is None:
            self._grip_client = ActionClient(self.node, GripperCommand, self.s['gripper_action'])
        if not self._grip_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('no GripperCommand server on %s' % self.s['gripper_action'])
        goal = GripperCommand.Goal()
        goal.command.position = float(pos)
        goal.command.max_effort = float(self.s['gripper_max_effort'])
        fut = self._grip_client.send_goal_async(goal)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        h = fut.result()
        if h is None or not h.accepted:
            raise RuntimeError('gripper goal rejected')
        res = h.get_result_async()
        self.rclpy.spin_until_future_complete(self.node, res, timeout_sec=timeout)
        r = res.result()
        if r is None:
            self.log('gripper: no result in %.0f s (continuing)' % timeout)
        else:   # holding a stick usually ends as stalled, not reached_goal: both are fine
            self.log('gripper result: position=%.3f stalled=%s reached_goal=%s' % (
                r.result.position, r.result.stalled, r.result.reached_goal))

    # ---------------- end
    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            if self._moved or self._last_cmd not in (None, (0.0, 0.0)):
                self.stop()
            elif self.dry:
                self._save_dry()
        finally:
            try:
                self.node.destroy_node()
                if self.rclpy.ok():
                    self.rclpy.shutdown()
            except Exception:
                pass


def main(a):
    cmd = a[0] if a else 'info'
    if cmd == 'reset-dry':
        p = dry_state_path()
        with open(p, 'w') as f:
            json.dump({'x': 0.0, 'y': 0.0, 'yaw': 0.0}, f)
        print('fake odom reset: %s' % p)
        return 0
    if cmd == 'info':
        s = settings()
        for k in sorted(s):
            print('%s: %s' % (k, s[k]))
        return 0
    rio = RobotIO('robot_io_cli', odom=False)
    if cmd == 'stop':
        rio._moved = True    # always send the zeros
        rio.stop(n=20)
        rio.log('zero velocity sent on %s' % rio.s['cmd_vel_topic'])
    elif cmd == 'confirm':
        rio._confirmed = False
        rio.confirm()
        print('confirmed')
    else:
        print(__doc__)
        return 1
    rio.close()
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))

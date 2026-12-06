#!/usr/bin/env python3
"""Rehabilitation exercise controller for the 4-DoF ULE.

Runs a therapy session of passive range-of-motion exercises on the patient's
right arm. Each repetition is a minimum-jerk trajectory (smooth, bell-shaped
velocity, like natural human reaching) sent to rehab_trajectory_controller
(control_msgs/FollowJointTrajectory).

Joint mapping (from the URDF, home = arm hanging, elbow at 90 deg):
  Rev1  shoulder abduction   0 .. -1.22 rad  (negative = arm out to the side)
  Rev2  shoulder flexion     0 .. -2.09 rad  (negative = arm forward/up)
  Rev3  elbow               -0.70 .. 1.57 rad (negative = flex, positive = extend)
  Rev4  wrist rotation      -1.13 .. 1.05 rad
  Rev5  shoulder rotation   -1.05 .. 0.79 rad (positive = internal; sim only)

Safety:
  * targets are clamped to the joint limits minus a margin;
  * the controller aborts a repetition when tracking error exceeds the path
    tolerance in controllers.yaml (patient resisting/spasm). The arm is then
    held where it is, and range of motion for that exercise is reduced by 10 %;
  * /rehab/stop (std_srvs/Trigger) stops the session and holds the arm.
    /rehab/start (re)starts it.

Status (JSON in std_msgs/String) is published on /rehab/status.

Parameters:
  exercises     list of exercise names to run in order (see EXERCISES)
  repetitions   repetitions per exercise                       [3]
  cycle_time    seconds for one out-and-back repetition         [6.0]
  hold_time     seconds to hold at the end of the range         [1.0]
  rest_time     seconds between exercises                       [2.0]
  rom_scale     fraction of each exercise's range, 0.1..1.0     [0.8]
  autostart     start the session as soon as the controller is up [true]
"""
import json
import threading

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['Rev1', 'Rev2', 'Rev3', 'Rev4', 'Rev5']
LIMITS = [(-1.22173, 0.0), (-2.094395, 0.0), (-0.698132, 1.570796), (-1.134464, 1.047198),
          (-1.047198, 0.785398)]
MARGIN = 0.05  # rad kept clear of every hard limit
HOME = [0.0, 0.0, 0.0, 0.0, 0.0]

# name: (start pose, end pose) in rad [Rev1, Rev2, Rev3, Rev4, Rev5]
EXERCISES = {
    'shoulder_flexion':   ([0.0, 0.0, 0.0, 0.0, 0.0], [0.0, -1.9, 0.0, 0.0, 0.0]),
    'shoulder_abduction': ([0.0, 0.0, 0.0, 0.0, 0.0], [-1.1, 0.0, 0.0, 0.0, 0.0]),
    'shoulder_rotation':  ([0.0, 0.0, 0.0, 0.0, -0.9], [0.0, 0.0, 0.0, 0.0, 0.7]),
    'elbow_flexion':      ([0.0, 0.0, 1.4, 0.0, 0.0], [0.0, 0.0, -0.6, 0.0, 0.0]),
    'wrist_rotation':     ([0.0, 0.0, 0.0, -1.0, 0.0], [0.0, 0.0, 0.0, 0.95, 0.0]),
    'reach_forward':      ([0.0, 0.0, -0.5, 0.0, 0.0], [0.0, -1.2, 1.15, 0.0, 0.0]),
    'diagonal_reach':     ([0.0, 0.0, -0.4, 0.5, 0.0], [-0.7, -1.4, 0.9, -0.5, 0.0]),
}

SAMPLE_DT = 0.1  # s between trajectory points


def clamp(q):
    return [min(max(v, lo + MARGIN), hi - MARGIN) for v, (lo, hi) in zip(q, LIMITS)]


def to_duration(t):
    return Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))


def min_jerk_points(q0, q1, duration, t_offset):
    """Points for a minimum-jerk move q0 -> q1, times offset by t_offset."""
    n = max(2, int(round(duration / SAMPLE_DT)))
    pts = []
    for i in range(1, n + 1):
        tau = i / n
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / duration
        pts.append(JointTrajectoryPoint(
            positions=[a + (b - a) * s for a, b in zip(q0, q1)],
            velocities=[(b - a) * ds for a, b in zip(q0, q1)],
            time_from_start=to_duration(t_offset + tau * duration)))
    return pts


class RehabController(Node):
    def __init__(self):
        super().__init__('rehab_controller')
        self.declare_parameter('exercises', list(EXERCISES.keys()))
        self.declare_parameter('repetitions', 3)
        self.declare_parameter('cycle_time', 6.0)
        self.declare_parameter('hold_time', 1.0)
        self.declare_parameter('rest_time', 2.0)
        self.declare_parameter('rom_scale', 0.8)
        self.declare_parameter('autostart', True)

        cb = ReentrantCallbackGroup()
        self.client = ActionClient(
            self, FollowJointTrajectory,
            '/rehab_trajectory_controller/follow_joint_trajectory', callback_group=cb)
        self.status_pub = self.create_publisher(String, '/rehab/status', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10,
                                 callback_group=cb)
        self.create_service(Trigger, '/rehab/start', self.on_start, callback_group=cb)
        self.create_service(Trigger, '/rehab/stop', self.on_stop, callback_group=cb)

        self.q = None                 # latest measured joint positions
        self.goal_handle = None
        self.stop_event = threading.Event()
        self.session = None
        self.status = {'state': 'idle'}

        if self.get_parameter('autostart').value:
            self.start_session()

    # ---------------------------------------------------------------- ROS IO
    def on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.q = [pos[j] for j in JOINTS]

    def publish_status(self, **kw):
        self.status.update(kw)
        self.status_pub.publish(String(data=json.dumps(self.status)))

    def on_start(self, _req, res):
        res.success = self.start_session()
        res.message = 'session started' if res.success else 'session already running'
        return res

    def on_stop(self, _req, res):
        self.stop_event.set()
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.hold()
        res.success, res.message = True, 'stopped; holding current position'
        return res

    # ------------------------------------------------------------ motion
    def start_session(self):
        if self.session is not None and self.session.is_alive():
            return False
        self.stop_event.clear()
        self.session = threading.Thread(target=self.run_session, daemon=True)
        self.session.start()
        return True

    def execute(self, points):
        """Send a trajectory and block until done. Returns True on success."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory(joint_names=JOINTS, points=points)
        done = threading.Event()
        outcome = {}

        def on_result(fut):
            r = fut.result()
            outcome['ok'] = (r.status == GoalStatus.STATUS_SUCCEEDED
                             and r.result.error_code == 0)
            outcome['msg'] = r.result.error_string or f'status {r.status}'
            done.set()

        def on_goal(fut):
            gh = fut.result()
            if not gh.accepted:
                outcome.update(ok=False, msg='goal rejected')
                done.set()
                return
            self.goal_handle = gh
            gh.get_result_async().add_done_callback(on_result)

        self.client.send_goal_async(goal).add_done_callback(on_goal)
        done.wait()
        self.goal_handle = None
        if not outcome['ok'] and not self.stop_event.is_set():
            self.get_logger().warn(f'trajectory aborted: {outcome["msg"]}')
        return outcome['ok']

    def move_to(self, q, duration):
        start = self.q or HOME
        return self.execute(min_jerk_points(start, clamp(q), duration, 0.0))

    def hold(self):
        if self.q is not None:
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = JointTrajectory(joint_names=JOINTS, points=[
                JointTrajectoryPoint(positions=list(self.q), velocities=[0.0] * len(JOINTS),
                                     time_from_start=to_duration(0.3))])
            self.client.send_goal_async(goal)
        self.publish_status(state='holding')

    def sleep(self, t):
        return not self.stop_event.wait(t)

    # ----------------------------------------------------------- session
    def run_session(self):
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        reps, cycle = int(p('repetitions')), float(p('cycle_time'))
        hold, rest = float(p('hold_time')), float(p('rest_time'))
        rom = min(max(float(p('rom_scale')), 0.1), 1.0)
        names = [e for e in p('exercises') if e in EXERCISES]
        for e in set(p('exercises')) - set(EXERCISES):
            self.get_logger().error(f'unknown exercise "{e}" (known: {list(EXERCISES)})')

        self.get_logger().info('waiting for rehab_trajectory_controller ...')
        self.client.wait_for_server()
        while self.q is None and not self.stop_event.is_set():
            self.sleep(0.1)

        self.publish_status(state='homing', exercise=None, rep=0, reps=reps)
        if not self.move_to(HOME, 3.0):
            return self.hold()

        for name in names:
            start, end = EXERCISES[name]
            scale = rom
            self.get_logger().info(f'exercise: {name}  ({reps} reps, ROM {scale:.0%})')
            self.publish_status(state='positioning', exercise=name, rep=0, rom_scale=scale)
            if not self.move_to(start, 3.0):
                return self.hold()
            rep = 0
            while rep < reps:
                if self.stop_event.is_set():
                    return
                q0 = clamp(start)
                q1 = clamp([a + (b - a) * scale for a, b in zip(start, end)])
                pts = min_jerk_points(q0, q1, cycle / 2, 0.0)
                pts += min_jerk_points(q1, q1, hold, cycle / 2)       # hold at end range
                pts += min_jerk_points(q1, q0, cycle / 2, cycle / 2 + hold)
                self.publish_status(state='exercising', exercise=name, rep=rep + 1,
                                    rom_scale=scale)
                if self.execute(pts):
                    rep += 1
                    self.get_logger().info(f'  {name}: rep {rep}/{reps} done')
                    continue
                if self.stop_event.is_set():
                    return
                # Tracking error too large: hold, back off ROM by 10 %, retry the rep.
                self.hold()
                scale = max(0.1, scale * 0.9)
                self.get_logger().warn(f'  {name}: resistance detected, ROM -> {scale:.0%}')
                if not self.sleep(rest) or not self.move_to(start, 3.0):
                    return self.hold()
            self.publish_status(state='resting', exercise=name)
            if not self.sleep(rest):
                return

        self.publish_status(state='cooldown', exercise=None)
        self.move_to(HOME, 3.0)
        self.publish_status(state='done')
        self.get_logger().info('therapy session complete')


def main():
    # Handle Ctrl-C ourselves so the arm can be told to hold before shutdown.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RehabController()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.stop_event.set()
        if node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
        node.hold()
        node.get_logger().info('interrupted: holding current position')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

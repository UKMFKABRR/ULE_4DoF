"""Central command node for the exoskeleton.

Every input (GUI sliders, pose tracking, sine test, your own nodes) publishes
joint *targets* to ``/ule/joint_targets`` (sensor_msgs/JointState, any subset
of Rev1..Rev4, positions in radians). This node:

* clamps each target to the URDF joint limits (minus a small safety margin),
* limits how fast the setpoint may move (``max_velocity``, rad/s),
* streams the result to the ros2_control ``arm_controller``
  (JointTrajectoryController, effort interface + PID) at ``rate`` Hz,
* publishes the setpoint it is sending on ``/ule/joint_setpoint`` so you can
  plot command vs. state (like the ROS1 Rev1_position_controller plots),
* offers ``~/home`` (std_srvs/Trigger) to drive every joint back to 0 rad.

    ros2 run ule_python joint_commander
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ule_python.joint_limits import HOME_POSITION, JOINT_NAMES, clamp


class JointCommander(Node):

    def __init__(self):
        super().__init__('joint_commander')

        self.declare_parameter('rate', 50.0)
        self.declare_parameter('max_velocity', 1.5)
        self.declare_parameter('limit_margin', 0.01)
        self.declare_parameter('controller_topic', '/arm_controller/joint_trajectory')

        self.rate = float(self.get_parameter('rate').value)
        self.max_velocity = float(self.get_parameter('max_velocity').value)
        self.margin = float(self.get_parameter('limit_margin').value)
        topic = self.get_parameter('controller_topic').value

        self.setpoint = None          # what we are currently commanding
        self.target = dict(HOME_POSITION)
        self.have_target = False

        self.traj_pub = self.create_publisher(JointTrajectory, topic, 10)
        self.setpoint_pub = self.create_publisher(JointState, '/ule/joint_setpoint', 10)
        self.create_subscription(JointState, '/ule/joint_targets', self.on_target, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)
        self.create_service(Trigger, '~/home', self.on_home)
        self.create_timer(1.0 / self.rate, self.on_timer)

        self.get_logger().info(
            f'Listening on /ule/joint_targets, commanding {topic} at {self.rate:.0f} Hz '
            f'(max {self.max_velocity:.2f} rad/s)')

    def on_joint_state(self, msg):
        # Start the setpoint from where the arm really is, to avoid a jump.
        if self.setpoint is None:
            positions = dict(zip(msg.name, msg.position))
            if all(name in positions for name in JOINT_NAMES):
                self.setpoint = {name: positions[name] for name in JOINT_NAMES}
                if not self.have_target:
                    self.target = dict(self.setpoint)

    def on_target(self, msg):
        if len(msg.name) != len(msg.position):
            self.get_logger().warn('Ignoring JointState with mismatched name/position lengths')
            return
        for name, position in zip(msg.name, msg.position):
            if name in self.target:
                self.target[name] = clamp(name, float(position), self.margin)
            else:
                self.get_logger().warn(f'Unknown joint "{name}"', throttle_duration_sec=5.0)
        self.have_target = True

    def on_home(self, request, response):
        self.target = dict(HOME_POSITION)
        self.have_target = True
        response.success = True
        response.message = 'Moving all joints to 0 rad'
        return response

    def on_timer(self):
        if self.setpoint is None or not self.have_target:
            return  # wait for /joint_states and a first target

        max_step = self.max_velocity / self.rate
        for name in JOINT_NAMES:
            error = self.target[name] - self.setpoint[name]
            step = max(-max_step, min(max_step, error))
            self.setpoint[name] += step

        point = JointTrajectoryPoint()
        point.positions = [self.setpoint[name] for name in JOINT_NAMES]
        point.velocities = [0.0] * len(JOINT_NAMES)
        point.time_from_start = Duration(seconds=2.0 / self.rate).to_msg()

        traj = JointTrajectory()
        traj.joint_names = list(JOINT_NAMES)
        traj.points = [point]
        self.traj_pub.publish(traj)

        sp = JointState()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.name = list(JOINT_NAMES)
        sp.position = list(point.positions)
        self.setpoint_pub.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    node = JointCommander()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

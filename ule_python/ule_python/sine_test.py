"""Sinusoidal motion test for one joint (ROS 2 port of gazebo_python.py).

The original published math.sin(i) on Rev1 at 10 Hz, which asked for
positions outside Rev1's limits (-70..0 deg). This version oscillates
inside the joint's range instead.

    ros2 run ule_python sine_test
    ros2 run ule_python sine_test --ros-args -p joint:=Rev3 -p frequency:=0.2
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ule_python.joint_limits import JOINT_LIMITS
from ule_python.targets import TARGET_TOPIC, make_target_msg


class SineTest(Node):

    def __init__(self):
        super().__init__('sine_test')
        self.declare_parameter('joint', 'Rev1')
        self.declare_parameter('frequency', 0.1)    # Hz
        self.declare_parameter('amplitude', 0.8)    # fraction of half the joint range
        self.declare_parameter('rate', 10.0)        # Hz, same as the ROS1 script

        self.joint = self.get_parameter('joint').value
        if self.joint not in JOINT_LIMITS:
            raise ValueError(f'Unknown joint {self.joint}, use one of {list(JOINT_LIMITS)}')
        self.frequency = float(self.get_parameter('frequency').value)
        amplitude = float(self.get_parameter('amplitude').value)
        lower, upper = JOINT_LIMITS[self.joint]
        self.center = 0.5 * (lower + upper)
        self.amplitude = amplitude * 0.5 * (upper - lower)

        self.pub = self.create_publisher(JointState, TARGET_TOPIC, 10)
        self.start = self.get_clock().now()
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)
        self.get_logger().info(
            f'{self.joint}: center {self.center:.2f} rad, amplitude {self.amplitude:.2f} rad, '
            f'{self.frequency:.2f} Hz')

    def on_timer(self):
        t = (self.get_clock().now() - self.start).nanoseconds * 1e-9
        position = self.center + self.amplitude * math.sin(2.0 * math.pi * self.frequency * t)
        self.pub.publish(make_target_msg(self, {self.joint: position}))


def main(args=None):
    rclpy.init(args=args)
    node = SineTest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

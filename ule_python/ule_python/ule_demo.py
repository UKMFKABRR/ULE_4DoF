#!/usr/bin/env python3
"""ROS 2 demo: drive the 5 ULE joints through smooth sinusoidal motions
inside their joint limits (ROS 2 port of scripts/gazebo_python.py)."""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

# (lower, upper) limits from ule_assembly.xacro, joints Rev1..Rev5
# (order of position_controller's joints; Rev5 = shoulder rotation, sim only)
LIMITS = [(-1.22173, 0.0), (-2.094395, 0.0), (-0.698132, 1.570796), (-1.134464, 1.047198),
          (-1.047198, 0.785398)]


class UleDemo(Node):
    def __init__(self):
        super().__init__('ule_demo')
        self.pub = self.create_publisher(Float64MultiArray, '/position_controller/commands', 10)
        self.t = 0.0
        self.create_timer(0.02, self.tick)  # 50 Hz

    def tick(self):
        cmd = []
        for i, (lo, hi) in enumerate(LIMITS):
            mid, amp = (lo + hi) / 2, 0.45 * (hi - lo)
            cmd.append(mid + amp * math.sin(0.5 * self.t + i * math.pi / 2))
        self.pub.publish(Float64MultiArray(data=cmd))
        self.t += 0.02


def main():
    rclpy.init()
    rclpy.spin(UleDemo())


if __name__ == '__main__':
    main()

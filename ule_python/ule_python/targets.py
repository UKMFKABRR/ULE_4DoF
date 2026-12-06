"""Helper for publishing joint targets to the joint_commander node."""
from sensor_msgs.msg import JointState

TARGET_TOPIC = '/ule/joint_targets'


def make_target_msg(node, targets):
    """Build a JointState from a {joint_name: position_rad} dict."""
    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.name = list(targets.keys())
    msg.position = [float(v) for v in targets.values()]
    return msg

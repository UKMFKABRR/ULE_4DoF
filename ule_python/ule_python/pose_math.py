"""Pure functions used by pose_teleop (no ROS / OpenCV imports, easy to test)."""
import math


def calculate_angle(a, b, c):
    """Angle ABC in degrees (0..180) for 2-D points a, b, c.

    Same formula as calculate_angle() in the original ROS1 main.py.
    """
    radians = math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(a[1] - b[1], a[0] - b[0])
    angle = abs(math.degrees(radians))
    if angle > 180.0:
        angle = 360.0 - angle
    return angle


def body_angles(shoulder, elbow, wrist, hip, pinky):
    """Return (elbow_deg, shoulder_deg, wrist_deg) from 2-D landmarks."""
    elbow_deg = calculate_angle(shoulder, elbow, wrist)
    shoulder_deg = calculate_angle(elbow, shoulder, hip)
    wrist_deg = 180.0 - calculate_angle(pinky, wrist, elbow)
    return elbow_deg, shoulder_deg, wrist_deg


def angles_to_joint_targets(elbow_deg, shoulder_deg, wrist_deg, shoulder_offset_deg=20.0,
                            elbow_offset_deg=90.0):
    """Map human joint angles to exoskeleton joint targets (radians).

    Mapping kept from the ROS1 main.py (which used pi = 22/7; math.pi here):
        Rev1 (shoulder) = -(shoulder - 20 deg)
        Rev3 (elbow)    =  elbow - 90 deg
        Rev4 (wrist)    =  wrist
    Rev2 is not driven by the camera.
    """
    return {
        'Rev1': -math.radians(shoulder_deg - shoulder_offset_deg),
        'Rev3': math.radians(elbow_deg - elbow_offset_deg),
        'Rev4': math.radians(wrist_deg),
    }


class LowPassFilter:
    """First-order exponential smoothing per joint; alpha=1 disables it."""

    def __init__(self, alpha):
        self.alpha = alpha
        self.state = {}

    def __call__(self, values):
        out = {}
        for name, value in values.items():
            prev = self.state.get(name, value)
            out[name] = prev + self.alpha * (value - prev)
        self.state.update(out)
        return out

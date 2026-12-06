import math

import pytest

from ule_python.joint_limits import JOINT_LIMITS, clamp
from ule_python.pose_math import (
    LowPassFilter, angles_to_joint_targets, body_angles, calculate_angle)


def test_calculate_angle_right_angle():
    assert calculate_angle((1, 0), (0, 0), (0, 1)) == pytest.approx(90.0)


def test_calculate_angle_straight_line():
    assert calculate_angle((-1, 0), (0, 0), (1, 0)) == pytest.approx(180.0)


def test_calculate_angle_is_never_above_180():
    assert calculate_angle((1, -0.01), (0, 0), (1, 0.01)) <= 180.0


def test_mapping_matches_ros1_script():
    # ROS1: Rev1 = -(shoulder-20), Rev3 = elbow-90, Rev4 = wrist  (degrees -> rad)
    t = angles_to_joint_targets(elbow_deg=120, shoulder_deg=50, wrist_deg=10)
    assert t['Rev1'] == pytest.approx(math.radians(-30))
    assert t['Rev3'] == pytest.approx(math.radians(30))
    assert t['Rev4'] == pytest.approx(math.radians(10))
    assert 'Rev2' not in t


def test_body_angles_arm_hanging_straight():
    # Image coordinates (y down): shoulder above elbow above wrist, hip below shoulder
    shoulder, elbow, wrist = (0.5, 0.3), (0.5, 0.45), (0.5, 0.6)
    hip, pinky = (0.5, 0.7), (0.5, 0.65)
    elbow_deg, shoulder_deg, wrist_deg = body_angles(shoulder, elbow, wrist, hip, pinky)
    assert elbow_deg == pytest.approx(180.0)
    assert shoulder_deg == pytest.approx(0.0)
    assert wrist_deg == pytest.approx(0.0)


def test_clamp_to_limits():
    lower, upper = JOINT_LIMITS['Rev1']
    assert clamp('Rev1', 5.0) == upper
    assert clamp('Rev1', -5.0) == lower
    assert clamp('Rev1', -5.0, margin=0.01) == pytest.approx(lower + 0.01)


def test_low_pass_filter():
    f = LowPassFilter(0.5)
    assert f({'Rev1': 1.0})['Rev1'] == 1.0
    assert f({'Rev1': 0.0})['Rev1'] == 0.5

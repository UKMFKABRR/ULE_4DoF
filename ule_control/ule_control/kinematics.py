"""Joint definitions and forward kinematics of the (simulated 5-DoF) ULE.

Numbers are copied from ule_assembly_description/urdf/ule_assembly.xacro:
keep them in sync if the URDF changes.
"""
import math

import numpy as np

# Command order used by rehab_trajectory_controller (controllers.yaml)
JOINTS = ['Rev1', 'Rev2', 'Rev3', 'Rev4', 'Rev5']
R1, R2, R3, R4, R5 = range(5)  # indices into a joint vector

LIMITS = np.array([
    (-1.22173, 0.0),        # Rev1 shoulder abduction (negative = abduct)
    (-2.094395, 0.0),       # Rev2 shoulder flexion   (negative = flex)
    (-0.698132, 1.570796),  # Rev3 elbow (0 = 90 deg flexed, positive = extend)
    (-1.134464, 1.047198),  # Rev4 wrist/handle rotation
    (-1.047198, 0.785398),  # Rev5 shoulder rotation (positive = internal; sim only)
])
MARGIN = 0.05  # rad kept clear of each hard limit
HOME = np.zeros(5)


def clamp(q):
    return np.clip(q, LIMITS[:, 0] + MARGIN, LIMITS[:, 1] - MARGIN)


# --- anatomical angles (degrees) shown in the GUI --------------------------
# (label, joint index, function rad -> clinical degrees)
CLINICAL = [
    ('Shoulder abduction (+) / adduction', R1, lambda q: -math.degrees(q)),
    ('Shoulder flexion (+) / extension', R2, lambda q: -math.degrees(q)),
    ('Shoulder internal (+) / external rotation', R5, lambda q: math.degrees(q)),
    ('Elbow flexion (+) / extension', R3, lambda q: 90.0 - math.degrees(q)),
]


# --- forward kinematics ----------------------------------------------------
def _trans(x, y, z):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def _rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    T = np.eye(4)
    if axis == 'x':
        T[1:3, 1:3] = [[c, -s], [s, c]]
    elif axis == 'y':
        T[0, 0], T[0, 2], T[2, 0], T[2, 2] = c, s, -s, c
    else:
        T[:2, :2] = [[c, -s], [s, c]]
    return T


# Hand centre on the handle (patient_hand in patient_arm.xacro), in Solid_5 frame
HAND_OFFSET = np.array([0.052, 0.0, 0.06, 1.0])


def hand_position(q):
    """Hand centre in the robot's `world` frame (m) for joint vector q."""
    T = (_trans(-0.023592, -0.100266, 0.352837) @ _rot('x', q[R1])      # Rev1
         @ _trans(0.09697, -0.103, 2.9e-05) @ _rot('y', q[R2])          # Rev2
         @ _trans(0.0, 0.038, -0.20) @ _rot('z', q[R5])                 # Rev5
         @ _trans(-2.9e-05, -0.026, -0.02497) @ _rot('y', q[R3])        # Rev3
         @ _trans(0.25, 0.03, -0.008) @ _rot('z', q[R4]))               # Rev4
    return (T @ HAND_OFFSET)[:3]


def hand_path(Q):
    return np.array([hand_position(q) for q in Q])

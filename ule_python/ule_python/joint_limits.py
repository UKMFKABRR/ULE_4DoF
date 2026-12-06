"""Joint names and limits of the exoskeleton.

Values are copied from the <limit> tags in
ule_assembly_description/urdf/ule_assembly_core.xacro (radians).
"""
import math

JOINT_NAMES = ('Rev1', 'Rev2', 'Rev3', 'Rev4')

# name -> (lower, upper) in radians
JOINT_LIMITS = {
    'Rev1': (-1.22173, 0.0),        # shoulder flexion/extension   (-70 .. 0 deg)
    'Rev2': (-2.094395, 0.0),       # shoulder abduction/adduction (-120 .. 0 deg)
    'Rev3': (-0.698132, 1.570796),  # elbow flexion/extension      (-40 .. 90 deg)
    'Rev4': (-1.134464, 1.047198),  # wrist                        (-65 .. 60 deg)
}

JOINT_LABELS = {
    'Rev1': 'Shoulder flex/ext (Rev1)',
    'Rev2': 'Shoulder abd/add (Rev2)',
    'Rev3': 'Elbow flex/ext (Rev3)',
    'Rev4': 'Wrist (Rev4)',
}

HOME_POSITION = {name: 0.0 for name in JOINT_NAMES}


def clamp(name, value, margin=0.0):
    """Clamp ``value`` (rad) to the limits of joint ``name``, shrunk by ``margin``."""
    lower, upper = JOINT_LIMITS[name]
    return min(max(value, lower + margin), upper - margin)


def limits_deg(name):
    lower, upper = JOINT_LIMITS[name]
    return math.degrees(lower), math.degrees(upper)

#!/usr/bin/env python3
"""Static standing therapist from Gazebo's actor human (stand.dae), in scrubs.

Usage:  python3 tools/pose_therapist.py [out_dir]   (default: ../meshes/patient)
Writes therapist_{scrubs,skin,shoes}.dae already placed in the world frame of
rehab_actor_room.world: standing at STAND, facing FACE (the patient's exercising arm).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from skin import Skinned  # noqa: E402
from pose_patient import write_dae  # noqa: E402

SRC = '/usr/share/gazebo-11/media/models/stand.dae'
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', 'patient')
STAND = (0.25, -1.55)      # where the therapist stands (world x, y), ~1.4 m away
FACE = (0.30, -0.15)       # what they look at (patient's right arm)

PARTS = {
    'scrubs': (['Hips', 'LHipJoint', 'RHipJoint', 'LeftUpLeg', 'RightUpLeg', 'LeftLeg',
                'RightLeg', 'LowerBack', 'Spine', 'Spine1', 'LeftShoulder', 'RightShoulder',
                'LeftArm', 'RightArm'], (0.30, 0.62, 0.55)),
    'skin': (['Head', 'Neck', 'Neck1', 'LeftForeArm', 'LeftHand', 'LeftFingerBase',
              'LeftHandIndex1', 'LThumb', 'RightForeArm', 'RightHand', 'RightFingerBase',
              'RightHandIndex1', 'RThumb'], (0.80, 0.62, 0.50)),
    'shoes': (['LeftFoot', 'LeftToeBase', 'RightFoot', 'RightToeBase'], (0.95, 0.95, 0.95)),
}


def main():
    sk = Skinned(SRC)
    Wm = sk.world(sk.frame_locals(0))
    V = sk.skin(Wm)
    toe = (Wm['LeftToeBase'][:3, 3] + Wm['RightToeBase'][:3, 3]) / 2
    foot = (Wm['LeftFoot'][:3, 3] + Wm['RightFoot'][:3, 3]) / 2
    heading = math.atan2(toe[1] - foot[1], toe[0] - foot[0])
    want = math.atan2(FACE[1] - STAND[1], FACE[0] - STAND[0])
    a = want - heading
    R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    hips = Wm['Hips'][:3, 3]
    V = (V - [hips[0], hips[1], 0]) @ R.T
    V += [STAND[0], STAND[1], -V[:, 2].min()]          # feet on the floor

    dom = sk.W.argmax(1)
    part_of = {}
    for part, (bones, _) in PARTS.items():
        for b in bones:
            part_of[sk.joints.index(b)] = part
    vp = np.array([part_of.get(d, 'scrubs') for d in dom])
    tri = np.array([max(set(p), key=list(p).count) for p in vp[sk.F]])
    os.makedirs(OUT, exist_ok=True)
    for part, (_, rgb) in PARTS.items():
        F = sk.F[tri == part]
        used = np.unique(F)
        remap = -np.ones(len(V), int)
        remap[used] = np.arange(len(used))
        path = os.path.join(OUT, f'therapist_{part}.dae')
        write_dae(path, V[used], remap[F], rgb)
        print(f'{os.path.basename(path):22s} tris {len(F):5d}  bbox {V[used].min(0).round(2)} '
              f'{V[used].max(0).round(2)}')


if __name__ == '__main__':
    main()

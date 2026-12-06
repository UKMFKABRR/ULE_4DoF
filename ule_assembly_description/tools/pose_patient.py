#!/usr/bin/env python3
"""Pose Gazebo's actor human (sitting.dae) as the ULE patient and export meshes.

Usage:  python3 tools/pose_patient.py [out_dir]   (default: ../meshes/patient)
Needs Gazebo Classic 11 media (/usr/share/gazebo-11/media/models/sitting.dae) and numpy.

Outputs (DAE with per-vertex normals and an embedded colour):
  <pkg>/meshes/patient/patient_body.dae            static seated body (world frame)
  <pkg>/meshes/patient/patient_upper_arm.dae       right upper arm  (Solid_3 frame)
  <pkg>/meshes/patient/patient_forearm.dae         right forearm    (Solid_4 frame)
  <pkg>/meshes/patient/patient_hand.dae            right hand       (Solid_5 frame)
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from skin import Skinned  # noqa: E402

SRC = '/usr/share/gazebo-11/media/models/sitting.dae'
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', 'patient')
MOUNT_Z = 0.65                       # robot base height in rehab_actor_room.world
SCALE = 1.0                          # 1.0 = the 1.75 m actor; seat height follows

# exoskeleton landmarks, robot frame (zero pose)
SHOULDER = np.array([0.073, -0.132, 0.353])   # humeral head (Rev1 x Rev2 axes)
# elbow and wrist at the same height and y: the forearm lies parallel to the forearm
# brace (Solid_4 runs along x), resting on its platform (top z 0.108)
ELBOW = np.array([0.073, -0.166, 0.146])      # above the Rev3 axis
WRIST = np.array([0.300, -0.166, 0.146])      # just behind the Rev4 axis
POST = np.array([0.413, -0.161, 0.150])       # vertical grip post on Solid_5
LINK_ORIGIN = {
    'Solid_3_v1_1': np.array([0.073378, -0.203266, 0.352866]),
    'Solid_4_v1_1': np.array([0.073349, -0.191266, 0.127896]),
    'Solid_5_v1_1': np.array([0.323349, -0.161266, 0.119896]),
}
GRIP_R = 0.016            # finger wrap radius: post radius 0.015 + 1 mm (snug grip)
KNUCKLE = 0.58            # knuckle line, fraction of hand length from the wrist
FINGER_WRAP, THUMB_WRAP, THUMB_BACK = 3.6, 1.6, 0.045   # wrap angles (rad), thumb base offset
ARMREST_TOP = 0.675                  # left armrest (world z), centre y 0.27

GROUPS = {   # mesh part -> (bones, colour)
    'skin': (['Head', 'Neck', 'Neck1', 'LeftForeArm', 'LeftHand', 'LeftFingerBase',
              'LeftHandIndex1', 'LThumb'], (0.87, 0.70, 0.58)),
    'gown': (['Spine', 'Spine1', 'LowerBack', 'LeftShoulder', 'RightShoulder', 'LeftArm'],
             (0.55, 0.72, 0.85)),
    'pants': (['Hips', 'LHipJoint', 'RHipJoint', 'LeftUpLeg', 'RightUpLeg', 'LeftLeg',
               'RightLeg'], (0.25, 0.27, 0.32)),
    'shoes': (['LeftFoot', 'LeftToeBase', 'RightFoot', 'RightToeBase'], (0.87, 0.70, 0.58)),  # barefoot
    'upper_arm': (['RightArm'], (0.55, 0.72, 0.85)),
    'forearm': (['RightForeArm'], (0.87, 0.70, 0.58)),
    'hand': (['RightHand', 'RightFingerBase', 'RightHandIndex1', 'RThumb'], (0.87, 0.70, 0.58)),
}


def rot_between(a, b):
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else -np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1 / (1 + c))


def axis_rot(axis, deg):
    axis = axis / np.linalg.norm(axis)
    a = np.radians(deg)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


class Poser:
    def __init__(self, s, frame=97):
        self.s = s
        self.loc = s.frame_locals(frame)
        self.scale = {}          # bone -> stretch factor along its axis
        self.uscale = {}         # bone -> uniform scale about its origin

    def world(self):
        return self.s.world(self.loc)

    def pos(self, j):
        return self.world()[j][:3, 3]

    def rotate_world(self, j, R):
        """Rotate bone j (and its subtree) by world rotation R about its origin."""
        Wm = self.world()
        p = Wm[j][:3, 3]
        new = Wm[j].copy()
        new[:3, :3] = R @ Wm[j][:3, :3]
        new[:3, 3] = p
        par = self.s.parent[j]
        self.loc[j] = np.linalg.inv(Wm[par]) @ new if par else new

    def aim(self, j, child, target):
        p, c = self.pos(j), self.pos(child)
        self.rotate_world(j, rot_between(c - p, target - p))

    def stretch(self, j, child, length):
        """Scale bone j along its axis so |j -> child| == length."""
        cur = np.linalg.norm(self.pos(child) - self.pos(j))
        k = length / cur
        self.loc[child] = self.loc[child].copy()
        self.loc[child][:3, 3] *= k
        u = self.loc[child][:3, 3] / np.linalg.norm(self.loc[child][:3, 3])
        self.scale[j] = (u, self.scale.get(j, (u, 1.0))[1] * k)

    def skin(self):
        sk = self.s
        Wm = self.world()
        Vh = np.c_[sk.V, np.ones(len(sk.V))] @ sk.bsm.T
        out = np.zeros((len(sk.V), 3))
        for ji, j in enumerate(sk.joints):
            w = sk.W[:, ji]
            if not w.any():
                continue
            S = np.eye(4)
            if j in self.scale:
                u, k = self.scale[j]
                S[:3, :3] += (k - 1) * np.outer(u, u)
            if j in self.uscale:
                S[:3, :3] *= self.uscale[j]
            M = Wm[j] @ S @ sk.ibm[ji]
            out += w[:, None] * (Vh @ M.T)[:, :3]
        return out


def write_dae(path, V, F, rgb):
    # per-vertex normals (area weighted)
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    N = np.zeros_like(V)
    for k in range(3):
        np.add.at(N, F[:, k], fn)
    N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
    r, g, b = rgb
    pos = ' '.join(f'{v:.5f}' for v in V.ravel())
    nrm = ' '.join(f'{v:.4f}' for v in N.ravel())
    idx = ' '.join(str(i) for i in F.ravel())
    name = os.path.splitext(os.path.basename(path))[0]
    open(path, 'w').write(f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><contributor><authoring_tool>pose_patient.py (from Gazebo actor sitting.dae)</authoring_tool></contributor>
    <unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_effects><effect id="fx"><profile_COMMON><technique sid="common"><phong>
    <ambient><color>{r*0.6:.3f} {g*0.6:.3f} {b*0.6:.3f} 1</color></ambient>
    <diffuse><color>{r:.3f} {g:.3f} {b:.3f} 1</color></diffuse>
    <specular><color>0.08 0.08 0.08 1</color></specular><shininess><float>8</float></shininess>
  </phong></technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="mat" name="mat"><instance_effect url="#fx"/></material></library_materials>
  <library_geometries><geometry id="g" name="{name}"><mesh>
    <source id="p"><float_array id="pa" count="{V.size}">{pos}</float_array>
      <technique_common><accessor source="#pa" count="{len(V)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="n"><float_array id="na" count="{N.size}">{nrm}</float_array>
      <technique_common><accessor source="#na" count="{len(N)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <vertices id="v"><input semantic="POSITION" source="#p"/><input semantic="NORMAL" source="#n"/></vertices>
    <triangles material="mat" count="{len(F)}"><input semantic="VERTEX" source="#v" offset="0"/><p>{idx}</p></triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="s"><node id="{name}"><instance_geometry url="#g">
    <bind_material><technique_common><instance_material symbol="mat" target="#mat"/></technique_common></bind_material>
  </instance_geometry></node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
''')




def main():
    sk = Skinned(SRC)
    P = Poser(sk)
    P0 = P.skin()

    # --- scale so the seated shoulder sits at the exo shoulder above the seat
    hips = P.pos('Hips')
    under = P0[(np.abs(P0[:, 0] - hips[0]) < 0.08) & (np.abs(P0[:, 1] - hips[1]) < 0.12)]
    seat_body = under[:, 2].min()
    sh_body = P.pos('RightArm')
    sh_world = SHOULDER + [0, 0, MOUNT_Z]
    s = SCALE
    off = sh_world - s * sh_body
    print(f'seat top should be at z {seat_body * s + off[2]:.3f}, '
          f'feet at z {P0[:, 2].min() * s + off[2]:.3f}')
    to_body = lambda w: (np.asarray(w) - off) / s           # noqa: E731
    print(f'scale {s:.3f} (person ~{1.75*s:.2f} m), offset {off.round(3)}')

    # --- right arm into the exoskeleton
    el, wr, post = (to_body(x + [0, 0, MOUNT_Z]) for x in (ELBOW, WRIST, POST))
    P.aim('RightArm', 'RightForeArm', el)
    P.stretch('RightArm', 'RightForeArm', np.linalg.norm(el - P.pos('RightArm')))
    P.aim('RightForeArm', 'RightHand', wr)
    P.stretch('RightForeArm', 'RightHand', np.linalg.norm(wr - P.pos('RightForeArm')))
    # hand: thumb-up hammer grip around the vertical post. The wrist is fixed (forearm
    # parallel to the brace), so scale the hand until its finger crease reaches the
    # post, then turn it about the vertical so the crease sits on the post.
    k_hand = 1.0
    for _ in range(4):
        P.uscale['RightHand'] = k_hand
        hf = hand_frame(sk, P)                   # finger/thumb/palm axes, bone frame
        R_hand = np.linalg.inv(np.c_[hf['f'], hf['n'], hf['t']])   # -> world x, y, z
        set_world_rot(P, 'RightHand', R_hand)
        p_local = hf['k'] * hf['f'] + (hf['palm'] + GRIP_R) * hf['n'] + hf['tc'] * hf['t']
        d, target = R_hand @ p_local, post - wr
        k_hand *= np.hypot(*target[:2]) / np.hypot(*d[:2])
    phi = np.arctan2(target[1], target[0]) - np.arctan2(d[1], d[0])
    R_hand = axis_rot(np.array([0, 0, 1.0]), np.degrees(phi)) @ R_hand
    set_world_rot(P, 'RightHand', R_hand)
    grip_z = (P.pos('RightHand') + R_hand @ p_local)[2] * s + off[2] - MOUNT_Z
    print(f'hand scale {k_hand:.2f}, wrist turned {np.degrees(phi):+.1f} deg towards the post, '
          f'finger-stack centre z {grip_z:.3f} (post spans 0.125..0.215)')
    hand_bend = (hf, R_hand)
    axis = (P.pos('RightHand') + R_hand @ (hf['k'] * hf['f'] + (hf['palm'] + GRIP_R) * hf['n']))
    axis = axis * s + off - [0, 0, MOUNT_Z]
    print(f'finger curl axis at x {axis[0]:.4f} y {axis[1]:.4f} (post centre {POST[0]} {POST[1]})')

    # --- left forearm resting on the armrest
    lsh = P.pos('LeftArm')
    lel = lsh + np.array([0.03, 0.01, -0.235 / s * 1.0])
    P.aim('LeftArm', 'LeftForeArm', lel)
    lw = to_body([0.43, 0.27, ARMREST_TOP + 0.03])
    P.aim('LeftForeArm', 'LeftHand', lw)
    lhd = P.pos('LeftHand')
    P.aim('LeftHand', 'LeftHandIndex1', lhd + np.array([1.0, -0.1, -0.15]))

    V = P.skin()
    V = curl_fingers(sk, P, V, *hand_bend)
    V = V * s + off                                           # world frame
    # --- assign triangles to parts by dominant bone
    dom = sk.W.argmax(1)
    bone_part = {}
    for part, (bones, _) in GROUPS.items():
        for b in bones:
            bone_part[sk.joints.index(b)] = part
    tri_part = np.array([max(set(t), key=list(t).count) for t in
                         (tuple(bone_part.get(dom[v], 'gown') for v in f) for f in sk.F)])
    os.makedirs(OUT, exist_ok=True)
    frames = {'upper_arm': 'Solid_3_v1_1', 'forearm': 'Solid_4_v1_1', 'hand': 'Solid_5_v1_1'}
    vert_part = np.array([bone_part.get(d, 'gown') for d in dom])
    arm = ('upper_arm', 'forearm', 'hand')
    for part, (_, rgb) in GROUPS.items():
        if part in arm:
            # arm segments also take the seam triangles they share with a
            # neighbour, so no gap opens at the shoulder, elbow or wrist
            F = sk.F[(vert_part[sk.F] == part).any(1)]
        else:
            F = sk.F[tri_part == part]
        used = np.unique(F)
        remap = -np.ones(len(V), int)
        remap[used] = np.arange(len(used))
        Vp = V[used].copy()
        if part in frames:                                      # link frame
            Vp -= LINK_ORIGIN[frames[part]] + [0, 0, MOUNT_Z]
            fname = f'patient_{part}.dae'
        else:
            fname = f'patient_body_{part}.dae'
        write_dae(os.path.join(OUT, fname), Vp, remap[F], rgb)
        print(f'{fname:28s} tris {len(F):5d}  bbox {Vp.min(0).round(3)} {Vp.max(0).round(3)}')

    Wm = P.world()
    for j in ('RightArm', 'RightForeArm', 'RightHand', 'RightHandIndex1', 'Hips', 'Head',
              'LeftArm', 'LeftHand'):
        print(f'  {j:16s} world {(Wm[j][:3, 3] * s + off).round(3)}')


def set_world_rot(P, j, R):
    P.rotate_world(j, R @ P.world()[j][:3, :3].T)


def hand_frame(sk, P):
    """Finger (f), thumb-side (t) and palm-normal (n) axes in the RightHand bone frame,
    knuckle distance k, palm surface offset along n, finger-stack centre along t."""
    V = P.skin()
    H = P.world()['RightHand']
    ids = sk.W[:, sk.joints.index('RightHand')] > 0.5
    L = (np.linalg.inv(H) @ np.c_[V[ids], np.ones(ids.sum())].T).T[:, :3]
    _, _, vt = np.linalg.svd(L - L.mean(0), full_matrices=False)
    f = vt[0] * np.sign(L.mean(0) @ vt[0])
    a2 = vt[1]
    u, w = L @ f, L @ a2
    span = u.max() - u.min()
    near = (u > u.min() + 0.2 * span) & (u < u.min() + 0.7 * span)
    tips = u > u.min() + 0.85 * span
    # thumb side: where the palm region sticks out beyond the fingertip band
    # thumb side: where the palm region sticks out beyond the fingertip band
    # (checked visually in Gazebo: the opposite sign put the thumb down)
    t = -a2 if (w[near].max() - w[tips].max()) > (w[tips].min() - w[near].min()) else a2
    t = t - (t @ f) * f
    t /= np.linalg.norm(t)
    n = np.cross(t, f)                       # right hand: palm normal = thumb x fingers
    k = u.min() + KNUCKLE * span
    fingers = L[u > k] @ t
    # palmar surface at the finger roots (excluding the thumb), so the curled
    # fingers wrap tangent to the post rather than around the thenar bulge
    w_t = L @ t
    root = (u > k) & (u < k + 0.02) & (w_t <= fingers.max())
    palm = (L[root] @ n).max()
    return dict(f=f, t=t, n=n, k=k, palm=palm, tc=(fingers.min() + fingers.max()) / 2,
                tmax=fingers.max(), H=H)


def curl_fingers(sk, P, V, hf, R_hand):
    """Wrap finger vertices around an axis parallel to t (the vertical post).

    Each finger is first straightened (thickness measured from its own palmar
    surface along its length), then shortened so it ends exactly after wrapping
    `wrap` radians around a cylinder of radius R tangent to the palm."""
    H = P.world()['RightHand']
    ids = sk.W[:, sk.joints.index('RightHand')] > 0.5
    L = (np.linalg.inv(H) @ np.c_[V, np.ones(len(V))].T).T[:, :3]
    u, v, w = L @ hf['f'], L @ hf['n'], L @ hf['t']
    out = L.copy()
    for sel, k0, R, wrap in (
            (ids & (u > hf['k']) & (w <= hf['tmax'] + 0.004), hf['k'], GRIP_R, FINGER_WRAP),
            (ids & (w > hf['tmax'] + 0.004) & (u > hf['k'] - THUMB_BACK), hf['k'] - THUMB_BACK,
             GRIP_R + 0.010, THUMB_WRAP)):
        if not sel.any():
            continue
        d = u[sel] - k0
        # palmar surface of each finger: split the finger stack into bands along t,
        # take the highest v in 4 mm slices of d and fit a smooth quadratic
        vs, ws = v[sel], w[sel]
        nb = 4 if wrap == FINGER_WRAP else 1
        edges = np.linspace(ws.min(), ws.max() + 1e-9, nb + 1)
        h = np.zeros_like(vs)
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = (ws >= lo) & (ws < hi)
            if m.sum() < 6:
                continue
            bins = np.floor(d[m] / 0.004).astype(int)
            bd = [d[m][bins == b].mean() for b in np.unique(bins)]
            bt = [vs[m][bins == b].max() for b in np.unique(bins)]
            fit = np.polyfit(bd, bt, min(2, len(bd) - 1))
            h[m] = np.minimum(vs[m] - np.polyval(fit, d[m]), 0.002)
        d = d * min(1.0, wrap * R / max(d.max(), 1e-6))          # shorten to fit
        th = d / R
        r = R - h
        nu = k0 + r * np.sin(th)
        nv = hf['palm'] + R - r * np.cos(th)
        out[sel] = (nu[:, None] * hf['f'] + nv[:, None] * hf['n'] + w[sel][:, None] * hf['t'])
    return (H @ np.c_[out, np.ones(len(out))].T).T[:, :3]


def bone_centroid(sk, P, bone):
    V = P.skin()
    w = sk.W[:, sk.joints.index(bone)]
    return (V * w[:, None]).sum(0) / w.sum()



def signed_angle(a, b, axis):
    axis = axis / np.linalg.norm(axis)
    a = a - axis * np.dot(a, axis)
    b = b - axis * np.dot(b, axis)
    a /= np.linalg.norm(a)
    b /= np.linalg.norm(b)
    return np.degrees(np.arctan2(np.dot(np.cross(a, b), axis), np.dot(a, b)))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Generates worlds/rehab_actor_room.world (for rehab_actor.launch.py) (plain SDF).

Usage:  python3 tools/gen_world.py [out.world]   (default: ../worlds/rehab_actor_room.world)
"""
import math
import sys

SKIN = (0.87, 0.70, 0.58)
GOWN = (0.55, 0.72, 0.85)
PANTS = (0.25, 0.27, 0.32)
SHOE = (0.12, 0.12, 0.12)
HAIR = (0.15, 0.10, 0.07)
SCRUBS = (0.30, 0.62, 0.55)


def mat(c, a=1.0):
    r, g, b = c
    return (f'<material><ambient>{r} {g} {b} {a}</ambient>'
            f'<diffuse>{r} {g} {b} {a}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def geom(kind, dims):
    if kind == 'box':
        return f'<box><size>{dims[0]} {dims[1]} {dims[2]}</size></box>'
    if kind == 'cyl':
        return f'<cylinder><radius>{dims[0]}</radius><length>{dims[1]}</length></cylinder>'
    if kind == 'sph':
        return f'<sphere><radius>{dims[0]}</radius></sphere>'
    raise ValueError(kind)


def fmt(p):
    return ' '.join(f'{v:.4g}' for v in p)


class Model:
    def __init__(self, name, pose=(0, 0, 0, 0, 0, 0)):
        self.name, self.pose, self.parts, self.extra = name, pose, [], {}

    def add(self, name, kind, dims, pose, color, collide=True, extra=''):
        self.parts.append((name, kind, dims, pose, color, collide))
        self.extra[name] = extra

    def sdf(self):
        out = [f'  <model name="{self.name}">', '    <static>true</static>',
               f'    <pose>{fmt(self.pose)}</pose>', '    <link name="link">']
        for name, kind, dims, pose, color, collide in self.parts:
            g = geom(kind, dims)
            out.append(f'      <visual name="{name}"><pose>{fmt(pose)}</pose>'
                       f'<geometry>{g}</geometry>{mat(color)}{self.extra[name]}</visual>')
            if collide:
                out.append(f'      <collision name="{name}_c"><pose>{fmt(pose)}</pose>'
                           f'<geometry>{g}</geometry></collision>')
        out += ['    </link>', '  </model>']
        return '\n'.join(out)


def segment(m, name, a, b, r, color, collide=False):
    """Cylinder from point a to point b."""
    d = [b[i] - a[i] for i in range(3)]
    L = math.sqrt(sum(v * v for v in d))
    c = [(a[i] + b[i]) / 2 for i in range(3)]
    pitch = math.acos(d[2] / L)
    yaw = math.atan2(d[1], d[0])
    m.add(name, 'cyl', (r, L), (*c, 0, pitch, yaw), color, collide)


models = []

# --- Room: floor, walls, ceiling-free (for camera view) -------------------
room = Model('rehab_room')
room.add('floor', 'box', (8, 7, 0.02), (0.5, 0, -0.01, 0, 0, 0), (0.80, 0.78, 0.72))
room.add('mat_zone', 'box', (2.0, 1.2, 0.012), (-1.8, -1.9, 0.006, 0, 0, 0), (0.25, 0.45, 0.70))
WALL = (0.93, 0.93, 0.88)
room.add('wall_n', 'box', (8, 0.1, 2.8), (0.5, 3.5, 1.4, 0, 0, 0), WALL)
room.add('wall_s', 'box', (8, 0.1, 2.8), (0.5, -3.5, 1.4, 0, 0, 0), WALL)
room.add('wall_w', 'box', (0.1, 7, 2.8), (-3.5, 0, 1.4, 0, 0, 0), WALL)
room.add('skirting_n', 'box', (8, 0.12, 0.12), (0.5, 3.44, 0.06, 0, 0, 0), (0.35, 0.55, 0.60))
room.add('skirting_w', 'box', (0.12, 7, 0.12), (-3.44, 0, 0.06, 0, 0, 0), (0.35, 0.55, 0.60))
room.add('window', 'box', (2.0, 0.02, 1.0), (1.2, 3.44, 1.6, 0, 0, 0), (0.60, 0.80, 0.95))
models.append(room)

# --- ULE mount pedestal + rehab chair (robot base sits on top at z=0.65) --
chair = Model('rehab_chair')
STEEL, BLUE = (0.55, 0.57, 0.60), (0.15, 0.30, 0.55)
chair.add('mount_plate', 'box', (0.55, 0.6, 0.03), (0.15, 0.02, 0.015, 0, 0, 0), STEEL)
chair.add('mount_column', 'box', (0.14, 0.14, 0.62), (-0.048, -0.011, 0.34, 0, 0, 0), STEEL)
chair.add('mount_cap', 'box', (0.24, 0.24, 0.02), (-0.048, -0.011, 0.64, 0, 0, 0), STEEL)
# seat and lumbar pad stop at y = -0.10 so the exoskeleton arm swings freely beside them
chair.add('seat', 'box', (0.44, 0.35, 0.06), (0.30, 0.075, 0.475, 0, 0, 0), BLUE)
chair.add('lumbar', 'box', (0.04, 0.30, 0.10), (0.03, 0.06, 0.56, 0, 0, 0), BLUE)
for i, (x, y) in enumerate([(0.12, -0.07), (0.12, 0.22), (0.48, -0.07), (0.48, 0.22)]):
    chair.add(f'leg{i}', 'cyl', (0.02, 0.445), (x, y, 0.2225, 0, 0, 0), STEEL)
chair.add('armrest_l', 'box', (0.36, 0.08, 0.03), (0.30, 0.29, 0.66, 0, 0, 0), BLUE)
chair.add('footrest', 'box', (0.38, 0.50, 0.065), (0.64, 0.08, 0.0325, 0, 0, 0), (0.30, 0.30, 0.34))
chair.add('armrest_post_l', 'cyl', (0.015, 0.16), (0.30, 0.29, 0.58, 0, 0, 0), STEEL)
models.append(chair)

# --- Seated patient: Gazebo actor human (sitting.dae) posed by pose_patient.py.
# Visual only; the right arm is part of the ULE model (urdf/patient_arm_actor.xacro).
class RawModel:
    def __init__(self, text):
        self.text = text

    def sdf(self):
        return self.text


_parts = ''.join(
    f'      <visual name="{part}"><geometry><mesh>'
    f'<uri>model://ule_assembly_description/meshes/patient/patient_body_{part}.dae</uri>'
    f'</mesh></geometry></visual>\n' for part in ('skin', 'gown', 'pants', 'shoes'))
models.append(RawModel(f"""  <model name="patient">
    <static>true</static>
    <link name="body">
{_parts}    </link>
  </model>"""))

# --- Therapy table with reach targets in front of the patient -------------
t = Model('therapy_table', (1.05, 0.0, 0, 0, 0, 0))
WOOD = (0.72, 0.58, 0.42)
t.add('top', 'box', (0.6, 1.1, 0.04), (0, 0, 0.72, 0, 0, 0), WOOD)
for i, (x, y) in enumerate([(-0.27, -0.5), (-0.27, 0.5), (0.27, -0.5), (0.27, 0.5)]):
    t.add(f'leg{i}', 'box', (0.04, 0.04, 0.70), (x, y, 0.35, 0, 0, 0), STEEL)
for i, (y, c) in enumerate([(-0.35, (0.9, 0.2, 0.2)), (-0.1, (0.95, 0.75, 0.1)),
                            (0.15, (0.2, 0.7, 0.3)), (0.4, (0.2, 0.4, 0.9))]):
    t.add(f'cone{i}', 'cyl', (0.035, 0.12), (-0.15, y, 0.80, 0, 0, 0), c)
t.add('pegboard', 'box', (0.25, 0.25, 0.03), (0.1, 0.0, 0.755, 0, 0, 0), (0.95, 0.95, 0.95))
models.append(t)

# --- Feedback monitor facing the patient ----------------------------------
mon = Model('feedback_monitor', (1.75, 0.0, 0, 0, 0, 0))
mon.add('base', 'cyl', (0.25, 0.03), (0, 0, 0.015, 0, 0, 0), (0.2, 0.2, 0.2))
mon.add('pole', 'cyl', (0.03, 1.2), (0, 0, 0.62, 0, 0, 0), (0.3, 0.3, 0.3))
mon.add('frame', 'box', (0.05, 0.95, 0.58), (0, 0, 1.35, 0, 0, 0), (0.05, 0.05, 0.05))
# the screen shows the live session display rendered by ule_control/rehab_monitor
# (joint trajectories, target vs patient) through the gazebo_ros_video plugin
VIDEO = ('<plugin name="session_display" filename="libgazebo_ros_video.so">'
         '<ros><remapping>~/image_raw:=/rehab/monitor_image</remapping></ros>'
         '<height>450</height><width>800</width></plugin>')
# the plugin draws the image on the visual's local +z face, image right along local +x
# and image up along local +y: orient them to the patient's view (-x, right = -y, up = z)
mon.add('screen', 'box', (0.88, 0.495, 0.005), (-0.028, 0, 1.35, math.pi / 2, 0, -math.pi / 2),
        (0.10, 0.35, 0.55), extra=VIDEO)
models.append(mon)

# --- Treatment bed --------------------------------------------------------
bed = Model('treatment_bed', (-1.8, 2.4, 0, 0, 0, 0))
bed.add('frame', 'box', (1.9, 0.7, 0.08), (0, 0, 0.55, 0, 0, 0), STEEL)
bed.add('mattress', 'box', (1.9, 0.7, 0.12), (0, 0, 0.65, 0, 0, 0), (0.15, 0.45, 0.45))
bed.add('pillow', 'box', (0.3, 0.5, 0.08), (-0.75, 0, 0.75, 0, 0, 0), (0.95, 0.95, 0.95))
for i, (x, y) in enumerate([(-0.85, -0.3), (-0.85, 0.3), (0.85, -0.3), (0.85, 0.3)]):
    bed.add(f'leg{i}', 'box', (0.05, 0.05, 0.51), (x, y, 0.255, 0, 0, 0), STEEL)
models.append(bed)

# --- Parallel bars for gait training --------------------------------------
pb = Model('parallel_bars', (1.5, -2.4, 0, 0, 0, 0))
pb.add('platform', 'box', (3.0, 0.9, 0.04), (0, 0, 0.02, 0, 0, 0), (0.35, 0.35, 0.40))
for y in (-0.3, 0.3):
    pb.add(f'rail_{y}', 'cyl', (0.02, 2.9), (0, y, 0.95, 0, math.pi / 2, 0), (0.85, 0.85, 0.85))
    for x in (-1.4, 0, 1.4):
        pb.add(f'post_{x}_{y}', 'cyl', (0.025, 0.93), (x, y, 0.505, 0, 0, 0), (0.85, 0.85, 0.85))
models.append(pb)

# --- Wall bars (stall bars) -----------------------------------------------
wb = Model('wall_bars', (-3.4, -0.5, 0, 0, 0, 0))
for y in (-0.45, 0.45):
    wb.add(f'side_{y}', 'box', (0.08, 0.06, 2.4), (0, y, 1.2, 0, 0, 0), WOOD)
for i in range(14):
    wb.add(f'rung{i}', 'cyl', (0.015, 0.84), (0, 0, 0.15 + i * 0.16, math.pi / 2, 0, 0), WOOD)
models.append(wb)

# --- Exercise ball and dumbbell rack --------------------------------------
ball = Model('exercise_ball', (-1.4, -1.6, 0, 0, 0, 0))
ball.add('ball', 'sph', (0.32,), (0, 0, 0.33, 0, 0, 0), (0.85, 0.25, 0.25))
models.append(ball)
rack = Model('dumbbell_rack', (-2.9, 1.6, 0, 0, 0, 0))
rack.add('shelf', 'box', (0.4, 1.0, 0.05), (0, 0, 0.6, 0, 0, 0), STEEL)
rack.add('stand', 'box', (0.05, 1.0, 0.6), (0.1, 0, 0.3, 0, 0, 0), STEEL)
for i in range(5):
    rack.add(f'db{i}', 'cyl', (0.04, 0.25), (0, -0.4 + i * 0.2, 0.67, math.pi / 2, 0, 0),
             (0.2 + 0.15 * i, 0.3, 0.8 - 0.12 * i))
models.append(rack)

# --- Therapist: still standing figure (Gazebo actor human, stand.dae) ---------
# Posed and placed by tools/pose_therapist.py: stands at (0.25, -1.55) on the
# patient's right, about 1.4 m from them, facing the exercising arm. Static, so it does not move.
_tparts = ''.join(
    f'      <visual name="{part}"><geometry><mesh>'
    f'<uri>model://ule_assembly_description/meshes/patient/therapist_{part}.dae</uri>'
    f'</mesh></geometry></visual>\n' for part in ('scrubs', 'skin', 'shoes'))
models.append(RawModel(f"""  <model name="therapist">
    <static>true</static>
    <link name="body">
{_tparts}    </link>
  </model>"""))

world = f'''<?xml version="1.0"?>
<!-- Rehabilitation clinic world for the 4-DoF ULE.
     Generated layout: the ULE is spawned on the mount pedestal at z = 0.65 m,
     with a seated patient whose right arm is strapped into the exoskeleton
     (the right arm itself is part of the robot model, see urdf/patient_arm_actor.xacro). -->
<sdf version="1.6">
<world name="rehab_room">
  <gravity>0 0 -9.81</gravity>
  <physics type="ode">
    <max_step_size>0.001</max_step_size>
    <real_time_factor>1</real_time_factor>
    <real_time_update_rate>1000</real_time_update_rate>
  </physics>
  <scene>
    <ambient>0.55 0.55 0.55 1</ambient>
    <background>0.85 0.90 0.95 1</background>
    <shadows>false</shadows>
    <grid>false</grid>
  </scene>
  <gui fullscreen="0">
    <camera name="user_camera">
      <pose>3.0 -2.8 2.0 0 0.31 2.40</pose>
    </camera>
  </gui>
  <light name="sun" type="directional">
    <visualize>false</visualize>
    <cast_shadows>false</cast_shadows>
    <pose>0 0 10 0 0 0</pose>
    <diffuse>0.8 0.8 0.8 1</diffuse>
    <specular>0.2 0.2 0.2 1</specular>
    <direction>-0.4 0.3 -0.9</direction>
  </light>
  <light name="ceiling_lamp" type="point">
    <visualize>false</visualize>
    <cast_shadows>false</cast_shadows>
    <pose>0.5 0 2.7 0 0 0</pose>
    <diffuse>0.6 0.6 0.55 1</diffuse>
    <specular>0.1 0.1 0.1 1</specular>
    <attenuation><range>8</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
  </light>
{chr(10).join(m.sdf() for m in models)}
</world>
</sdf>
'''
import os  # noqa: E402
out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'worlds', 'rehab_actor_room.world')
open(out, 'w').write(world)
print('wrote', out)

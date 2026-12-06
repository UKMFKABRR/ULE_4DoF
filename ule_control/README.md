# ule_control

Range-of-motion (ROM) exercise GUI for the ULE.

| Group | Exercise | Joint(s) |
|---|---|---|
| Shoulder (3 DoF) | Flexion / extension | Rev2 |
| | Abduction / adduction | Rev1 |
| | Internal / external rotation | Rev5 (simulation only) |
| | Circumduction (combined) | Rev1 + Rev2 |
| Elbow (1 DoF) | Flexion / extension | Rev3 |

Each repetition is a minimum-jerk move A -> B (hold) -> A. The range-of-motion slider
scales the movement about a neutral pose; all targets stay 0.05 rad inside the joint limits.

```bash
ros2 launch ule_assembly_description rehab.launch.py     # add rviz:=true for the RViz path
ros2 run ule_control rom_gui
```

The window plots planned (dashed) vs measured (solid) clinical angles over time and the
hand path in 3D. **Preview** only plans; **Start** runs it on the arm; **Stop** cancels the
motion and holds the arm; **Home** returns to the home pose. The hand paths are also published
as RViz markers on `/ule_control/hand_path`.

Shoulder internal/external rotation uses `Rev5`, a joint that exists only in the simulated
model; the physical ULE is 4-DoF (Rev1-Rev4).

Files: `exercises.py` (exercise library + planner), `kinematics.py` (joint limits, clinical
angle conventions, forward kinematics), `rom_gui.py` (Tk/matplotlib GUI + ROS 2 node).

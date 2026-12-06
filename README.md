# ULE_4DoF

4-DoF upper-limb exoskeleton (ULE) — ROS 2 Humble + Gazebo Classic 11.

Joints (limits in rad):
`Rev1` shoulder abduction [-1.22, 0], `Rev2` shoulder flexion [-2.09, 0],
`Rev3` elbow [-0.70, 1.57], `Rev4` wrist/handle rotation [-1.13, 1.05],
`Rev5` shoulder internal/external rotation [-1.05, 0.79] (**simulation only**: added so the
shoulder has 3 DoF in sim; the physical ULE has Rev1-Rev4).

## Build
```bash
cd ~/2022ule_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run
```bash
# Gazebo simulation (add rviz:=true for RViz2, gui:=false for headless)
ros2 launch ule_assembly_description gazebo.launch.py

# In a 2nd terminal: sinusoidal demo motion of all 4 joints
ros2 run ule_python ule_demo.py

# Or command a pose manually [Rev1, Rev2, Rev3, Rev4, Rev5]
ros2 topic pub --once /position_controller/commands std_msgs/msg/Float64MultiArray "{data: [-0.6, -1.0, 0.8, 0.3, 0.0]}"

# RViz only, with joint sliders (no Gazebo)
ros2 launch ule_assembly_description display.launch.py
```

## Rehabilitation scenario

A simulated clinic: the ULE on a chair-mounted pedestal, a seated patient with the right arm
strapped in (the arm mass loads the exo links), a therapist, a therapy table and a monitor.
There are two versions of the clinic; both run the same sessions.

| Launch file | Patient and therapist | Monitor in front of the patient |
|---|---|---|
| `rehab.launch.py` | simple primitive figures (original) | static display |
| `rehab_actor.launch.py` | Gazebo actor human, still therapist | **live joint trajectories of the session** |

### How to run a rehab session

Every terminal needs the workspace sourced first:
```bash
cd ~/2022ule_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
```

**Step 1 - terminal 1: start the clinic** (wait until the log shows
`activated rehab_trajectory_controller`, about 10-30 s)
```bash
ros2 launch ule_assembly_description rehab_actor.launch.py   # actor clinic with live monitor
# or
ros2 launch ule_assembly_description rehab.launch.py         # original clinic
```
Options for both: `patient_mass:=60.0` (kg, scales the arm load), `gui:=false` (headless),
`rviz:=true` (RViz2 with the hand path). `rehab_actor.launch.py` also takes `monitor:=false`.

**Step 2 - terminal 2: run the session**, either automatically or from the GUI.

*A. Automatic therapy session* (minimum-jerk passive range-of-motion exercises, run one after
another; starts by itself and ends with `therapy session complete`):
```bash
ros2 run ule_python rehab_controller.py                       # all exercises, 3 reps each
ros2 run ule_python rehab_controller.py --ros-args \
    -p exercises:="['shoulder_flexion','elbow_flexion']" -p repetitions:=5 \
    -p cycle_time:=8.0 -p rom_scale:=0.6                      # custom session
```

| Parameter | Default | Meaning |
|---|---|---|
| `exercises` | all | `shoulder_flexion`, `shoulder_abduction`, `shoulder_rotation`, `elbow_flexion`, `wrist_rotation`, `reach_forward`, `diagonal_reach` |
| `repetitions` | 3 | repetitions per exercise |
| `cycle_time` | 6.0 | seconds per repetition |
| `rom_scale` | 0.8 | fraction of the clinical range of motion (0-1) |
| `hold_time`, `rest_time` | 1.0, 2.0 | pause at the end of range / between exercises (s) |
| `autostart` | true | start immediately (false: wait for `/rehab/start`) |

*B. Interactive ROM exercise GUI* (`ule_control`): pick an exercise, range and speed, press
Start, and see planned vs measured joint angles and the hand path live:
```bash
ros2 run ule_control rom_gui
```
Shoulder (3 DoF: flexion/extension, abduction/adduction, internal/external rotation,
circumduction) and elbow (1 DoF: flexion/extension). See `ule_control/README.md`.

**Step 3 - follow and control the session** (any terminal)
```bash
ros2 topic echo /rehab/status                          # exercise, rep, state (JSON)
ros2 service call /rehab/stop  std_srvs/srv/Trigger    # stop and hold the arm (controller A)
ros2 service call /rehab/start std_srvs/srv/Trigger    # (re)start the session (controller A)
```
In `rehab_actor.launch.py` the monitor in front of the patient shows the session as in a clinic:
exercise, repetition, state and elapsed time, and for shoulder abduction, flexion, rotation and
elbow flexion the target (blue band) vs the patient's angle (orange) over the last 20 s, with
the range of motion reached.

**Step 4 - stop:** press `Ctrl-C` in terminal 2, then in terminal 1 (this closes Gazebo).

Safety behaviour: if a joint lags its target by more than 0.35 rad (patient resisting; set in
`config/controllers.yaml`) the repetition is aborted, the arm is held, and that exercise's range
is reduced by 10 %.

### Notes
- Both launch files activate `rehab_trajectory_controller` (JointTrajectoryController) and load
  `position_controller` inactive. To use `ule_demo.py` there, switch:
  `ros2 control switch_controllers --deactivate rehab_trajectory_controller --activate position_controller`
- Actor clinic files: world `worlds/rehab_actor_room.world`, arm `urdf/patient_arm_actor.xacro`
  (robot built with `patient_model:=actor`). The seated patient (`sitting.dae`,
  https://gazebosim.org/docs/harmonic/actors/) is posed by `tools/pose_patient.py`: the forearm
  lies parallel on the forearm brace and the hand grips the post on the end link; the arm is
  split into upper arm / forearm / hand meshes fixed to the exo links, so it moves with the ULE.
  The therapist (`stand.dae`) is posed by `tools/pose_therapist.py`. Regenerate the room with
  `tools/gen_world.py`.
- The monitor image is drawn by `ros2 run ule_control rehab_monitor` (started by
  `rehab_actor.launch.py`), published on `/rehab/monitor_image` and shown on the screen with the
  `gazebo_ros_video` plugin. It uses the controller state and `/rehab/status`, which both
  `rehab_controller.py` and `rom_gui` publish.

###Figure of the simulation

<img width="1600" height="828" alt="image" src="https://github.com/user-attachments/assets/779288bb-0b4d-4a85-b574-9b0ff6561852" />

  

Joint states: `/joint_states`. Rev1 force/torque: `/Rev1_sensor_topic`
(needs `sudo apt install ros-humble-gazebo-plugins`).

`ule_python/scripts/*.py` are the original ROS 1 (rospy) scripts and are not installed;
to port them, publish a `Float64MultiArray` of 5 joint angles to `/position_controller/commands`.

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
```bash
# Clinic room: ULE on a chair-mounted pedestal, seated patient with the right
# arm strapped in (adds arm mass to the exo links), therapist, therapy table
ros2 launch ule_assembly_description rehab.launch.py   # patient_mass:=60.0 gui:=false rviz:=true

# 2nd terminal: therapy session controller (minimum-jerk passive ROM exercises)
ros2 run ule_python rehab_controller.py
ros2 run ule_python rehab_controller.py --ros-args \
    -p exercises:="['shoulder_flexion','elbow_flexion']" -p repetitions:=5 \
    -p cycle_time:=8.0 -p rom_scale:=0.6

ros2 topic echo /rehab/status                          # exercise, rep, state (JSON)
ros2 service call /rehab/stop  std_srvs/srv/Trigger    # stop + hold arm
ros2 service call /rehab/start std_srvs/srv/Trigger    # (re)start session
```
Exercises: `shoulder_flexion`, `shoulder_abduction`, `shoulder_rotation`, `elbow_flexion`, `wrist_rotation`,
`reach_forward`, `diagonal_reach`. Other parameters: `hold_time`, `rest_time`, `autostart`.
If a joint lags its target by more than 0.35 rad (patient resisting; set in
`config/controllers.yaml`) the repetition is aborted, the arm is held, and that
exercise's range is reduced by 10 %.

`rehab.launch.py` activates `rehab_trajectory_controller` (JointTrajectoryController) and
loads `position_controller` inactive. To use `ule_demo.py` there, switch:
`ros2 control switch_controllers --deactivate rehab_trajectory_controller --activate position_controller`

## ROM exercise GUI (`ule_control`)
```bash
ros2 launch ule_assembly_description rehab.launch.py     # rviz:=true to see the hand path
ros2 run ule_control rom_gui
```
Shoulder (3 DoF: flexion/extension, abduction/adduction, internal/external rotation,
circumduction) and elbow (1 DoF: flexion/extension) exercises, with planned vs measured
joint angles and hand path plotted live. See `ule_control/README.md`.

Joint states: `/joint_states`. Rev1 force/torque: `/Rev1_sensor_topic`
(needs `sudo apt install ros-humble-gazebo-plugins`).

`ule_python/scripts/*.py` are the original ROS 1 (rospy) scripts and are not installed;
to port them, publish a `Float64MultiArray` of 5 joint angles to `/position_controller/commands`.


<img width="1576" height="909" alt="image" src="https://github.com/user-attachments/assets/817dbe1b-2b2e-42f1-96ad-fb58d31753ba" />


# ULE_4DoF

Simulation and control of a 4-DoF upper limb exoskeleton on **ROS 2 Humble**,
using Gazebo Fortress and `ros2_control`.

Credit to my former student Mohamad Ilmi Bin Mohd Fuzi for the ROS1 repo.


| Package | What it contains |
|---|---|
| `ule_assembly_description` | URDF/xacro, meshes, `ros2_control` setup, controller config, Gazebo world, RViz2 and Gazebo launch files |
| `ule_python` | Control nodes (rclpy): `joint_commander`, `gui`, `sine_test`, `pose_teleop`, and the all-in-one `sim_control.launch.py` |

## Joints

| Joint | Motion | Range |
|---|---|---|
| `Rev1` | Shoulder flexion/extension | -70° .. 0° |
| `Rev2` | Shoulder abduction/adduction | -120° .. 0° |
| `Rev3` | Elbow flexion/extension | -40° .. 90° |
| `Rev4` | Wrist | -65° .. 60° |

## Install

Ubuntu 22.04 with ROS 2 Humble (desktop-full ships Gazebo Fortress):

```bash
sudo apt install ros-humble-desktop-full \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-gz-ros2-control ros-humble-ros-gz \
  ros-humble-xacro ros-humble-joint-state-publisher-gui python3-tk
pip install mediapipe opencv-python   # only for camera pose tracking

mkdir -p ~/ule_ws/src && cd ~/ule_ws/src
git clone https://github.com/UKMFKABRR/ULE_4DoF.git
cd ~/ule_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Run

**Simulation + control panel (one command):**

```bash
ros2 launch ule_python sim_control.launch.py
```

This opens Gazebo with the exoskeleton, loads the controllers, starts
`joint_commander` and opens the control panel. Drag a slider to move a joint;
the panel also has Home, Sync, and start/stop buttons for the sine test and
the camera pose tracking.

Options: `headless:=true` (no Gazebo window), `rviz:=true`, `gui:=false`,
`demo:=sine` or `demo:=pose`, `max_velocity:=1.5` (rad/s).

**Pieces one at a time:**

```bash
ros2 launch ule_assembly_description display.launch.py   # RViz2 + joint sliders, no physics
ros2 launch ule_assembly_description gazebo.launch.py    # Gazebo + controllers only
ros2 run ule_python joint_commander --ros-args -p use_sim_time:=true
ros2 run ule_python gui
ros2 run ule_python sine_test --ros-args -p use_sim_time:=true -p joint:=Rev3
ros2 run ule_python pose_teleop --ros-args -p camera_index:=0 -p side:=left
```

**Command a pose from the terminal:**

```bash
ros2 topic pub --once /ule/joint_targets sensor_msgs/msg/JointState \
  "{name: [Rev1, Rev2, Rev3, Rev4], position: [-0.6, -1.0, 1.0, 0.5]}"
ros2 service call /joint_commander/home std_srvs/srv/Trigger
```

## Control system

```
 gui ─────────┐
 pose_teleop ─┼─► /ule/joint_targets ─► joint_commander ─► /arm_controller/joint_trajectory
 sine_test ───┘    (JointState, rad)     clamp to limits     JointTrajectoryController
 your node ───┘                          rate-limit speed    effort interface + PID per joint
                                         50 Hz stream              │
                                              │                    ▼
                                    /ule/joint_setpoint     gz_ros2_control ─► Gazebo
                                                                   │
                                     /joint_states ◄── joint_state_broadcaster
```

* Every input publishes **targets**. `joint_commander` is the single place
  that clamps them to the URDF limits, limits speed and talks to the controller,
  so the GUI, the camera and your own code can't send an unsafe command.
* `arm_controller` is a `JointTrajectoryController` that commands **effort**
  through a per-joint PID. This replaces the four ROS1
  `effort_controllers/JointPositionController`s.
* To plot command vs. response (like the ROS1 Rev1 plots in
  `ule_python/docs/`), run `ros2 run rqt_plot rqt_plot` and add
  `/ule/joint_setpoint/position[0]` and `/joint_states/position[0]`, or use
  `/arm_controller/controller_state` (desired/actual/error).
* The Rev1 force/torque sensor is published on `/Rev1_sensor_topic`
  (`geometry_msgs/Wrench`).

## Changes from the ROS1 version

* catkin → ament (`ament_cmake` for the description, `ament_python` for the nodes); XML launch files → Python launch files.
* Gazebo Classic + `gazebo_ros_control` → Gazebo Fortress + `gz_ros2_control`; `<transmission>` blocks → a `<ros2_control>` block. Links, inertias, meshes, joint origins, axes and limits are unchanged (`urdf/ule_assembly_core.xacro`).
* `base_link` is welded to the world 0.4 m above the ground (`base_height` xacro argument). With the base on the floor, the forearm mesh goes 2 cm into the ground at the zero pose and the elbow cannot reach 0 rad.
* PID gains were retuned for Gazebo Fortress. The ROS1 gains made the light forearm and wrist links oscillate and saturate at 100 N·m. The old values are kept as a comment in `config/controllers.yaml`.
* `main.py` → `pose_teleop`: the same landmark-to-joint mapping (Rev1, Rev3, Rev4), but the node and publishers are created once instead of on every frame, `math.pi` replaces `22/7`, and targets are smoothed and clamped.
* `gazebo_python.py` → `sine_test`: the sine now stays inside the joint's range (the old one went outside Rev1's limits).
* `gui.py` → a control panel node with joint sliders instead of buttons that run `roslaunch`.
* `test.py` and `vs_python.py` were earlier drafts of `main.py` and were not ported.

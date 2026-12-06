# pde4430_ws

PDE4430 Mobile Robotics coursework 2026-27: a robot that finds three objects in the `assessment_bay` arena and pushes them into the loading bay on its own.

This folder is a ROS 2 Jazzy colcon workspace and the git repository that is submitted. The plan in plain English is in [Plan.md](Plan.md).

## Packages

| Package | Type | What it holds |
|---|---|---|
| `bayrobot_description` | ament_cmake | Robot description (URDF/xacro) and an RViz viewer |
| `bayrobot_control` | ament_cmake | ros2_control configuration: differential drive and the arm position controller |
| `bayrobot_gazebo` | ament_cmake | Gazebo launch, spawn on the start pad, ROS bridge |
| `bayrobot_tasks` | ament_python | Python nodes: arm control now, object detection, pushing and the mission later |
| `assessment_bay` | ament_cmake | The course arena package, committed as an unchanged copy of [sameerkishore/ros2_assessment_world](https://github.com/sameerkishore/ros2_assessment_world) so a clone builds on its own |

## The robot

Version 1 is the course PushBot (box chassis, two drive wheels, rear caster, 360° LiDAR) with one addition: two flat arms at the front, each on a vertical hinge. Folded, the robot fits the 0.5 m start pad. Opened to a V they guide the 0.6 m sphere; closed they hold the 0.2 m sphere and the cylinder.

The base chassis, wheels, LiDAR and the diff_drive_controller settings come from the course `pde4430-pushbot` materials, and the packages follow its layout (description, control, gazebo, tasks).

## Build

```bash
cd ~/Desktop/pde4430_cw/pde4430_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Needs the `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-xacro`, `ros-jazzy-navigation2`, `ros-jazzy-slam-toolbox` and `ros-jazzy-teleop-twist-keyboard` packages.

## Run

```bash
ros2 launch bayrobot_gazebo sim.launch.py                       # arena, objects, robot on the start pad, RViz
ros2 launch bayrobot_gazebo sim.launch.py spawn_objects:=false  # empty arena, for mapping
ros2 launch bayrobot_gazebo sim.launch.py layout:=random seed:=7
ros2 launch bayrobot_gazebo sim.launch.py headless:=true rviz:=false
```

Drive by keyboard (the controller expects `TwistStamped`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Move the arms:

```bash
ros2 run bayrobot_tasks arms open      # or closed, folded, or two angles in degrees
```

View the URDF alone, with sliders for the arm joints:

```bash
ros2 launch bayrobot_description display.launch.py
```

## Checking results (testing only)

The course checker reads the simulator's true object positions, so it is never used by the robot, only to count successes between trials:

```bash
ros2 launch assessment_bay bay_checker.launch.py
ros2 topic echo /assessment/bay_status
```

## Progress

| Milestone | State |
|---|---|
| 1. Robot spawns on the pad and drives (already implemented in the assesment_bay repo) | done |
| 2. Flap arms on a position controller | done |
| 3. Push all three objects into the bay by teleop | next |
| 4. SLAM map and Nav2 | |
| 5. Object detector | |
| 6. Push routine | |
| 7. Full autonomous mission (v1) | |

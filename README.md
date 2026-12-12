# pde4430_ws

PDE4430 Mobile Robotics coursework 2026-27: a robot that finds three objects in the `assessment_bay` arena and pushes them into the loading bay on its own.

This folder is a ROS 2 Jazzy colcon workspace and the git repository that is submitted. The plan in plain English is in [Plan.md](Plan.md).

## Packages

| Package | Type | What it holds |
|---|---|---|
| `bayrobot_description` | ament_cmake | Robot description (URDF/xacro) and an RViz viewer |
| `bayrobot_control` | ament_cmake | ros2_control configuration: differential drive and the arm position controller |
| `bayrobot_gazebo` | ament_cmake | Gazebo launch, spawn on the start pad, ROS bridge |
| `bayrobot_navigation` | ament_cmake | SLAM and Nav2 settings, launch files, the saved arena map and a Nav2 RViz view, adapted from the course `pushbot_navigation` |
| `bayrobot_tasks` | ament_python | Python nodes: arm control and object detection now, pushing and the mission later |
| `assessment_bay` | ament_cmake | The course arena package, committed as an unchanged copy of [sameerkishore/ros2_assessment_world](https://github.com/sameerkishore/ros2_assessment_world) so a clone builds on its own |

## The robot

Version 1 is the course PushBot (box chassis, two drive wheels, rear caster, 360° LiDAR) with two additions: a front bumper a little wider than the wheels, and two arms that pivot on the bumper's outer corners. Each arm is 0.36 m long with a 0.15 m forearm on an elbow at its tip. The robot spawns with the arms folded back along its sides and the forearms folded in (0.42 × 0.45 m, inside the 0.5 m start pad). `closed` cages the 0.2 m sphere and the cylinder. `cage` wraps the 0.6 m sphere: the forearms reach across its front, so it is held without being squeezed and still rolls. The bumper and arms each have a lower and an upper plate with an open slot between them that the LiDAR scans through; the forearms are upper plate only. The body sits 14 cm further back over the wheels than in the course model, so the weight at the front does not tip it onto its nose.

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

The default render engine is `ogre2`. With `render_engine:=ogre` (the `assessment_bay` default, meant for virtual machines) the LiDAR returns its minimum range on every ray, so SLAM and navigation cannot work.

Drive by keyboard (the controller expects `TwistStamped`):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Move the arms:

```bash
ros2 run bayrobot_tasks arms open      # or closed, folded, cage (large sphere)
ros2 run bayrobot_tasks arms 20 20 45 45  # or angles in degrees: left arm, right arm[, left elbow, right elbow]
```

Map the arena (SLAM), with the simulation started with `spawn_objects:=false`, then drive around by keyboard:

```bash
ros2 launch bayrobot_navigation slam.launch.py
```

Save the map when the whole arena is covered:

```bash
mkdir -p ~/Desktop/pde4430_cw/pde4430_ws/src/bayrobot_navigation/maps
cd ~/Desktop/pde4430_cw/pde4430_ws/src/bayrobot_navigation/maps
ros2 run nav2_map_server map_saver_cli -f assessment_bay
```

Navigate on the saved map (`maps/assessment_bay.yaml`). Start the simulation without its own RViz and close the arms, because Nav2's footprint assumes them closed:

```bash
ros2 launch bayrobot_gazebo sim.launch.py rviz:=false
ros2 run bayrobot_tasks arms closed
ros2 launch bayrobot_navigation navigation.launch.py
```

AMCL starts at the map origin, which is the spawn pose. In RViz, click "Nav2 Goal" and drag on the map to send a goal.

Find the objects (with navigation running). The map has no objects in it, so scan points on free floor away from walls and pillars are objects; each group of points becomes one object on `/objects` (map frame, `position.z` is the radius: about 0.25 m for the large sphere, 0.10 m for the small ones) and a marker in RViz (blue large, orange small). An object hidden behind a pillar is missing until the robot can see it:

```bash
ros2 run bayrobot_tasks object_detector --ros-args -p use_sim_time:=true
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
| 2. Flap arms on a position controller | done; elbows and forearms added 8 Dec (cage for the large sphere) |
| 3. Push all three objects into the bay by teleop | all three held through drives and turns in a scripted test; bay entry next |
| 4. SLAM map and Nav2 | done |
| 5. Object detector | finds all three within 10 cm in fixed and random layouts (scripted test), RViz check next |
| 6. Push routine | |
| 7. Full autonomous mission (v1) | |

# pde4430_ws

PDE4430 Mobile Robotics coursework 2026-27: a robot that finds three objects in the `assessment_bay` arena and pushes them into the loading bay on its own.

This folder is a ROS 2 Jazzy colcon workspace and the git repository that is submitted. The plan in plain English is in [Plan.md](Plan.md).

## Packages

| Package | Type | What it holds |
|---|---|---|
| `bayrobot_description` | ament_cmake | Robot description (URDF/xacro) and an RViz viewer |
| `bayrobot_control` | ament_cmake | ros2_control configuration: differential drive |
| `bayrobot_gazebo` | ament_cmake | Gazebo launch, spawn on the start pad, ROS bridge |
| `bayrobot_navigation` | ament_cmake | SLAM and Nav2 settings, launch files, the saved arena map and a Nav2 RViz view, adapted from the course `pushbot_navigation` |
| `bayrobot_tasks` | ament_python | Python nodes: object detection now, pushing and the mission later |
| `assessment_bay` | ament_cmake | The course arena package, committed as an unchanged copy of [sameerkishore/ros2_assessment_world](https://github.com/sameerkishore/ros2_assessment_world) so a clone builds on its own |

## The robot

Version 2 is the course PushBot (box chassis, two drive wheels, rear caster, 360° LiDAR) with one addition: a fixed flat plate across the front, 0.48 m wide and 5 cm ahead of the tyres. Nothing moves, and the robot is 0.49 × 0.48 m, inside the 0.5 m start pad. The plate has a lower and an upper tier with an open slot between them that the LiDAR scans through; the upper tier meets the 0.6 m sphere at its middle, so it is pushed level instead of lifted. The body sits 18 cm behind the wheel axle, so the weight stays behind the wheels.

The robot aims rather than carries. The spheres have no rolling resistance, so once pushed they keep rolling, and nothing on a 0.5 m robot can hold a 0.6 m ball on a turn (its widest point is beyond the robot's front). A round object pushed by a flat face goes straight along the robot's heading, wherever it touches the face. So the robot lines up behind an object facing the middle of the bay opening and pushes straight. In a scripted test (13 Dec) all three objects scored from every clear spot 0–50° off the bay's centre line, up to 3 m out, with up to ±4° of aim error inside 40°; the spheres roll in and stop at the back wall, and the cylinder (which stops when the robot stops) is pushed all the way in. Parked square-on, the plate also stops a rolling ball dead, which is how an object that has no straight shot will be moved into position first.

Version 1 (jointed arms with elbows, commit 4ddc6fd) let the large sphere slip out on turns.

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

Navigate on the saved map (`maps/assessment_bay.yaml`). Start the simulation without its own RViz:

```bash
ros2 launch bayrobot_gazebo sim.launch.py rviz:=false
ros2 launch bayrobot_navigation navigation.launch.py
```

AMCL starts at the map origin, which is the spawn pose. In RViz, click "Nav2 Goal" and drag on the map to send a goal.

Find the objects (with navigation running). The map has no objects in it, so scan points on free floor away from walls and pillars are objects; each group of points becomes one object on `/objects` (map frame, `position.z` is the radius: about 0.25 m for the large sphere, 0.10 m for the small ones) and a marker in RViz (blue large, orange small). An object hidden behind a pillar is missing until the robot can see it:

```bash
ros2 run bayrobot_tasks object_detector --ros-args -p use_sim_time:=true
```

View the URDF alone:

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
| 2. Front for pushing | flap arms (v1, 8 Dec) replaced by a fixed flat plate (v2, 13 Dec) |
| 3. Push all three objects into the bay | straight shots tested from 0–50° and up to 3 m (scripted, simulator positions); repositioning next |
| 4. SLAM map and Nav2 | done |
| 5. Object detector | finds all three within 10 cm in fixed and random layouts (scripted test), RViz check next |
| 6. Push routine | |
| 7. Full autonomous mission (v1) | |

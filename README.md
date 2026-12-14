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
| `bayrobot_tasks` | ament_python | Python nodes: the object detector and the push mission |
| `assessment_bay` | ament_cmake | The course arena package, committed as an unchanged copy of [sameerkishore/ros2_assessment_world](https://github.com/sameerkishore/ros2_assessment_world) so a clone builds on its own |

## The robot

Version 2 is the course PushBot (box chassis, two drive wheels, rear caster, 360° LiDAR) with two additions:
- a flat plate across the front, 0.46 m wide and 5 cm ahead of the tyres;
- two 0.20 m wings hinged at the plate's ends.

The wings stay folded back along the sides, so the robot is 0.49 × 0.48 m, inside the 0.5 m start pad, and Nav2 uses the same footprint. They swing out flush with the plate only at the end of a run, making a 0.86 m face that closes the 1.0 m bay opening (see below). The plate has a lower and an upper tier with an open slot between them that the LiDAR scans through; the upper tier meets the 0.6 m sphere at its middle, so it is pushed level instead of lifted. The body sits 18 cm behind the wheel axle, so the weight stays behind the wheels.

The robot aims rather than carries. The spheres have no rolling resistance, so once pushed they keep rolling, and nothing on a 0.5 m robot can hold a 0.6 m ball on a turn (its widest point is beyond the robot's front). A round object pushed by a flat face goes straight along the robot's heading, wherever it touches the face. So the robot lines up behind an object facing the middle of the bay opening and pushes straight. In a scripted test (13 Dec) all three objects scored from every clear spot 0–50° off the bay's centre line, up to 3 m out, with up to ±4° of aim error inside 40°, using the simulator's positions; the spheres roll in to the back wall. Parked square-on, the plate also stops a rolling ball dead, which is how a ball that has no straight shot is moved into position first.

Two things found later change how the objects are handled:

- **The cylinder** slides rather than rolls, and the floor's friction lets it slide only along the world x and y axes (or at exactly 45°). Pushed at any other angle it slips sideways off the plate. So it is pushed in straight legs along the axes, never aimed at the opening like a sphere.
- **The spheres do not stay in the bay.** After a sphere reaches the back wall it rolls slowly back out, at 2–5 mm/s, taking 5–10 minutes to leave. The simulator nudges any ball touching a wall slightly away from it, and with no rolling resistance that nudge never dies out. Corners don't hold a ball either. Only something across the opening holds one in. So the mission ends by sweeping the lane in front of the bay with the wings out, which pushes back any sphere that has rolled out, and then parks the robot in the opening with the wings out as its door. The gaps left at each side are 7 cm, too narrow for the small sphere.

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

Run the push mission (with the simulation, navigation and the object detector running). It uses only `/objects`, `/map` and AMCL's pose; it never reads the simulator's object positions:

```bash
ros2 run bayrobot_tasks push_mission --ros-args -p use_sim_time:=true
```

What it does, in order:

1. **Survey:** it looks from where it starts and then from look-out points until it has seen one large and two small objects.
2. **Tells the small objects apart:** the small sphere and the cylinder look the same to the LiDAR. The robot taps the nearer one slowly: if it keeps rolling it is the sphere, and it is rolled on into the bay.
3. **Small sphere:**
   - With a clear straight line to the opening (within 40° of the centre line and 0.9–3.2 m out), the robot lines up behind it facing the opening, pushes, and lets it roll in.
   - Otherwise it is tapped slowly towards a spot that has a clear shot. The robot drives ahead and parks in its path to stop it, then takes the shot.
4. **Cylinder:** a route along the axes (one to three turns) onto the bay's centre line and then into the bay. Each leg is at most 1 m: the LiDAR can't see an object on the plate, so the robot backs off and looks between legs.
5. **Large sphere:** the same as the small sphere.
6. **Sweeps and closes the bay:**
   - With the wings out, it drives up the lane in front of the bay, starting behind anything that has rolled out.
   - It folds the wings to pass between the bay's wall ends.
   - It parks with the plate at y 1.80 and opens the wings, so the robot becomes the door.

Before each push the robot looks again from close by, since sightings from 3–4 m away can be 25 cm out. Every plan is checked against the saved map and the other objects, using the robot's real outline. The planning functions are tested without the simulator: `python3 -m pytest src/bayrobot_tasks/test`, run from the workspace after the build.

Results on four random layouts (seeds 7, 11, 23, 31), scored by the course checker, which uses the simulator's positions:

| Seed | 13–14 Dec, plate only: large / small / cylinder | 14 Dec, with wings and door, 5 minutes after the end: large / small / cylinder |
|---|---|---|
| 7 | out / in / in | out / out / out |
| 11 | in / in / out | out / in / out |
| 23 | in / out / out | out / out / in |
| 31 | out / in / in | out / out / in |

That's 7 of 12, then 3 of 12. Runs take 9–20 minutes. The door holds: when the robot reached the opening (seed 11 in both batches), every sphere in the bay was still there 5 minutes later. The second batch did worse because more balls were lost before the end, mostly the large sphere during tap-and-catch. In seed 31 the robot got stuck chasing it and never reached the opening, so the small sphere rolled out. Known weak points:

- **Moving a ball that has no clear shot** is the least reliable step. The robot has to race ahead of the rolling ball through Nav2, and Nav2 often fails near objects. When it fails, the ball rolls on to a wall.
- **A cylinder against a wall** (seed 11) has no route along the axes. It would need a 45° push, which isn't written.
- **The robot often loses sight of a ball after a shot** and reports a failure even when the ball went in. Its own end-of-run report is therefore pessimistic; the checker's count is the real one.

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
| 3. Push all three objects into the bay | straight shots tested from 0–50° and up to 3 m (scripted, simulator positions) |
| 4. SLAM map and Nav2 | done |
| 5. Object detector | finds all three within 10 cm in fixed and random layouts (scripted test), RViz check next |
| 6. Push routine | `push_mission`: shots, stop-and-shoot, cylinder legs along the axes |
| 7. Full autonomous mission (v1) | runs end to end; 3–7 of 12 objects in over four random layouts; wings and door added 14 Dec |

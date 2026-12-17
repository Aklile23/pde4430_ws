# pde4430_ws

PDE4430 Mobile Robotics coursework 2026-27. A robot that finds three objects in the `assessment_bay` arena and pushes them into the loading bay by itself.

This is a ROS 2 Jazzy workspace. [Plan.md](Plan.md) is my first plan from the start of the project. The robot changed a lot since then, this README describes what it does now.

## Packages

| Package | What it has |
|---|---|
| `bayrobot_description` | the robot (URDF/xacro) and an RViz viewer |
| `bayrobot_control` | ros2_control: the wheels and the arms |
| `bayrobot_gazebo` | Gazebo launch, spawns the robot on the start pad |
| `bayrobot_navigation` | SLAM, Nav2, the saved map |
| `bayrobot_tasks` | the object detector and the push mission |
| `assessment_bay` | the course arena, an unchanged copy of [sameerkishore/ros2_assessment_world](https://github.com/sameerkishore/ros2_assessment_world) |

## The robot

It's the course PushBot with a flat plate on the front and an arm with an elbow on each end of the plate. The arms fold back along the sides so the robot fits the 0.5 m start pad. When they open, they can go around the big sphere and hold it like a cage, so the robot can carry it without it rolling away. The small sphere and the cylinder are just pushed with the plate.

The base robot, wheels, LiDAR and drive settings come from the course `pde4430-pushbot` materials.

What I tried before this:
- flap arms first, then elbow arms on the chassis. I thought the ball slipped out of them on turns, so I dropped them. Later I found that was a mistake in my test.
- a V-shaped nose. The spheres rolled out of it to the side.
- a flat plate that aims the balls at the bay. It worked for the small objects but the big sphere usually didn't go in, and the balls slowly roll back out of the bay.

## Build

Install what it needs:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard ros-jazzy-joint-state-publisher-gui python3-scipy
```

Then clone and build:

```bash
git clone https://github.com/Aklile23/pde4430_ws.git
cd pde4430_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

Each in its own terminal. In every new terminal, go into the `pde4430_ws` folder first and run `source /opt/ros/jazzy/setup.bash` and `source install/setup.bash`.

```bash
ros2 launch bayrobot_gazebo sim.launch.py rviz:=false                # add layout:=random seed:=7 for a random layout
ros2 launch bayrobot_navigation navigation.launch.py
ros2 run bayrobot_tasks object_detector --ros-args -p use_sim_time:=true
ros2 run bayrobot_tasks push_mission --ros-args -p use_sim_time:=true
```

Keep the default render engine (`ogre2`). With `render_engine:=ogre` the LiDAR doesn't work, so nothing else does.

To see the score while testing (it uses the simulator's real positions, the robot never uses it):

```bash
ros2 launch assessment_bay bay_checker.launch.py
```

Other things:

```bash
ros2 launch bayrobot_description display.launch.py                         # look at the robot and move the arms
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true   # drive by keyboard
ros2 launch bayrobot_navigation slam.launch.py                              # make the map (start the sim with spawn_objects:=false)
```

## What the mission does

1. Looks around until it has found the big object and the two small ones.
2. Taps a small one. If it keeps rolling it's the small sphere, if it stops it's the cylinder.
3. Pushes the small sphere at the bay so it rolls in.
4. Pushes the cylinder in straight lines into the bay (it only slides straight).
5. Goes around the big sphere with the arms, carries it to the bay and pushes it in, then opens the arms and backs off a bit to let it go. Nav2 normally keeps away from obstacles, so while carrying, the ball is treated as part of the robot.
6. Stays in the bay opening as a door so the balls can't roll back out.

It only uses the LiDAR, the map and its own position. It never reads where the objects really are in the simulator.

## Problems

- In Gazebo the arms sometimes go through the ball in the middle of the arena, so the robot doesn't stop or turn there while carrying it.
- A cylinder against a wall can't be pushed in yet.
- Nav2 can get stuck with the arms open in tight spots.

# PDE4430 Mobile Robotics: assessment_bay world
### MSc Robotics, Middlesex University Dubai, 2026–27

This package is the starting point for the PDE4430 coursework. It gives you the Gazebo Harmonic world your robot will work in: an 8 m × 8 m arena with a three-walled **loading bay**, static obstacles, and three objects to deliver into the bay.

Your job is to design a robot (URDF/xacro), spawn it into this world, and get the objects through the bay opening and into the bay. Read the coursework brief for the full requirements and marking criteria. This README covers how to run the world.

**Stack:** ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

![Top view of the assessment_bay world](docs/layout.png)

---

## The world

| Feature | Details |
|---|---|
| Arena | 8 m × 8 m, walls 0.1 m thick and 2 m high. Origin (0, 0) at the centre, +x east, +y north |
| Loading bay | Three walls (dark grey, 0.5 m high). Inside: 1.0 m wide × 1.2 m deep. The open side faces south (−y) at y = 1.6 m |
| Bay opening | 1.0 m wide, marked by a **yellow strip** on the floor (x from −0.5 to 0.5, y from 1.55 to 1.65). The strip is visual only: it has no collision, so LiDAR does not see it, but a camera does |
| Start pad | Light-blue 0.5 m × 0.5 m square at (0, −2.6). Spawn your robot here, facing +y (yaw 1.5708). Your robot must fit inside this square at spawn |
| Obstacles | Nine static grey cylinders, 1 m high, 0.2 m to 0.5 m diameter |

### The objects

| Name | Shape | Diameter | Height | Centre height | Mass | Friction (μ) | Colour | Default position |
|---|---|---|---|---|---|---|---|---|
| `large_sphere` | sphere | 0.60 m (r 0.30) | 0.60 m | 0.30 m | 1.0 kg | 0.8 | blue | (2.2, 0.0) |
| `small_sphere` | sphere | 0.20 m (r 0.10) | 0.20 m | 0.10 m | 0.3 kg | 0.8 | red | (−2.2, −1.5) |
| `cylinder` | upright cylinder | 0.20 m (r 0.10) | 0.40 m | 0.20 m | 0.5 kg | 0.5 | green | (−2.5, 2.5) |

![Object dimensions, side and top views to scale](docs/objects.png)

"Centre height" is the height of the object's centre of mass above the floor. All objects are solid with uniform density.

Other sizes you will need:

| Feature | Size |
|---|---|
| Robot footprint at spawn | must fit within 0.5 m × 0.5 m |
| Bay opening | 1.0 m wide |
| Inside the bay | 1.0 m wide × 1.2 m deep, walls 0.5 m high |
| Yellow strip | 0.1 m deep, centred on the opening |

What these sizes mean for your design:

- **The large sphere is wider than your robot** (0.60 m against 0.5 m). A gripper cannot close around it unless it opens out after spawning. A V- or U-shaped front that pushes and centres it is often simpler.
- **The spheres roll freely**, so they keep moving after a push. Something that guides them from the sides helps keep them on course.
- **The cylinder slides if you push it low and tips if you push it high.** Its centre of mass is 0.20 m up; push at or below roughly that height to keep it upright.
- **Gripping is allowed if it works by contact**, for example jaws that squeeze the object. Joints, plugins or services that attach the object to the robot or move it directly are not (see Rules, point 2).

### When is an object "in the bay"?

An object is delivered when its whole footprint is **past the inner edge of the yellow strip** and between the bay walls. A sphere sitting on the strip is not in yet.

---

## Rules that affect your code

These come from the brief. They are repeated here because they decide how you use this world.

1. **No ground-truth positions in your robot's nodes.** Gazebo publishes the pose of every model, on `/world/assessment_bay/pose/info`, `/world/assessment_bay/dynamic_pose/info`, and `/model/<object>/pose` for each object. You may use these to test and verify, but your running system must find the objects and the bay with its own sensors, as a real robot would.
2. **Objects must be moved by physical contact.** Do not use plugins, services or joints that teleport objects, set their pose, or attach them to your robot. (`spawn_objects.py` below removes and re-spawns objects. It is a reset tool for you, not part of your solution.)
3. **0.5 m × 0.5 m footprint at spawn.** Parts may fold out after spawning if your design does that.

---

## Setup

```bash
# Packages (skip any you already have)
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro

# Put this package in your workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# copy or clone the package here, e.g. ~/ros2_ws/src/ros2_assessment_world

# Build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select assessment_bay
source install/setup.bash
```

The package is called `assessment_bay`, whatever its folder is called.

---

## Running the world

```bash
# World + the three objects (fixed layout)
ros2 launch assessment_bay assessment_bay.launch.py
```

This starts Gazebo, waits 5 seconds, then spawns the objects.

| Argument | Default | What it does |
|---|---|---|
| `render_engine` | `ogre` | `ogre` works in virtual machines (VMware, Parallels, UTM). On native Ubuntu you can use `ogre2` for better graphics |
| `spawn_objects` | `true` | `false` gives an arena with no objects, which is useful for building a SLAM map |
| `layout` | `fixed` | `random` places the objects somewhere new, clear of walls, obstacles, the bay and the start pad |
| `seed` | `-1` | Seed for `layout:=random`. `-1` picks a new one each time and prints it, so you can repeat a layout you liked (or one that broke your code) |
| `headless` | `false` | `true` runs Gazebo without its window |

Examples:

```bash
ros2 launch assessment_bay assessment_bay.launch.py spawn_objects:=false       # for mapping
ros2 launch assessment_bay assessment_bay.launch.py layout:=random seed:=42    # test generality
ros2 launch assessment_bay assessment_bay.launch.py render_engine:=ogre2       # native Ubuntu
```

### Resetting the objects

With Gazebo running, this removes the three objects and spawns them again. Use it between trials instead of restarting Gazebo:

```bash
ros2 launch assessment_bay spawn_objects.launch.py                 # back to the fixed layout
ros2 launch assessment_bay spawn_objects.launch.py layout:=random  # new random layout
```

It does not move your robot. To put the robot back on the start pad, restart the simulation or use Gazebo's own reset (World → Reset in the GUI).

---

## Adding your robot

Create a launch file in **your own** package that includes this world and spawns your robot on the start pad. A minimal version:

```python
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('assessment_bay'), 'launch', 'assessment_bay.launch.py'])))

    urdf = PathJoinSubstitution([FindPackageShare('my_bot_description'), 'urdf', 'my_bot.urdf.xacro'])
    robot_description = ParameterValue(Command(['xacro ', urdf]), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    # Spawn on the start pad, facing the bay
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'my_bot',
                            '-x', '0.0', '-y', '-2.6', '-z', '0.05', '-Y', '1.5708'])

    # Simulation clock, plus any sensor topics your robot needs
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    return LaunchDescription([world, rsp, spawn, bridge])
```

Replace `my_bot_description` and `my_bot.urdf.xacro` with your own names. Set `use_sim_time: True` on every node you write.

---

## Checking your results (testing only)

`bay_checker` reports which objects are in the bay, using the ground-truth `/model/<object>/pose` topics. It is here so you can measure how reliable your robot is over many trials. **It must not be part of your robot's control loop** (see Rules, point 1).

```bash
ros2 launch assessment_bay bay_checker.launch.py
# in another terminal
ros2 topic echo /assessment/bay_status
```

It logs when an object enters or leaves the bay, and warns if the cylinder tips over. It can also be used during marking.

---

## Design hints

- **Getting the robot right is half the task.** Look at how a 0.6 m sphere, a 0.2 m sphere and a 0.2 m × 0.4 m cylinder each behave when pushed. A flat plate pushes a sphere off to one side. A V or U shaped front keeps it centred. Push the cylinder too high and it falls over.
- **The opening is 1.0 m wide.** The large sphere is 0.6 m across, so your approach has to be lined up. You are marked on how many corrections and repositioning moves you need, not on speed.
- **Sensors.** A LiDAR sees walls, obstacles and objects as points. It cannot tell the bay walls from the arena walls by colour, but it can by shape. A camera can find the yellow strip and the object colours.
- **Mapping.** Build your SLAM map with `spawn_objects:=false`, so the objects are not baked into it as walls.
- **Time.** Get the robot driving and pushing by teleop first. Autonomy comes after.

---

## Troubleshooting

**Gazebo window flickers or is black (virtual machines):** use `render_engine:=ogre` (the default). If you changed it to `ogre2`, change it back.

**Objects do not appear:** wait for the world to load fully; the objects spawn 5 seconds after launch. If your computer is slow, start the world with `spawn_objects:=false`, then run `spawn_objects.launch.py` once Gazebo is ready. Check the services exist with `ros2 service list | grep assessment_bay`.

**"Failed to spawn" for an object:** an object with that name already exists. Running `spawn_objects.launch.py` again removes it first.

**Robot does not appear or falls through the floor:** check your URDF has `<collision>` and `<inertial>` on every link, and spawn slightly above the floor (`-z 0.05`).

**Nothing moves in Gazebo:** check the play button (bottom left). The launch file starts the simulation running, but pressing pause stops it.

---

## Package contents

```
ros2_assessment_world/              (package name: assessment_bay)
├── CMakeLists.txt
├── package.xml
├── README.md
├── docs/
│   ├── layout.png                  top-view diagram of the world
│   └── objects.png                 object dimensions, to scale
├── launch/
│   ├── assessment_bay.launch.py    world + objects (main entry point)
│   ├── spawn_objects.launch.py     add or reset the objects
│   └── bay_checker.launch.py       ground-truth checker (testing only)
├── scripts/
│   ├── bay_layout.py               all world dimensions in one place
│   ├── spawn_objects.py            object spawner
│   └── bay_checker.py              in-bay checker
├── tools/
│   ├── gen_world.py                writes worlds/assessment_bay.sdf from bay_layout.py
│   ├── draw_layout.py              writes docs/layout.png
│   └── draw_objects.py             writes docs/objects.png
└── worlds/
    └── assessment_bay.sdf          the world (generated; do not edit by hand)
```

Do not change the world for your submission. Your robot will be assessed in this world as supplied.

"""
spawn_objects.launch.py - add (or reset) the three objects in a running assessment_bay world.

    ros2 launch assessment_bay spawn_objects.launch.py
    ros2 launch assessment_bay spawn_objects.launch.py layout:=random seed:=7

Running it again removes the objects and spawns them afresh, which is a quick way to
reset a trial without restarting Gazebo. Run on its own, it exits once the objects are
placed (exit_when_done:=true). The main launch file includes it with exit_when_done:=false.
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, RegisterEventHandler, Shutdown,
                            TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD = "assessment_bay"


def generate_launch_description():
    # Bridge Gazebo's create/remove services into ROS 2
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="object_spawn_bridge",
        arguments=[f"/world/{WORLD}/create@ros_gz_interfaces/srv/SpawnEntity",
                   f"/world/{WORLD}/remove@ros_gz_interfaces/srv/DeleteEntity"],
        output="screen")

    spawner = Node(
        package="assessment_bay", executable="spawn_objects.py", name="object_spawner",
        parameters=[{"layout": LaunchConfiguration("layout"),
                     "seed": ParameterValue(LaunchConfiguration("seed"), value_type=int),
                     "clear_existing": ParameterValue(LaunchConfiguration("clear_existing"),
                                                      value_type=bool)}],
        output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="fixed", description="fixed or random"),
        DeclareLaunchArgument("seed", default_value="-1"),
        DeclareLaunchArgument("exit_when_done", default_value="true"),
        DeclareLaunchArgument("clear_existing", default_value="true"),
        bridge,
        TimerAction(period=2.0, actions=[spawner]),   # let the bridge come up first
        # standalone use: stop the bridge and return to the prompt once spawning is done
        RegisterEventHandler(
            OnProcessExit(target_action=spawner, on_exit=[Shutdown(reason="objects spawned")]),
            condition=IfCondition(LaunchConfiguration("exit_when_done"))),
    ])

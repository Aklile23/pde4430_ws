"""
assessment_bay.launch.py - start Gazebo with the assessment_bay world and (by default)
spawn the three objects.

    ros2 launch assessment_bay assessment_bay.launch.py
    ros2 launch assessment_bay assessment_bay.launch.py spawn_objects:=false   # empty arena, for SLAM
    ros2 launch assessment_bay assessment_bay.launch.py layout:=random seed:=7
    ros2 launch assessment_bay assessment_bay.launch.py render_engine:=ogre2   # native Ubuntu, better graphics

Arguments
  render_engine  ogre (default, works in virtual machines) or ogre2
  spawn_objects  true (default) / false
  layout         fixed (default) / random
  seed           seed for the random layout, -1 = new every run
  headless       true runs the Gazebo server only, with no GUI window
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def start_gazebo(context):
    world = PathJoinSubstitution(
        [FindPackageShare("assessment_bay"), "worlds", "assessment_bay.sdf"]).perform(context)
    engine = LaunchConfiguration("render_engine").perform(context)
    server_only = LaunchConfiguration("headless").perform(context).lower() == "true"
    gz_args = f"-r {'-s ' if server_only else ''}--render-engine {engine} {world}"
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items())]


def generate_launch_description():
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("assessment_bay"), "launch", "spawn_objects.launch.py"])),
        launch_arguments={"layout": LaunchConfiguration("layout"),
                          "seed": LaunchConfiguration("seed"),
                          "exit_when_done": "false",    # keep the sim running
                          "clear_existing": "false"}.items())  # fresh world: nothing to remove

    return LaunchDescription([
        DeclareLaunchArgument("render_engine", default_value="ogre",
                              description="ogre (safe in VMs) or ogre2"),
        DeclareLaunchArgument("spawn_objects", default_value="true"),
        DeclareLaunchArgument("layout", default_value="fixed", description="fixed or random"),
        DeclareLaunchArgument("seed", default_value="-1"),
        DeclareLaunchArgument("headless", default_value="false"),
        OpaqueFunction(function=start_gazebo),
        # give Gazebo time to load the world before adding objects
        TimerAction(period=5.0, actions=[spawn],
                    condition=IfCondition(LaunchConfiguration("spawn_objects"))),
    ])

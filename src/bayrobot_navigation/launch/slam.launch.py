"""Run slam_toolbox (online async mapping) for BayRobot.

Start the simulation first, with no objects so they do not end up in the map:
    ros2 launch bayrobot_gazebo sim.launch.py spawn_objects:=false
Then in a second terminal:
    ros2 launch bayrobot_navigation slam.launch.py
Drive around with teleop until the whole arena is mapped, then save the map:
    mkdir -p ~/Desktop/pde4430_cw/pde4430_ws/src/bayrobot_navigation/maps
    cd ~/Desktop/pde4430_cw/pde4430_ws/src/bayrobot_navigation/maps
    ros2 run nav2_map_server map_saver_cli -f assessment_bay

In Jazzy, slam_toolbox is a lifecycle node: it must be configured and then
activated before it does anything. slam_toolbox's own launch file does this,
so we include it and only swap in our parameter file (same as the course
pushbot_navigation package).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Start slam_toolbox for making the map."""
    pkg = get_package_share_directory('bayrobot_navigation')
    slam_pkg = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'slam_params.yaml'),
                              description='slam_toolbox parameter file'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'slam_params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'true',
            }.items(),
        ),
    ])

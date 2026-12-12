"""Start the assessment_bay world, spawn BayRobot on the start pad, start its
ros2_control controllers and bridge the clock and LiDAR to ROS 2.

    ros2 launch bayrobot_gazebo sim.launch.py
    ros2 launch bayrobot_gazebo sim.launch.py spawn_objects:=false        # empty arena, for mapping
    ros2 launch bayrobot_gazebo sim.launch.py layout:=random seed:=42     # objects somewhere new
    ros2 launch bayrobot_gazebo sim.launch.py rviz:=false
    ros2 launch bayrobot_gazebo sim.launch.py headless:=true              # no Gazebo window
    ros2 launch bayrobot_gazebo sim.launch.py render_engine:=ogre         # virtual machines only: breaks the LiDAR here

Then drive it from a second terminal (the controller expects TwistStamped):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

and move the arms:
    ros2 run bayrobot_tasks arms open      # or closed, folded, or <left_deg> <right_deg>

The robot spawns with the arms folded back so it fits the start pad.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory('bayrobot_description')
    gz_pkg = get_package_share_directory('bayrobot_gazebo')
    bay_pkg = get_package_share_directory('assessment_bay')

    xacro_file = os.path.join(desc_pkg, 'urdf', 'bayrobot.urdf.xacro')
    bridge_config = os.path.join(gz_pkg, 'config', 'bridge.yaml')
    rviz_config = os.path.join(gz_pkg, 'rviz', 'sim.rviz')

    rviz = LaunchConfiguration('rviz')

    # The course world. Its own arguments are passed straight through.
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bay_pkg, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={
            'spawn_objects': LaunchConfiguration('spawn_objects'),
            'layout': LaunchConfiguration('layout'),
            'seed': LaunchConfiguration('seed'),
            'render_engine': LaunchConfiguration('render_engine'),
            'headless': LaunchConfiguration('headless'),
        }.items(),
    )

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # Publishes /robot_description and the TF for every fixed and moving joint
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # Reads /robot_description and asks Gazebo to create the robot on the start pad,
    # facing the bay (+y). The world's start pad is centred at (0, -2.6); the folded
    # robot's footprint centre is 13 cm behind base_footprint, so spawn 13 cm forward.
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'bayrobot',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.05', '-Y', LaunchConfiguration('yaw')],
        output='screen',
    )

    # ros2_control: the controller_manager runs inside Gazebo (gz_ros2_control
    # plugin in the URDF). Once the robot exists, start the controllers.
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    # Remap the controller's topics to the usual /cmd_vel and /odom
    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller',
                   '--controller-ros-args',
                   '-r /diff_drive_controller/cmd_vel:=/cmd_vel '
                   '-r /diff_drive_controller/odom:=/odom'],
        output='screen',
    )

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
    )

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[joint_state_broadcaster, diff_drive_controller, arm_controller],
        )
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('spawn_objects', default_value='true',
                              description='Spawn the three objects (false for mapping)'),
        DeclareLaunchArgument('layout', default_value='fixed', description='fixed or random'),
        DeclareLaunchArgument('seed', default_value='-1', description='Seed for layout:=random'),
        # ogre2, as in the course pushbot: with ogre (the assessment_bay default)
        # the GPU LiDAR reads its minimum range on every ray on this machine
        DeclareLaunchArgument('render_engine', default_value='ogre2',
                              description='Gazebo render engine: ogre2, or ogre for virtual machines (LiDAR broken)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without its GUI window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn x (m)'),
        DeclareLaunchArgument('y', default_value='-2.47', description='Spawn y (m)'),
        DeclareLaunchArgument('yaw', default_value='1.5708', description='Spawn heading (rad)'),
        world,
        robot_state_publisher,
        spawn,
        start_controllers,
        bridge,
        rviz_node,
    ])

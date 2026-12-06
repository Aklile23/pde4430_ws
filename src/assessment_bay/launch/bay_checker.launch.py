"""
bay_checker.launch.py - TESTING AND MARKING ONLY: report which objects are in the bay,
from Gazebo ground truth. Not to be used by your robot's own nodes.

    ros2 launch assessment_bay bay_checker.launch.py
    ros2 topic echo /assessment/bay_status
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Ground-truth pose of each object (published by its PosePublisher plugin), Gazebo -> ROS only
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="bay_checker_bridge",
        arguments=[f"/model/{name}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V"
                   for name in ("large_sphere", "small_sphere", "cylinder")],
        output="screen")
    checker = Node(package="assessment_bay", executable="bay_checker.py",
                   name="bay_checker", output="screen")
    return LaunchDescription([bridge, checker])

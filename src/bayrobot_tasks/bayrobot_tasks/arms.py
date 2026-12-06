"""Set the flap arm angles.

    ros2 run bayrobot_tasks arms folded      # 180 deg, back along the sides: fits the start pad
    ros2 run bayrobot_tasks arms closed      # -30 deg, cage for the small sphere and the cylinder
    ros2 run bayrobot_tasks arms open        # +45 deg, V shape for the large sphere
    ros2 run bayrobot_tasks arms 20 20       # any angles in degrees, left then right

Positive is outward on both arms, 0 is straight ahead. The command goes to the
ros2_control position controller on /arm_controller/commands as [left, right]
in radians.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

# Named poses, in degrees. Tune these from the teleop pushing trials.
POSES = {
    'folded': (180.0, 180.0),
    'closed': (-30.0, -30.0),
    'open': (45.0, 45.0),
}


def parse_args(argv):
    if len(argv) == 1 and argv[0] in POSES:
        return POSES[argv[0]]
    if len(argv) == 2:
        return float(argv[0]), float(argv[1])
    raise SystemExit(__doc__)


def main(args=None):
    left_deg, right_deg = parse_args(sys.argv[1:])
    rclpy.init(args=args)
    node = Node('arms')
    pub = node.create_publisher(Float64MultiArray, '/arm_controller/commands', 10)
    msg = Float64MultiArray(data=[math.radians(left_deg), math.radians(right_deg)])
    # Wait for the controller to subscribe, otherwise the messages are lost.
    # Discovery can take several seconds for a fresh process.
    deadline = time.monotonic() + 10.0
    while pub.get_subscription_count() == 0:
        if time.monotonic() > deadline:
            node.get_logger().error('arm_controller not found on /arm_controller/commands: '
                                    'is the sim running and this terminal sourced?')
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        rclpy.spin_once(node, timeout_sec=0.1)
    pub.publish(msg)
    node.get_logger().info(f'arms set to left {left_deg:.0f} deg, right {right_deg:.0f} deg')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

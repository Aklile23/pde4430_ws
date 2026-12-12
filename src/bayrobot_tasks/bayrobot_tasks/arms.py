"""Set the flap arm and elbow angles.

    ros2 run bayrobot_tasks arms folded      # back along the sides, forearms in: fits the start pad
    ros2 run bayrobot_tasks arms closed      # cage for the small sphere and the cylinder
    ros2 run bayrobot_tasks arms open        # wide V, to drive onto the large sphere
    ros2 run bayrobot_tasks arms cage        # wraps the large sphere without squeezing it
    ros2 run bayrobot_tasks arms 20 20       # arm angles in degrees, left then right; elbows straight
    ros2 run bayrobot_tasks arms 20 20 45 45 # arms, then elbows (left, right)

Arms: positive is outward on both sides, 0 is straight ahead. Elbows: positive
bends the forearm inward, 0 is straight on. The command goes to the ros2_control
position controller on /arm_controller/commands as
[left arm, right arm, left elbow, right elbow] in radians.
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

# Named poses, in degrees: (left arm, right arm, left elbow, right elbow).
# cage: forearms across the large sphere's front with about 5 mm to spare,
# worked out from the geometry (see the arm notes in bayrobot.urdf.xacro).
POSES = {
    'folded': (180.0, 180.0, -90.0, -90.0),
    'closed': (-30.0, -30.0, -150.0, -150.0),
    'open': (45.0, 45.0, 0.0, 0.0),
    'cage': (23.5, 23.5, 55.5, 55.5),
}


def parse_args(argv):
    if len(argv) == 1 and argv[0] in POSES:
        return POSES[argv[0]]
    if len(argv) == 2:
        return float(argv[0]), float(argv[1]), 0.0, 0.0
    if len(argv) == 4:
        return tuple(float(a) for a in argv)
    raise SystemExit(__doc__)


def main(args=None):
    angles = parse_args(sys.argv[1:])
    rclpy.init(args=args)
    node = Node('arms')
    pub = node.create_publisher(Float64MultiArray, '/arm_controller/commands', 10)
    msg = Float64MultiArray(data=[math.radians(a) for a in angles])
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
    node.get_logger().info('arms set to left {:.1f}, right {:.1f} deg; elbows left {:.1f}, right {:.1f} deg'.format(*angles))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

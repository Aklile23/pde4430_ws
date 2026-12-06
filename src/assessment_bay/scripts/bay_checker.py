#!/usr/bin/env python3
"""
bay_checker.py - TESTING AND MARKING TOOL ONLY.

Reports which of the three objects are inside the loading bay, using Gazebo's
ground-truth poses. The coursework rules allow ground truth for testing and
verification, but your robot's own nodes must NOT use it: they should work as if
the objects did not report their positions.

An object counts as delivered when its whole footprint is past the inner edge of
the yellow strip and between the bay walls.

    ros2 launch assessment_bay bay_checker.launch.py

Publishes a one-line summary on /assessment/bay_status (std_msgs/String) and logs
whenever an object enters or leaves the bay.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

import bay_layout as L


def footprint_radius(name, q):
    """Floor footprint radius of an object. An upright cylinder uses its radius;
    once it has tipped over (axis more than 45 degrees from vertical) it lies on
    its side, so half its length is used instead."""
    spec = L.OBJECTS[name]
    if spec["shape"] == "sphere":
        return spec["radius"]
    # z-component of the cylinder axis in the world frame
    axis_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    upright = axis_z > math.cos(math.radians(45))
    return spec["radius"] if upright else max(spec["radius"], spec["length"] / 2)


class BayChecker(Node):
    def __init__(self):
        super().__init__("bay_checker")
        self.state = {}          # name -> True/False (in bay)
        self.tipped = {}
        self.pub = self.create_publisher(String, "/assessment/bay_status", 10)
        for name in L.OBJECTS:
            self.create_subscription(TFMessage, f"/model/{name}/pose", self.on_poses, 10)
        self.create_timer(1.0, self.publish_summary)
        self.get_logger().info("Bay checker running (ground truth, for testing only)")

    def on_poses(self, msg):
        for tf in msg.transforms:
            name = tf.child_frame_id
            if name not in L.OBJECTS:
                continue
            p, q = tf.transform.translation, tf.transform.rotation
            r = footprint_radius(name, q)
            inside = L.object_in_bay(p.x, p.y, r)
            if L.OBJECTS[name]["shape"] == "cylinder":
                tipped = r > L.OBJECTS[name]["radius"]
                if self.tipped.get(name) is False and tipped:
                    self.get_logger().warn(f"{name} has tipped over")
                self.tipped[name] = tipped
            if self.state.get(name) != inside:
                if name in self.state:
                    verb = "ENTERED" if inside else "left"
                    self.get_logger().info(f"{name} {verb} the bay at ({p.x:+.2f}, {p.y:+.2f})")
                self.state[name] = inside

    def publish_summary(self):
        if not self.state:
            return
        parts = [f"{n}: {'IN' if self.state.get(n) else 'out'}" for n in L.OBJECTS if n in self.state]
        count = sum(1 for v in self.state.values() if v)
        self.pub.publish(String(data=f"{count}/{len(L.OBJECTS)} in bay | " + ", ".join(parts)))


def main(args=None):
    rclpy.init(args=args)
    node = BayChecker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

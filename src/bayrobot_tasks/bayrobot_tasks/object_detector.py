"""Find the objects with the LiDAR by comparing each scan against the saved map.

    ros2 run bayrobot_tasks object_detector --ros-args -p use_sim_time:=true

Needs /map and a map -> lidar_link transform, so start it after
navigation.launch.py (or slam.launch.py). The map was made with no objects in
the arena, so a scan point that lands on free floor, away from every wall and
pillar, must belong to an object. Neighbouring points are grouped and each
group becomes one object:

    /objects          DetectedObjects (bayrobot_interfaces) in the map frame:
                      each object's centre and its radius at the scan height
                      (about 0.26 m for the large sphere, 0.09-0.10 m for the
                      small sphere and the cylinder).
    /objects_markers  MarkerArray for RViz: blue for large, orange for small.

Only what the current scan sees is published: an object hidden behind a pillar
is missing until it comes back into view.
"""
import math

import numpy as np
import rclpy
from bayrobot_interfaces.msg import DetectedObject, DetectedObjects
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

LARGE_MIN_DIAMETER = 0.35   # m at scan height: large sphere ~0.52, small objects ~0.17-0.20


def wall_mask(grid, margin_cells):
    """True where a cell is not free floor or is within margin_cells of a wall."""
    blocked = grid != 0                       # occupied (100) and unknown (-1)
    out = blocked.copy()
    h, w = grid.shape
    for dy in range(-margin_cells, margin_cells + 1):
        for dx in range(-margin_cells, margin_cells + 1):
            if dx * dx + dy * dy > margin_cells * margin_cells:
                continue
            shifted = np.zeros_like(blocked)
            shifted[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] = \
                blocked[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
            out |= shifted
    return out


def clusters(xy, gap):
    """Split points (in scan order) into runs whose neighbours are closer than gap.
    The scan is a full circle, so a run crossing the -pi/+pi seam is joined up."""
    if len(xy) == 0:
        return []
    runs, run = [], [0]
    for i in range(1, len(xy)):
        if np.hypot(*(xy[i] - xy[i - 1])) < gap:
            run.append(i)
        else:
            runs.append(run)
            run = [i]
    runs.append(run)
    if len(runs) > 1 and np.hypot(*(xy[runs[0][0]] - xy[runs[-1][-1]])) < gap:
        runs[0] = runs.pop() + runs[0]
    return runs


def fit_object(pts, origin, step):
    """Centre and radius of a round object from the points seen on its near side.
    The visible width is about its diameter; the centre lies one radius beyond the
    nearest point, along the line from the LiDAR through that point."""
    d = np.hypot(*(pts - origin).T)
    width = np.hypot(*(pts[-1] - pts[0])) + d.mean() * step   # edges fall between rays
    r = width / 2.0
    near = pts[np.argmin(d)]
    u = (near - origin) / np.hypot(*(near - origin))
    return near + r * u, r


class ObjectDetector(Node):
    """Publishes the objects each LiDAR scan sees that are not on the map."""
    def __init__(self):
        """Read the parameters and set up the map, scan and TF inputs and the two outputs."""
        super().__init__('object_detector')
        self.wall_margin = self.declare_parameter('wall_margin', 0.15).value   # m, covers localisation error
        self.gap = self.declare_parameter('cluster_gap', 0.15).value           # m between points of one object
        self.min_points = self.declare_parameter('min_points', 2).value
        self.map = None
        self.pending = None                  # a scan whose transform had not arrived yet
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.pub = self.create_publisher(DetectedObjects, '/objects', 10)
        self.markers = self.create_publisher(MarkerArray, '/objects_markers', 10)

    def on_map(self, m):
        """Keep the map as a mask of the cells that are a wall or close to one."""
        grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        margin = max(1, round(self.wall_margin / m.info.resolution))
        self.map = (m.header.frame_id, m.info, wall_mask(grid, margin))
        self.get_logger().info(f'map {m.info.width}x{m.info.height} received')

    def on_scan(self, scan):
        """Try the scan kept from last time, then this one."""
        if self.map is None:
            return
        # The odometry transform for a scan's time usually arrives just after the scan, so a
        # scan that cannot be placed yet is kept and tried again when the next scan arrives.
        pending, self.pending = self.pending, None
        if pending is not None:
            self.process(pending, retry=False)
        self.process(scan, retry=True)

    def process(self, scan, retry):
        """Place the scan on the map, drop the points on walls, group the rest and publish them."""
        frame, info, blocked = self.map
        try:
            # no timeout: waiting here would block the TF callbacks on this same thread
            t = self.tf.lookup_transform(frame, scan.header.frame_id, Time.from_msg(scan.header.stamp))
        except TransformException as e:
            if retry:
                self.pending = scan
            else:
                self.get_logger().warn(f'no map -> {scan.header.frame_id} transform yet: {e}',
                                       throttle_duration_sec=5.0)
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        origin = np.array([t.transform.translation.x, t.transform.translation.y])

        r = np.array(scan.ranges)
        a = scan.angle_min + scan.angle_increment * np.arange(len(r)) + yaw
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        xy = origin + np.stack([r * np.cos(a), r * np.sin(a)], axis=1)

        col = np.floor((xy[:, 0] - info.origin.position.x) / info.resolution).astype(int)
        row = np.floor((xy[:, 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = (col >= 0) & (col < info.width) & (row >= 0) & (row < info.height)
        ok &= inside
        ok[ok] = ~blocked[row[ok], col[ok]]
        pts = xy[ok]

        found = []
        for run in clusters(pts, self.gap):
            if len(run) >= self.min_points:
                found.append(fit_object(pts[run], origin, scan.angle_increment))
        self.publish(found, frame, scan.header.stamp)

    def publish(self, found, frame, stamp):
        """Send the objects on /objects and as RViz markers."""
        arr = DetectedObjects()
        arr.header.frame_id = frame
        arr.header.stamp = stamp
        marks = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, ((x, y), r) in enumerate(found):
            arr.objects.append(DetectedObject(x=float(x), y=float(y), radius=float(r)))
            m = Marker(type=Marker.CYLINDER, action=Marker.ADD, id=i, ns='objects')
            m.header = arr.header
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * float(r)
            m.scale.z = 0.3
            large = 2 * r >= LARGE_MIN_DIAMETER
            m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.3, 1.0, 0.8) if large else (1.0, 0.5, 0.0, 0.8)
            marks.markers.append(m)
        self.pub.publish(arr)
        self.markers.publish(marks)


def main(args=None):
    """Run the detector until Ctrl-C."""
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

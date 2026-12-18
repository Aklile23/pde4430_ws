"""Push the three objects into the bay, using the LiDAR detector, the camera, AMCL and Nav2.

    ros2 run bayrobot_tasks push_mission --ros-args -p use_sim_time:=true

Start sim.launch.py, navigation.launch.py and object_detector first. Nothing here
reads Gazebo: object positions come from /objects (the detector), the robot's
position from AMCL (map -> base_footprint), free space from /map, and colours from
/camera/image.

How each object is moved:
  small     the small sphere and the cylinder are trapped in the arms: the robot stops short of
            it on a side where the open arms have room, faces it, opens the arms as a funnel,
            creeps on and closes them on the move (arms angled in, forearms bent out), checks
            with the LiDAR that it is there, and carries it on Nav2 to just short of the bay's
            opening. There it lines up on the centre line, lets go before the line, folds the
            arms and pushes it in with the plate in one go: the cylinder to the back wall, the
            sphere to just inside (tested 18 Dec).
  which is which: the large sphere is the wide one. The small sphere and the cylinder look the
            same to the LiDAR, so the robot turns to each and the camera checks the colour: red is
            the sphere, green the cylinder. The cylinder goes in first, to the back.
  large     is caged: the arms close around it (forearms across its front) and the robot carries
            it on Nav2 to the bay's centre line and straight into the bay, lets go and backs off a
            little, staying as the bay's door. If the ball gets away on the way the robot
            catches it again. If it cannot be caged the robot sweeps the lane and parks as the
            door anyway.
Order: cylinder, small sphere, large sphere. A sphere never quite stops at the back wall: with
no rolling resistance it slowly rolls back out (seen in tests). So the run ends with the robot
in the opening as its door.
Objects already in the opening or the bay are not obstacles: a later object, or the
parked robot, only pushes them deeper.

Positions here are in the world frame (bay opening at (0, 1.6)). The map frame's
origin is where the robot spawns, given by the start_x/start_y/start_yaw parameters.
"""
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from bayrobot_interfaces.msg import DetectedObjects
from geometry_msgs.msg import Point32, Polygon, PoseStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image, LaserScan
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformException, TransformListener

OPEN = np.array([0.0, 1.6])          # middle of the bay opening
STRIP_IN, BAY_HW, BAY_BACK = 1.65, 0.5, 2.8   # in once wholly past y 1.65, between x +-0.5, before y 2.8
FACE = 0.11                          # front plate ahead of base_footprint
STAND = 0.25                         # gap between plate and object before a push: the front corners turn within 0.27 m
RADIUS = {'large': 0.30, 'small': 0.10}
LARGE_MIN_R = 0.175                  # detector radius at scan height: large ~0.26, small ~0.09
RUN_IN = 0.3                         # Nav2 stops this far behind a push or catch pose
LOOKOUTS = ((0.0, -0.8), (2.2, -0.3), (-2.2, -0.2), (2.0, 2.9), (-2.0, 2.9), (0.0, 3.4))
# Arm poses [left arm, right arm, left elbow, right elbow] in radians (see bayrobot.urdf.xacro)
FOLDED = [math.pi, math.pi, -math.pi / 2, -math.pi / 2]
FUNNEL = [0.330, 0.330, 0.0, 0.0]    # 18.9 deg, elbows straight: 0.80 m wide at the tips
CAGE = [0.330, 0.330, 0.836, 0.836]  # 18.9 / 47.9 deg: around the large sphere, 8 mm clear
SWEEP = [math.pi / 2, math.pi / 2, 0.0, 0.0]   # straight out sideways: 1.58 m across
TRAP = [-0.5, -0.5, -1.5, -1.5]      # arms angled in (lower tiers 0.09 m apart), forearms bent out
RELEASE = [0.0, 0.0, -1.0, -1.0]     # arms straight, forearms out: 0.80 m wide, tips 0.57 m ahead
IN_TRAP = FACE + 0.10                # small object's centre ahead of base_footprint, against the plate
NEAR = 0.45                          # trap_small's Nav2 goal, from the small object's centre
LIDAR_X = -0.13                      # LiDAR behind base_footprint, as in the URDF
LET_GO_Y = 0.85                      # robot's y when it lets go, before the line: the arms fold clear of the bay walls
SPHERE_IN = 2.2                      # small sphere's centre after its push: wholly in, short of the cylinder
CYL_IN = 2.68                        # cylinder's centre after the plate push: at the back wall, room in front
IN_CAGE = FACE + 0.30                # large sphere centre ahead of base_footprint when caged
ARM_SWEEP = 0.6                      # room the arms need around their hinges to unfold
# Nav2 outlines in base_footprint: arms folded (as nav2_params.yaml) and caged, ball included
FOOT = [(0.11, 0.25), (0.11, -0.25), (-0.38, -0.25), (-0.38, 0.25)]
CAGED = [(0.72, 0.12), (0.63, 0.27), (0.45, 0.37), (-0.38, 0.37),
         (-0.38, -0.37), (0.45, -0.37), (0.63, -0.27), (0.72, -0.12)]
TRAPPED = [(0.53, 0.26), (0.53, -0.26), (-0.38, -0.26), (-0.38, 0.26)]
FUNNELED = [(0.59, 0.42), (0.59, -0.42), (0.11, -0.27), (-0.38, -0.26), (-0.38, 0.26), (0.11, 0.27)]   # arms open as FUNNEL
CAM_X, CAM_FOV = -0.13, 1.4          # camera behind base_footprint, its horizontal view (rad), as in the URDF
CARRY_Y = 2.05                       # large sphere's centre when parked: wholly past the strip, clear of the small ones
DOOR_Y = 1.72                        # plate's y when parked as the door, just behind the large sphere


def wrap(a):
    """Angle a brought into -pi..pi."""
    return math.atan2(math.sin(a), math.cos(a))


def unit(h):
    """Unit vector along heading h."""
    return np.array([math.cos(h), math.sin(h)])


def heading(a, b):
    """Heading from point a to point b."""
    return math.atan2(b[1] - a[1], b[0] - a[0])


def glide_heading(pos, p, h, look=0.15):
    """Where to steer to curve onto the line through p along h: a point on it look ahead, never
    past p. Returns (heading, distance still to go along h)."""
    u = unit(h)
    along = float((np.asarray(p) - pos) @ u)
    if along < 0.05:                                 # nearly level with p: just hold h
        return h, along
    return heading(pos, np.asarray(p) - max(0.0, along - look) * u), along


def colour_at(img, b, d):
    """'red' (small sphere), 'green' (cylinder) or None, for the object at bearing b (rad, left
    is +) and distance d from the camera, in an RGB image. Looks below the horizon in a band 0.3 m
    either side of where it should be (LiDAR positions can be that far out); if both colours are
    there, takes the one nearer the middle."""
    h, w, _ = img.shape
    f = (w / 2) / math.tan(CAM_FOV / 2)
    col = w / 2 - f * math.tan(b)
    half = f * 0.3 / max(d, 0.5)
    lo, hi = int(max(0, col - half)), int(min(w, col + half + 1))
    if hi <= lo:
        return None
    band = img[h // 2:, lo:hi].astype(int)
    r, g, bl = band[..., 0], band[..., 1], band[..., 2]
    best = None
    for name, mask in (('red', (r > 60) & (2 * r > 3 * g) & (2 * r > 3 * bl)),
                       ('green', (g > 60) & (2 * g > 3 * r) & (2 * g > 3 * bl))):
        if mask.sum() >= 15:
            off = abs(np.nonzero(mask)[1].mean() + lo - col)
            if best is None or off < best[1]:
                best = (name, off)
    return best[0] if best else None


def kind(key):
    """'large' or 'small', from an object's key."""
    return 'large' if key.startswith('large') else 'small'


def in_bay(p, r):
    """True if an object of radius r at p is wholly inside the bay."""
    return abs(p[0]) <= BAY_HW - r and p[1] - r >= STRIP_IN and p[1] + r <= BAY_BACK


def at_bay(p):
    """In the bay or its mouth: the next object or the parked robot pushes it deeper."""
    return abs(p[0]) < BAY_HW and p[1] > OPEN[1] - 0.3


def world_to_map(pts, start):
    """World points as map-frame points; the map frame starts at the robot's start pose."""
    sx, sy, syaw = start
    d = np.atleast_2d(pts) - (sx, sy)
    c, s = math.cos(syaw), math.sin(syaw)
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], axis=1)


def map_to_world(pts, start):
    """Map-frame points as world points."""
    sx, sy, syaw = start
    p = np.atleast_2d(pts)
    c, s = math.cos(syaw), math.sin(syaw)
    return np.stack([sx + c * p[:, 0] - s * p[:, 1], sy + s * p[:, 0] + c * p[:, 1]], axis=1)


class Clearance:
    """Free distance at world points: to the map's walls, pillars and bay, and to the objects."""

    def __init__(self, free, res, origin, start):
        """free: the map's free cells; res: cell size; origin: the map's corner; start: the robot's start pose."""
        self.dist = distance_transform_edt(free) * res
        self.res, self.origin, self.start = res, np.asarray(origin, float), start
        self.objects = {}            # key -> (x, y, r)

    def __call__(self, pts, ignore=()):
        """Free distance at each of pts, leaving out the objects named in ignore."""
        pts = np.atleast_2d(np.asarray(pts, float))
        cell = np.floor((world_to_map(pts, self.start) - self.origin) / self.res).astype(int)
        h, w = self.dist.shape
        ok = (cell[:, 0] >= 0) & (cell[:, 0] < w) & (cell[:, 1] >= 0) & (cell[:, 1] < h)
        d = np.zeros(len(pts))
        d[ok] = self.dist[cell[ok, 1], cell[ok, 0]]
        for k, (x, y, r) in self.objects.items():
            if k not in ignore:
                d = np.minimum(d, np.hypot(pts[:, 0] - x, pts[:, 1] - y) - r)
        return d

    def point(self, p, gap, ignore=()):
        """True if p is at least gap clear."""
        return bool(self(p, ignore)[0] >= gap)

    def line(self, a, b, gap, ignore=()):
        """True if every point from a to b is at least gap clear."""
        n = max(2, int(math.dist(a, b) / 0.05) + 1)
        return bool((self(np.linspace(a, b, n), ignore) >= gap).all())


def outline_pts(poly, base, h, step=0.05):
    """Points every step along the outline poly (robot frame) placed at base facing h."""
    pts = []
    for a, b in zip(poly, poly[1:] + poly[:1]):
        n = max(2, int(math.dist(a, b) / step) + 1)
        pts.append(np.linspace(a, b, n))
    c, s = math.cos(h), math.sin(h)
    return np.concatenate(pts) @ np.array([[c, s], [-s, c]]) + base


def fits(clr, base, h, ignore=(), poly=FOOT, gap=0.05):
    """True if the robot's outline at base facing h is gap clear of everything."""
    return bool((clr(outline_pts(poly, base, h), ignore) >= gap).all())


def funnel_room(clr, base, h, b, ahead, ignore):
    """True if, at base facing h, the arms have room to unfold and then stay clear, open, from
    there to 10 cm past the catch of the object at b."""
    u = unit(h)
    end = b - (ahead - 0.1) * u
    hinges = [base + 0.10 * u + s * 0.23 * np.array([-u[1], u[0]]) for s in (1, -1)]
    return (all(clr.point(p, ARM_SWEEP, ignore) for p in hinges)
            and all(fits(clr, p, h, ignore, FUNNELED, 0.10) for p in (base, (base + end) / 2, end)))


def cage_heading(b, clr, ignore, first=None, ahead=IN_CAGE, outline=CAGED, stand=STAND, funnel=False):
    """Heading for caging the large sphere (or trapping a small object) at b, or None. Prefer
    first (default: facing the bay), then up to 180 deg either side, every 10 deg (a ball among three pillars had one 10 deg window).
    The robot must fit behind it, the arms need room to unfold there, and the caged outline must
    fit where it is. stand: the gap between plate and object where the robot stops to unfold.
    funnel: the open arms must also clear everything from there to 10 cm past the catch (an arm
    caught a pillar 0.56 m from the small sphere and the wheels slipped, seed 17, 18 Dec)."""
    first = heading(b, OPEN) if first is None else first
    for turn in [0.0] + [s * math.radians(d) for d in range(10, 181, 10) for s in (1, -1)]:
        h = wrap(first + turn)
        u = unit(h)
        base = b - (ahead + stand) * u
        hinges = [base + 0.10 * u + s * 0.23 * np.array([-u[1], u[0]]) for s in (1, -1)]
        if (fits(clr, base, h, ignore) and all(clr.point(p, ARM_SWEEP, ignore) for p in hinges)
                and fits(clr, b - ahead * u, h, ignore, outline, 0.03)
                and (not funnel or funnel_room(clr, base, h, b, ahead, ignore))):
            return h
    return None


def parked(clr, base, h, ignore):
    """True if the robot fits at base facing h, and can get there: either straight in from RUN_IN
    further back, or by turning on the spot there (its corners sweep a 0.46 m circle)."""
    return fits(clr, base, h, ignore) and (fits(clr, base - RUN_IN * unit(h), h, ignore)
                                           or clr.point(base, 0.47, ignore))


class Mission(Node):
    """The whole task: find the three objects, deliver them, park in the bay's opening."""
    def __init__(self):
        """Set up the publishers, the inputs, the Nav2 clients and what the mission remembers."""
        super().__init__('push_mission')
        self.start = (self.declare_parameter('start_x', 0.0).value,
                      self.declare_parameter('start_y', -2.47).value,
                      self.declare_parameter('start_yaw', 1.5708).value)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.arm_cmd = self.create_publisher(Float64MultiArray, '/arm_controller/commands', 10)
        self.foot_pubs = [self.create_publisher(Polygon, f'/{c}/footprint', 1)
                          for c in ('local_costmap', 'global_costmap')]
        self.monitor = AsyncParameterClient(self, 'collision_monitor')
        self.controller = AsyncParameterClient(self, 'controller_server')
        self.scans = deque(maxlen=300)       # (time, [(x, y, r)]) in the world frame
        self.clr = None
        self.objs = {}                       # key -> np.array([x, y])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(DetectedObjects, '/objects', self.on_objects, 10)
        self.image = None                    # (time it came, latest camera frame)
        self.laser = None                    # latest raw scan, to check a trapped object
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'laser', m), 10)
        self.create_subscription(Image, '/camera/image', lambda m: setattr(self, 'image', (self.now(), m)), 1)
        self.nav = BasicNavigator('push_mission_nav')
        self.short = 0.0                     # how far short of its pose the last go_to stopped

    # ---- inputs -------------------------------------------------------------------
    def on_map(self, m):
        """Build the clearance map from the saved map."""
        grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        self.clr = Clearance(grid == 0, m.info.resolution,
                             (m.info.origin.position.x, m.info.origin.position.y), self.start)

    def on_objects(self, msg):
        """Keep the detector's sightings, in world coordinates, with their time."""
        if not msg.objects:
            dets = []
        else:
            xy = map_to_world([(o.x, o.y) for o in msg.objects], self.start)
            dets = [(x, y, o.radius) for (x, y), o in zip(xy, msg.objects)]
        self.scans.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, dets))

    def now(self):
        """Sim time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, sec):
        """Wait sec seconds of sim time."""
        t = self.now()
        while self.now() - t < sec:
            time.sleep(0.02)

    def pose(self):
        """Robot (x, y, yaw) in the world frame, from AMCL."""
        while True:
            try:
                t = self.tf.lookup_transform('map', 'base_footprint', Time())
                break
            except TransformException:
                time.sleep(0.05)
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = map_to_world((t.transform.translation.x, t.transform.translation.y), self.start)[0]
        return x, y, wrap(yaw + self.start[2])

    def log(self, text):
        """Print a line to the terminal."""
        self.get_logger().info(text)

    # ---- driving ------------------------------------------------------------------
    def send(self, v, w):
        """Send one speed command: v forward (m/s), w turning (rad/s)."""
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd.publish(m)

    def stop(self):
        """Stop the wheels and wait for the robot to settle."""
        for _ in range(5):
            self.send(0.0, 0.0)
            time.sleep(0.05)
        self.wait(0.3)

    def turn_to(self, h, w=0.8):
        """Turn on the spot to heading h, at w rad/s at most."""
        t_end = self.now() + 20.0
        while self.now() < t_end:
            err = wrap(h - self.pose()[2])
            if abs(err) < 0.025:
                break
            self.send(0.0, math.copysign(max(0.15, min(w, 1.5 * abs(err))), err))
            time.sleep(0.05)
        self.stop()

    def drive(self, h, legs, at=None):
        """Straight along heading h, holding it: legs = [(distance, speed), ...], measured from
        the start along h. Negative speeds drive backwards (the robot still faces h).
        at = (distance, fn): call fn once on the way, without stopping, when that far along."""
        x0, y0, _ = self.pose()
        u = unit(h)
        sign = 1.0 if legs[0][1] > 0 else -1.0
        total = sum(d for d, _ in legs)
        t_end = self.now() + sum(d / abs(v) for d, v in legs) + 10.0
        while self.now() < t_end:
            x, y, yaw = self.pose()
            done = sign * ((x - x0) * u[0] + (y - y0) * u[1])
            if done >= total:
                break
            if at is not None and done >= at[0]:
                at[1]()
                at = None
            acc = 0.0
            for d, v in legs:
                acc += d
                if done < acc:
                    break
            self.send(v, max(-0.5, min(0.5, 2.0 * wrap(h - yaw))))
            time.sleep(0.05)
        self.stop()

    def glide(self, p, h, v=0.08, look=0.15):
        """Forward onto the line through p along h, steering, stopping level with p. A longer look
        curves on more gently."""
        t_end = self.now() + 20.0
        while self.now() < t_end:
            x, y, yaw = self.pose()
            b, along = glide_heading(np.array((x, y)), p, h, look)
            if along <= 0.0:
                break
            self.send(v, max(-0.5, min(0.5, 2.0 * wrap(b - yaw))))
            time.sleep(0.05)
        self.stop()

    def back(self, dist, v=0.15):
        """Reverse dist metres in a straight line."""
        self.drive(self.pose()[2], [(dist, -v)])

    def go_to(self, p, h, fine=True, face=None):
        """Nav2 to 0.3 m behind (p, h), as Nav2 gives up close to an object, then (if fine) drive
        the rest and line up exactly with short straight moves. Not fine: stop 0.3 m short, as Nav2
        left it (no extra turns: the caller turns once itself). face: carrying, first turn (at
        this rate, rad/s) to face along Nav2's planned path. When Nav2 itself turns on the spot
        with the bigger outline, its controller sees a collision and gives up (seeds 17 and 31,
        18 Dec)."""
        g = PoseStamped()
        g.header.frame_id = 'map'
        pre = np.asarray(p) - RUN_IN * unit(h)
        if not fits(self.clr, pre, h):              # against a wall: Nav2 goes to the pose itself
            pre = np.asarray(p, float)
        self.short = math.dist(pre, p)
        g.pose.position.x, g.pose.position.y = (float(v) for v in world_to_map(pre, self.start)[0])
        g.pose.orientation.z = math.sin((h - self.start[2]) / 2)
        g.pose.orientation.w = math.cos((h - self.start[2]) / 2)
        x, y, _ = self.pose()
        if math.dist((x, y), p) > 0.3:
            path = self.nav.getPath(g, g) if face else None     # planned from where the robot is
            if path is not None and path.poses:
                pts = map_to_world([(q.pose.position.x, q.pose.position.y) for q in path.poses], self.start)
                ahead = [q for q in pts if math.dist(q, (x, y)) > 0.5]
                # No room to turn with the arms out (an arm hit a pillar, 18 Dec): back out the way it came in
                for _ in range(5):
                    if self.clr.point(np.array(self.pose()[:2]), self.reach + 0.05):
                        break
                    self.back(0.1)
                if ahead:
                    self.turn_to(heading(self.pose()[:2], ahead[0]), face)
            self.nav.goToPose(g)
            t0, close = self.now(), False
            while not self.nav.isTaskComplete():
                if self.now() - t0 > 120.0:
                    self.nav.cancelTask()
                    break
                # Stop Nav2 25 cm out. Closer in, its controller hunts for a goal it is too near
                # to drive to, turning to and fro on the spot (18 s, fixed layout 18 Dec)
                if math.dist(self.pose()[:2], pre) < 0.25:
                    self.nav.cancelTask()
                    close = True
                    break
                time.sleep(0.1)
            if not close and self.nav.getResult() != TaskResult.SUCCEEDED:
                self.log('Nav2 did not reach the goal')
        x, y, yaw = self.pose()
        e = np.asarray(p if fine else pre) - (x, y)
        d = float(np.hypot(*e))
        if d > 0.3 + RUN_IN:
            self.log(f'stuck {d:.2f} m from ({p[0]:+.2f}, {p[1]:+.2f})')
            return False
        u, tol = unit(h), 0.03
        if fine and d > 0.03 and float(e @ u) > 0.1 and abs(e[0] * u[1] - e[1] * u[0]) < float(e @ u):
            self.turn_to(glide_heading(np.array((x, y)), p, h)[0])   # one turn, then curve onto the line
            self.glide(p, h)                         # curve onto the line: no turn away and back
            x, y, yaw = self.pose()
            e = np.asarray(p) - (x, y)
            d, tol = float(np.hypot(*e)), 0.05
        if fine and d > tol:                         # far off to the side or past p: square moves
            b = math.atan2(e[1], e[0])
            if abs(wrap(b - yaw)) < math.pi / 2:
                self.turn_to(b)
                self.drive(b, [(d, 0.08)])
            else:
                self.turn_to(b + math.pi)
                self.drive(b + math.pi, [(d, -0.08)])
        if fine:
            self.turn_to(h)
        return True

    # ---- seeing -------------------------------------------------------------------
    def look(self, sec=1.5):
        """Objects seen in most scans over sec seconds (robot still): [(x, y, r)]."""
        t0 = self.now()
        self.wait(sec)
        scans = [d for t, d in list(self.scans) if t >= t0]
        groups = []                                  # [sum x, sum y, sum r, count]
        for dets in scans:
            for x, y, r in dets:
                for g in groups:
                    if math.hypot(g[0] / g[3] - x, g[1] / g[3] - y) < 0.25:
                        g[0] += x
                        g[1] += y
                        g[2] += r
                        g[3] += 1
                        break
                else:
                    groups.append([x, y, r, 1])
        return [(g[0] / g[3], g[1] / g[3], g[2] / g[3]) for g in groups
                if g[3] >= 0.4 * max(1, len(scans)) and g[2] / g[3] < 0.4
                and self.clr((g[0] / g[3], g[1] / g[3]), self.clr.objects)[0] >= 0.08]  # not hugging a wall

    def set_objs(self):
        """Put the known objects on the clearance map, except those already at the bay."""
        self.clr.objects = {k: (p[0], p[1], RADIUS[kind(k)]) for k, p in self.objs.items()
                            if not at_bay(p)}

    def refresh(self, moved=None):
        """Update each known object from a fresh look; returns the keys seen. Objects match
        sightings of their size within 0.7 m; the one being handled (moved) picks last. Anything
        out of sight keeps its last place (a far sighting may be a wall corner or another object)."""
        dets, seen = self.look(), set()
        for k, p in [(k, p) for k, p in self.objs.items() if k != moved] + (
                [(moved, self.objs[moved])] if moved in self.objs else []):
            c = [d for d in dets if (d[2] >= LARGE_MIN_R) == (kind(k) == 'large')
                 and math.hypot(d[0] - p[0], d[1] - p[1]) < 0.7]
            if c:
                d = min(c, key=lambda d: math.hypot(d[0] - p[0], d[1] - p[1]))
                self.objs[k] = np.array(d[:2])
                dets.remove(d)
                seen.add(k)
        self.set_objs()
        return seen

    def find(self, key):
        """Refresh; if key is out of sight, go and look near where it was seen this run (objects
        do not move unless pushed), then from the look-out points. A small object only shows as a
        few LiDAR points from beyond about 2.5 m, and a look-out right next to it is skipped."""
        if key in self.refresh(key):
            return True
        b = self.objs[key]
        x, y, _ = self.pose()
        side = heading(b, (x, y))
        for turn in (0.0, 0.8, -0.8, 1.6, -1.6):              # robot's side first, then round it
            spot = b + 1.2 * unit(side + turn)
            if self.clr.point(spot, 0.6, (key,)):
                self.log(f'looking for {key} from near where it was seen, ({spot[0]:+.1f}, {spot[1]:+.1f})')
                self.go_to(spot, heading(spot, b), fine=False)
                if key in self.refresh(key):
                    return True
                break
        for spot in LOOKOUTS:
            if self.clr.point(spot, 0.6):
                self.log(f'looking for {key} from ({spot[0]:+.1f}, {spot[1]:+.1f})')
                self.go_to(np.array(spot), heading(spot, (0.0, 0.0)))
                if key in self.refresh(key):
                    return True
        return False

    def colour(self, key):
        """Turn to face a small object and read its colour off the camera: 'red', 'green' or None."""
        x, y, _ = self.pose()
        self.turn_to(heading((x, y), self.objs[key]))
        t = self.now()
        self.wait(0.6)                               # a frame taken after the turn (5 a second)
        if self.image is None or self.image[0] < t:
            return None
        x, y, yaw = self.pose()
        cam = np.array((x, y)) + CAM_X * unit(yaw)
        m = self.image[1]
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        return colour_at(img, wrap(heading(cam, self.objs[key]) - yaw), math.dist(cam, self.objs[key]))

    def survey(self):
        """Find one large and two small objects, driving to look-out points if some are hidden."""
        for spot in (None,) + LOOKOUTS:
            if spot is not None:
                self.set_objs()
                if not self.clr.point(spot, 0.6):            # an object is there: look from elsewhere
                    continue
                self.log(f'looking from ({spot[0]:+.1f}, {spot[1]:+.1f})')
                self.go_to(np.array(spot), heading(spot, (0.0, 0.0)))
            for x, y, r in self.look(2.0):
                k = 'large' if r >= LARGE_MIN_R else 'small'
                same = [o for o in self.objs if kind(o) == k]
                # any known object nearby is the same one: from far a large sphere can look small
                if len(same) < (1 if k == 'large' else 2) and all(
                        math.hypot(x - p[0], y - p[1]) > 0.7 for p in self.objs.values()):
                    key = k if k == 'large' else f'small{len(same) + 1}'
                    self.objs[key] = np.array((x, y))
                    self.log(f'found {key} at ({x:+.2f}, {y:+.2f})')
            if len(self.objs) == 3:
                break
        self.set_objs()
        return len(self.objs) == 3

    # ---- moving objects -----------------------------------------------------------
    def approach(self, key, aim):
        """Go behind the object for a push planned by aim(position) -> (heading, ...) or None.
        Far detections can be 0.25 m out, so look again from close by and correct, up to 3 times."""
        r = RADIUS[kind(key)]
        for _ in range(3):
            b = self.objs[key].copy()
            plan = aim(b)
            if plan is None or not self.go_to(b - (FACE + r + STAND) * unit(plan[0]), plan[0]):
                return None
            self.refresh()
            if math.dist(b, self.objs[key]) < 0.03:
                break
        return plan

    def arms(self, pose, sec=2.0):
        """Send the arms to a pose and wait sec for them to get there."""
        self.arm_cmd.publish(Float64MultiArray(data=[float(v) for v in pose]))
        self.wait(sec)

    def carrying(self, outline):
        """Tell Nav2 about a caged or trapped object (outline, or None when it is gone): the robot's
        outline grows to include the arms and the object, and
        the collision monitor (which would see the ball inside the outline and hold the robot
        still) is switched off, and Nav2 slows down: braking at 0.3 m/s while turning 1 rad/s at a
        goal let the caged ball out past a forearm (seeds 7 and 11, 15 Dec). A trapped small
        object is held tighter, so it goes faster."""
        on = outline is not None
        self.reach = max(math.hypot(*q) for q in (outline if on else FOOT))   # what a turn on the spot sweeps
        speed = 0.25 if outline is TRAPPED else 0.15 if on else 0.3
        poly = Polygon(points=[Point32(x=float(x), y=float(y)) for x, y in (outline if on else FOOT)])
        for p in self.foot_pubs:
            p.publish(poly)
        for client, params in (
                (self.monitor, [Parameter('FootprintApproach.enabled', value=not on)]),
                (self.controller, [Parameter('FollowPath.desired_linear_vel', value=speed),
                                   Parameter('FollowPath.rotate_to_heading_angular_vel',
                                             value=0.5 if on else 1.0)])):
            if not client.wait_for_services(5.0):
                self.log(f'could not reach Nav2 for {params[0].name}')
                continue
            f = client.set_parameters(params)
            t0 = self.now()
            while not f.done() and self.now() - t0 < 5.0:
                time.sleep(0.05)
            if not f.done() or not all(r.successful for r in f.result().results):
                self.log(f'could not set {[p.name for p in params]}')
        self.wait(1.0)

    def caged(self):
        """True if the LiDAR sees the large sphere where the cage holds it."""
        x, y, yaw = self.pose()
        spot = np.array((x, y)) + IN_CAGE * unit(yaw)
        return any(math.hypot(d[0] - spot[0], d[1] - spot[1]) < 0.2 for d in self.look())

    def cage_large(self):
        """Close the arms around the large sphere. True if it ends up in the cage. The robot
        stops STAND behind it, opens the arms as a funnel, looks again from close by, turns to
        face the ball's centre and creeps on until the ball is at the plate, then bends the
        elbows across its front."""
        key = 'large'
        for _ in range(3):
            if not self.find(key):
                self.log('cannot find the large sphere')
                return False
            # Facing the carry's first stop, so the carry starts straight: a turn on the spot
            # near the arena centre let the ball roll out of the cage (seed 962, 18 Dec)
            b = self.objs[key]
            h = cage_heading(b, self.clr, (key,), heading(b, (0.0, self.line_up_y(key))))
            if h is None:
                self.log(f'no room to cage the large sphere at ({self.objs[key][0]:+.2f}, {self.objs[key][1]:+.2f})')
                return False
            if self.approach(key, lambda b: (h,)) is None:
                return False
            self.arms(FUNNEL)
            self.refresh(key)
            x, y, _ = self.pose()
            b = self.objs[key]
            h = heading((x, y), b)
            self.turn_to(h)
            # Creep 12 cm past the expected contact so the plate is surely pushing the ball, and
            # close the elbows on the move, keeping it against the plate (tested: caged with the
            # ball up to 10 cm off either way; at a stop it rolls ahead and the forearms wedge it)
            reach = math.dist((x, y), b) - IN_CAGE + 0.11
            self.drive(h, [(reach + 0.05, 0.05)],
                       at=(reach, lambda: self.arm_cmd.publish(Float64MultiArray(data=CAGE))))
            self.wait(1.5)
            if self.caged():
                self.log('large sphere caged')
                return True
            self.log('the large sphere is not in the cage; trying again')
            self.arms(FUNNEL)
            self.back(0.4)
            self.arms(FOLDED)
        return False

    def line_up_y(self, key):
        """Where on the bay's centre line to stop and turn before the straight run in: well back
        (near the arena centre Gazebo sometimes ignores the arms touching an object, tested 15 Dec,
        so a stop or turn there lets it roll out; the straight push works everywhere), and behind
        anything in the lane, which then gets pushed in ahead."""
        lane = [p[1] for k, p in self.objs.items() if k != key and abs(p[0]) < 0.6 and p[1] < OPEN[1]]
        return max(-2.0, min([-1.0] + [y - 1.0 for y in lane]))

    def near_points(self, m, x, y, yaw):
        """Scan points 0.30-0.45 m ahead of the LiDAR within 25 deg, leaving out the map's walls."""
        r = np.asarray(m.ranges, float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        k = np.isfinite(r) & (np.abs(a) < math.radians(25)) & (r >= 0.30) & (r <= 0.45)
        if not k.any():
            return 0
        pts = np.array((x, y)) + LIDAR_X * unit(yaw) + np.stack(
            [r[k] * np.cos(yaw + a[k]), r[k] * np.sin(yaw + a[k])], axis=1)
        return int((self.clr(pts, tuple(self.clr.objects)) > 0.15).sum())

    def trapped(self):
        """True if the LiDAR sees the trapped object. Against the plate it is too close to see, so
        back off 10 cm slowly: the arm tips drag it along at the front of the trap, 0.30-0.45 m from
        the LiDAR, where scan points are counted (tested 18 Dec: 10-28 points when trapped, none when
        it had got away). Counted while backing: once the robot stops a sphere rolls back to the plate."""
        if self.laser is None:
            return False
        x0, y0, _ = self.pose()
        best, seen = 0, None
        while True:
            x, y, yaw = self.pose()
            if math.dist((x, y), (x0, y0)) >= 0.10:
                break
            self.send(-0.05, 0.0)
            if self.laser is not seen:
                seen = self.laser
                best = max(best, self.near_points(seen, x, y, yaw))
            time.sleep(0.05)
        self.stop()
        return best >= 5

    def trap_small(self, key):
        """Trap a small object in the arms; True if the LiDAR then sees it held. The robot comes at
        it from its own side, stops short, opens the arms as a funnel, creeps on 5 cm past the
        expected contact and closes them on the move (tested 18 Dec: 28/28 trapped, up to 15 cm off
        centre, and held through curves, stops and spins)."""
        for _ in range(3):
            if not self.find(key):
                self.log(f'cannot find {key}')
                return False
            x, y, _ = self.pose()
            b = self.objs[key]
            # stand: the furthest Nav2 leaves it. Near a wall the open arms never clear: then without that check
            room = (b, self.clr, (key,), heading((x, y), b), IN_TRAP, TRAPPED, NEAR + 0.25 - IN_TRAP)
            h = cage_heading(*room, funnel=True) or cage_heading(*room)
            if h is None:
                self.log(f'no room to trap {key} at ({b[0]:+.2f}, {b[1]:+.2f})')
                return False
            # Nav2 goal NEAR from its centre; stopped 25 cm before that, about where the costmap's inflation starts
            if not self.go_to(b - (NEAR - RUN_IN) * unit(h), h, fine=False):
                return False
            x, y, _ = self.pose()
            if not funnel_room(self.clr, np.array((x, y)), heading((x, y), b), b, IN_TRAP, (key,)):
                self.log(f'no room for the arms here; lining up behind {key}')   # to the checked spot exactly
                self.go_to(b - (IN_TRAP + room[-1]) * unit(h), h)
                x, y, _ = self.pose()
            self.turn_to(heading((x, y), b))         # face it before the arms open: side-on, an arm knocks it away
            self.arms(FUNNEL)
            self.refresh(key)
            x, y, _ = self.pose()
            b = self.objs[key]
            h = heading((x, y), b)                   # the creep steers onto it: no second turn
            reach = math.dist((x, y), b) - IN_TRAP + 0.05
            self.drive(h, [(max(0.0, reach - 0.15), 0.1), (min(reach, 0.15) + 0.05, 0.05)],
                       at=(reach, lambda: self.arm_cmd.publish(Float64MultiArray(data=TRAP))))
            self.wait(1.0)
            if self.trapped():
                self.log(f'{key} trapped')
                return True
            self.log(f'{key} is not in the arms; trying again')
            self.arms(FUNNEL)
            self.back(0.4)
            self.arms(FOLDED)
        return False

    def carry_small(self, key, deep):
        """Carry the trapped object to just short of the bay's opening on its centre line, turn once
        to face the bay, let go before the line, fold the arms and push it in with the plate in one
        go, stopping when its centre is at y deep, then back out once. The arms never go into the
        bay, so they cannot catch its walls. The push stops on position, short of the back wall:
        wheels spinning against it would spoil the odometry before the large sphere's carry."""
        self.clr.objects.pop(key, None)
        self.carrying(TRAPPED)
        # shortcut: an object in the lane between here and the opening still gets pushed in ahead
        start = np.array((0.0, LET_GO_Y - 0.6))
        # Nav2 stops 25 cm out from 0.9 m short of the door, then one turn and a gentle curve
        # onto the centre line: the folded robot is 0.50 m wide in the 1.0 m opening
        if not self.go_to(start, math.pi / 2, fine=False, face=0.8):   # the trap holds through spins
            self.arms(FUNNEL)
            self.back(0.4)
            self.arms(FOLDED)
            self.carrying(None)
            return False
        door = np.array((0.0, LET_GO_Y))
        self.turn_to(glide_heading(np.array(self.pose()[:2]), door, math.pi / 2, 0.4)[0])   # one turn, then curve on
        self.glide(door, math.pi / 2, 0.15, 0.4)
        self.turn_to(math.pi / 2)                    # let go square: 20 deg off, the sphere rolled off the plate (seed 3)
        self.arms(RELEASE)
        self.arms(FOLDED)
        self.carrying(None)
        d = deep - RADIUS['small'] - FACE - self.pose()[1]
        self.drive(math.pi / 2, [(d - 0.15, 0.3), (0.15, 0.15)])     # slow for the end: no overshoot into the back wall
        self.back(self.pose()[1] - 1.0, 0.3)
        self.objs[key] = np.array((self.pose()[0], deep))
        self.log(f'carried {key} into the bay, pushed to y {deep:.2f}')
        return True

    def carry_large(self):
        """Carry the caged large sphere onto the bay's centre line, behind anything in the lane
        (the ball pushes it in ahead of itself), then straight into the bay. Then it lets go and
        backs off 15 cm with the arms open: they are 0.80 m wide in the 1 m opening, so nothing
        gets past, and if the ball rolls back out it stops on the plate, still wholly in."""
        self.clr.objects.pop('large', None)
        self.carrying(CAGED)
        ok = self.go_to(np.array((0.0, self.line_up_y('large'))), math.pi / 2, face=0.5)   # faster, the ball slips out
        if not ok or not self.caged():
            self.log('the large sphere is not in the cage any more')
            self.arms(FOLDED)
            self.carrying(None)
            return False
        d = CARRY_Y - IN_CAGE - self.pose()[1]
        self.drive(math.pi / 2, [(d - 0.15, 0.2), (0.15, 0.1)])
        self.arms(FUNNEL)
        self.back(self.pose()[1] + FACE - DOOR_Y, 0.05)
        self.log('carried the large sphere into the bay, let go; parked as the door')
        return True

    def guard(self):
        """Without the large sphere to carry: sweep the lane in front of the bay with the arms
        straight out sideways, then drive into the opening with the arms caged (0.71 m wide) and
        stay as its door. A sphere in the bay rolls back out at a few mm/s and never stops by
        itself: the sweep pushes back any that have left, and the cage holds them in."""
        self.refresh()
        lane = [p[1] for p in self.objs.values() if abs(p[0]) < 0.8 and p[1] < OPEN[1]]
        y0 = max(-2.0, min([0.3] + [y - 0.8 for y in lane]))     # start behind anything in the lane
        if not self.go_to(np.array((0.0, y0)), math.pi / 2):
            return
        self.arms(SWEEP)
        self.drive(math.pi / 2, [(1.2 - FACE - self.pose()[1], 0.2)])   # arms 0.4 m short of the bay walls
        self.back(0.3)
        self.arms(CAGE)                                        # unfold here: inside the bay they hit the walls
        self.carrying(CAGED)
        self.drive(math.pi / 2, [(DOOR_Y - FACE - self.pose()[1], 0.1)])
        self.log('parked in the opening as its door')

    # ---- the mission --------------------------------------------------------------
    def run(self):
        """The mission from start to finish; logs what went in."""
        self.log('waiting for the map, AMCL, Nav2 and the detector')
        while self.clr is None or not self.scans:
            time.sleep(0.2)
        self.pose()
        self.nav.nav_to_pose_client.wait_for_server()
        t_start = self.now()
        if not self.survey():
            self.log(f'only found {sorted(self.objs)}; carrying on with those')
        results = {}
        smalls = sorted((k for k in self.objs if k != 'large'),
                        key=lambda k: math.dist(self.pose()[:2], self.objs[k]))
        # The camera tells them apart by colour; the cylinder goes in first, to the back wall
        cols = {k: self.colour(k) for k in smalls}
        self.log('colours: ' + ', '.join(f'{k} {c}' for k, c in cols.items()))
        greens = [k for k in smalls if cols[k] == 'green']
        reds = [k for k in smalls if cols[k] == 'red']
        cyl = greens[0] if len(greens) == 1 else None
        if cyl is None and len(reds) == 1 and len(smalls) == 2:
            cyl = next(k for k in smalls if k != reds[0])
        order = sorted(smalls, key=lambda k: k != cyl)
        for k in order:
            name = k if cyl is None else 'cylinder' if k == cyl else 'small sphere'
            deep = SPHERE_IN if 'in' in results.values() else CYL_IN
            results[name] = 'in' if self.trap_small(k) and self.carry_small(k, deep) else 'fail'
        results['large sphere'] = 'fail'
        for _ in range(3):                           # lost on the way: find it and cage it again
            if 'large' not in self.objs or not self.cage_large():
                break
            if self.carry_large():
                results['large sphere'] = 'carried in'
                break
        if results['large sphere'] == 'fail':
            self.guard()
        self.log(f'done in {self.now() - t_start:.0f} s: ' +
                 ', '.join(f'{k} {v}' for k, v in results.items()))


def main(args=None):
    """Spin the node in a background thread and run the mission in this one."""
    rclpy.init(args=args)
    node = Mission()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.stop()
    node.nav.destroy_node()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""Push the three objects into the bay, using only the LiDAR detector, AMCL and Nav2.

    ros2 run bayrobot_tasks push_mission --ros-args -p use_sim_time:=true

Start sim.launch.py, navigation.launch.py and object_detector first. Nothing here
reads Gazebo: object positions come from /objects (the detector), the robot's
position from AMCL (map -> base_footprint), and free space from /map.

How each object is moved (tested 13 Dec, see README):
  spheres   have no rolling resistance, and a round object pushed by the flat
            front goes straight along the robot's heading. So a sphere with a clear
            line to the middle of the opening is pushed along that line and let go
            (a "shot"); it rolls in and stops at the back wall. A sphere with no
            clear shot is tapped slowly towards a spot that has one, and the robot
            drives ahead and parks square-on in its path, which stops it dead.
  cylinder  slides, and the floor lets it slide only along the world x and y axes.
            It is pushed in straight legs along the axes: onto the bay's centre
            line, then +y into the bay. It stops when the robot stops. The LiDAR
            cannot see it on the plate (closer than 0.3 m), so each leg is at most
            1 m, with a look between legs.
  which is which: the large sphere is the wide one. The small sphere and the
            cylinder look the same to the LiDAR, so the first small object is
            tapped: if it keeps rolling it is the sphere.
Order: small sphere, cylinder, large sphere. A sphere never quite stops at the back wall: with
no rolling resistance it slowly rolls back out (seen in tests). So the run ends with a sweep of
the lane in front of the bay, wings out, and the robot parks in the opening as its door.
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
from geometry_msgs.msg import PoseArray, PoseStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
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
CYL_IN_Y = 1.85                      # cylinder pushed until its centre is here (0.1 m past the strip)
MAX_LEG = 1.0                        # longest cylinder push without a look
TAP = 0.05                           # m/s, the test tap for a small object with a clear shot
SLOW = 0.15                          # tap speed from this far before the expected contact: positions can be ~10 cm out
RUN_IN = 0.3                         # Nav2 stops this far behind a push or catch pose
LOOKOUTS = ((0.0, -0.8), (2.2, -0.3), (-2.2, -0.2), (2.0, 2.9), (-2.0, 2.9), (0.0, 3.4))
BODY_GAP = 0.30                      # clearance either side of the robot's centre line when driving straight


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def unit(h):
    return np.array([math.cos(h), math.sin(h)])


def heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def kind(key):
    return 'large' if key.startswith('large') else 'small'


def in_bay(p, r):
    return abs(p[0]) <= BAY_HW - r and p[1] - r >= STRIP_IN and p[1] + r <= BAY_BACK


def at_bay(p):
    """In the bay or its mouth: the next object or the parked robot pushes it deeper."""
    return abs(p[0]) < BAY_HW and p[1] > OPEN[1] - 0.3


def world_to_map(pts, start):
    sx, sy, syaw = start
    d = np.atleast_2d(pts) - (sx, sy)
    c, s = math.cos(syaw), math.sin(syaw)
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], axis=1)


def map_to_world(pts, start):
    sx, sy, syaw = start
    p = np.atleast_2d(pts)
    c, s = math.cos(syaw), math.sin(syaw)
    return np.stack([sx + c * p[:, 0] - s * p[:, 1], sy + s * p[:, 0] + c * p[:, 1]], axis=1)


class Clearance:
    """Free distance at world points: to the map's walls, pillars and bay, and to the objects."""

    def __init__(self, free, res, origin, start):
        self.dist = distance_transform_edt(free) * res
        self.res, self.origin, self.start = res, np.asarray(origin, float), start
        self.objects = {}            # key -> (x, y, r)

    def __call__(self, pts, ignore=()):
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
        return bool(self(p, ignore)[0] >= gap)

    def line(self, a, b, gap, ignore=()):
        n = max(2, int(math.dist(a, b) / 0.05) + 1)
        return bool((self(np.linspace(a, b, n), ignore) >= gap).all())


def fits(clr, base, h, ignore=()):
    """True if the robot's outline at base facing h is 5 cm clear of everything."""
    xs, ys = np.linspace(-0.38, FACE, 11), np.linspace(-0.25, 0.25, 11)
    body = np.concatenate([np.stack([xs, np.full(11, s)], 1) for s in (-0.25, 0.25)]
                          + [np.stack([np.full(11, x), ys], 1) for x in (-0.38, FACE)])
    c, s = math.cos(h), math.sin(h)
    return bool((clr(body @ np.array([[c, s], [-s, c]]) + base, ignore) >= 0.05).all())


def parked(clr, base, h, ignore):
    """True if the robot fits at base facing h, and can get there: either straight in from RUN_IN
    further back, or by turning on the spot there (its corners sweep a 0.46 m circle)."""
    return fits(clr, base, h, ignore) and (fits(clr, base - RUN_IN * unit(h), h, ignore)
                                           or clr.point(base, 0.47, ignore))


def rolls_clear(clr, b, p, r, ignore):
    """True if a ball of radius r rolls from b to p with 5 cm to spare; one starting nearer
    something (e.g. left beside a pillar) only has to get no nearer over its first 0.3 m."""
    n = max(2, int(math.dist(b, p) / 0.05) + 1)
    pts = np.linspace(b, p, n)
    near = min(r + 0.05, clr(b, ignore)[0] - 0.005)
    need = np.where(np.hypot(*(pts - b).T) < 0.3, near, r + 0.05)
    return bool((clr(pts, ignore) >= need).all())


def shot(b, r, clr, ignore):
    """(heading, push length) for a straight shot from b at the middle of the opening, or None.
    Tested good up to 40 deg off the bay's centre line and 3 m out."""
    v = OPEN - b
    D = float(np.hypot(*v))
    if b[1] > OPEN[1] - 0.5 or not 0.9 <= D <= 3.2 or math.atan2(abs(v[0]), v[1]) > math.radians(40):
        return None
    h = heading(b, OPEN)
    u = unit(h)
    push = max(0.3, D - 0.75)            # robot stops ~0.45 m short of the opening, the ball rolls on
    contact = b - (FACE + r) * u
    stage = contact - STAND * u
    if (rolls_clear(clr, b, OPEN, r, ignore) and clr.line(stage, contact + push * u, BODY_GAP, ignore)
            and parked(clr, stage, h, ignore)):
        return h, push
    return None


def catch_spot(b, p, r, clr, ignore):
    """Robot (position, heading) that stops a ball rolling from b with its centre at p, or None."""
    u = unit(heading(b, p))
    base = p + (FACE + r) * u
    h = math.atan2(-u[1], -u[0])
    if parked(clr, base, h, ignore) and clr.line(p, base, BODY_GAP, ignore):
        return base, h
    return None


def hop(b, r, clr, ignore, targets):
    """(spot, tap heading): the best of targets to roll the ball from b to and stop it at, or None."""
    best = None
    for p in targets:
        d = math.dist(b, p)
        if d < 0.7:
            continue
        u = unit(heading(b, p))
        stage = b - (FACE + r + STAND) * u
        if not (parked(clr, stage, heading(b, p), ignore) and rolls_clear(clr, b, p, r, ignore)
                and catch_spot(b, p, r, clr, ignore)):
            continue
        cost = d + 3.0 * abs(math.atan2(OPEN[0] - p[0], OPEN[1] - p[1]))   # prefer spots on the centre line
        if best is None or cost < best[0]:
            best = (cost, np.asarray(p), heading(b, p))
    return None if best is None else best[1:]


def plan_hop(b, r, clr, ignore):
    """One tap-and-stop towards a spot with a clear shot; if none, the first of two."""
    targets = [np.array((x, y)) for x in np.arange(-1.4, 1.41, 0.2) for y in np.arange(-1.4, 0.81, 0.2)
               if shot(np.array((x, y)), r, clr, ignore)]
    one = hop(b, r, clr, ignore, targets)
    if one is not None:
        return one
    best = None
    for q in (np.array((x, y)) for x in np.arange(-3.2, 3.21, 0.4) for y in np.arange(-3.2, 3.21, 0.4)):
        first = hop(b, r, clr, ignore, [q])
        if first is not None and hop(q, r, clr, ignore, targets) is not None:
            if best is None or math.dist(b, q) < math.dist(b, best[0]):
                best = first
    return best


def cyl_leg_ok(p, q, clr, ignore):
    if math.dist(p, q) < 1e-6:
        return True
    u = (q - p) / math.dist(p, q)
    contact = p - (FACE + 0.1) * u
    stage = contact - STAND * u
    return (clr.line(p, q, 0.15, ignore) and clr.line(stage, q - (FACE + 0.1) * u, BODY_GAP, ignore)
            and parked(clr, stage, math.atan2(u[1], u[0]), ignore))


def cylinder_route(c, clr, ignore):
    """Waypoints for the cylinder along the world axes, ending inside the bay, or None.
    Tries one turn, then two, then three; shortest first."""
    rows = np.arange(-3.2, 1.21, 0.2)
    cols = np.arange(-3.2, 3.21, 0.2)
    lanes = ([c[0]] if abs(c[0]) <= 0.25 else []) + [0.0, 0.2, -0.2]
    routes = []
    for lane in lanes:
        end = (lane, CYL_IN_Y)
        routes.append([(lane, c[1]), end])
        routes += [[(c[0], y), (lane, y), end] for y in rows]
        routes += [[(x, c[1]), (x, y), (lane, y), end] for x in cols for y in rows]

    def cost(rt):
        pts = [tuple(c)] + rt
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:])) + 0.5 * len(rt)

    for rt in sorted(routes, key=cost):
        pts = [np.asarray(c, float)] + [np.asarray(w, float) for w in rt]
        if all(cyl_leg_ok(a, b, clr, ignore) for a, b in zip(pts, pts[1:])):
            return pts[1:]
    return None


class Mission(Node):
    def __init__(self):
        super().__init__('push_mission')
        self.start = (self.declare_parameter('start_x', 0.0).value,
                      self.declare_parameter('start_y', -2.47).value,
                      self.declare_parameter('start_yaw', 1.5708).value)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.wing_cmd = self.create_publisher(Float64MultiArray, '/wing_controller/commands', 10)
        self.scans = deque(maxlen=300)       # (time, [(x, y, r)]) in the world frame
        self.clr = None
        self.objs = {}                       # key -> np.array([x, y])
        self.rolled = set()                  # spheres pushed so far (they may have rolled anywhere)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseArray, '/objects', self.on_objects, 10)
        self.nav = BasicNavigator('push_mission_nav')
        self.short = 0.0                     # how far short of its pose the last go_to stopped

    # ---- inputs -------------------------------------------------------------------
    def on_map(self, m):
        grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        self.clr = Clearance(grid == 0, m.info.resolution,
                             (m.info.origin.position.x, m.info.origin.position.y), self.start)

    def on_objects(self, msg):
        if not msg.poses:
            dets = []
        else:
            xy = map_to_world([(p.position.x, p.position.y) for p in msg.poses], self.start)
            dets = [(x, y, p.position.z) for (x, y), p in zip(xy, msg.poses)]
        self.scans.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, dets))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait(self, sec):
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
        self.get_logger().info(text)

    # ---- driving ------------------------------------------------------------------
    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.cmd.publish(m)

    def stop(self):
        for _ in range(5):
            self.send(0.0, 0.0)
            time.sleep(0.05)
        self.wait(0.3)

    def turn_to(self, h):
        t_end = self.now() + 20.0
        while self.now() < t_end:
            err = wrap(h - self.pose()[2])
            if abs(err) < 0.025:
                break
            self.send(0.0, math.copysign(max(0.15, min(0.8, 1.5 * abs(err))), err))
            time.sleep(0.05)
        self.stop()

    def drive(self, h, legs):
        """Straight along heading h, holding it: legs = [(distance, speed), ...], measured from
        the start along h. Negative speeds drive backwards (the robot still faces h)."""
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
            acc = 0.0
            for d, v in legs:
                acc += d
                if done < acc:
                    break
            self.send(v, max(-0.5, min(0.5, 2.0 * wrap(h - yaw))))
            time.sleep(0.05)
        self.stop()

    def back(self, dist, v=0.15):
        self.drive(self.pose()[2], [(dist, -v)])

    def go_to(self, p, h, fine=True):
        """Nav2 to 0.3 m behind (p, h), as Nav2 gives up close to an object, then (if fine) drive
        the rest and line up exactly with short straight moves. Not fine: stop 0.3 m short."""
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
            self.nav.goToPose(g)
            t0 = self.now()
            while not self.nav.isTaskComplete():
                if self.now() - t0 > 120.0:
                    self.nav.cancelTask()
                    break
            if self.nav.getResult() != TaskResult.SUCCEEDED:
                self.log('Nav2 did not reach the goal')
        x, y, yaw = self.pose()
        e = np.asarray(p if fine else pre) - (x, y)
        d = float(np.hypot(*e))
        if d > 0.3 + RUN_IN:
            self.log(f'stuck {d:.2f} m from ({p[0]:+.2f}, {p[1]:+.2f})')
            return False
        if fine and d > 0.03:
            b = math.atan2(e[1], e[0])
            if abs(wrap(b - yaw)) < math.pi / 2:
                self.turn_to(b)
                self.drive(b, [(d, 0.08)])
            else:
                self.turn_to(b + math.pi)
                self.drive(b + math.pi, [(d, -0.08)])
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
        self.clr.objects = {k: (p[0], p[1], RADIUS[kind(k)]) for k, p in self.objs.items()
                            if not at_bay(p)}

    def refresh(self, moved=None):
        """Update each known object from a fresh look; returns the keys seen. Objects match
        sightings within 0.7 m. The one just pushed (moved) may have rolled anywhere: it takes the
        nearest other sighting of its size, if it is a sphere, that is clear of every other known object. Anything
        out of sight keeps its last place (a far sighting may be a wall corner or another object)."""
        dets, seen = self.look(), set()
        for k, p in [(k, p) for k, p in self.objs.items() if k != moved] + (
                [(moved, self.objs[moved])] if moved in self.objs else []):
            c = [d for d in dets if (d[2] >= LARGE_MIN_R) == (kind(k) == 'large')
                 and (math.hypot(d[0] - p[0], d[1] - p[1]) < 0.7 or k == moved and k in self.rolled and all(
                     math.hypot(d[0] - q[0], d[1] - q[1]) > 0.7 for o, q in self.objs.items() if o != k))]
            if c:
                d = min(c, key=lambda d: math.hypot(d[0] - p[0], d[1] - p[1]))
                self.objs[k] = np.array(d[:2])
                dets.remove(d)
                seen.add(k)
        self.set_objs()
        return seen

    def find(self, key):
        """Refresh; if key is out of sight, look for it from the look-out points."""
        if key in self.refresh(key):
            return True
        for spot in LOOKOUTS:
            if self.clr.point(spot, 0.6):
                self.log(f'looking for {key} from ({spot[0]:+.1f}, {spot[1]:+.1f})')
                self.go_to(np.array(spot), heading(spot, (0.0, 0.0)))
                if key in self.refresh(key):
                    return True
        return False

    def track(self, key, sec):
        """Follow one object for sec seconds: array of (t, x, y)."""
        t0, last, out = self.now(), self.objs[key].copy(), []
        while self.now() - t0 < sec:
            time.sleep(0.05)
            after = out[-1][0] if out else t0
            for t, dets in [s for s in list(self.scans) if s[0] > after]:
                c = [d for d in dets if (d[2] >= LARGE_MIN_R) == (kind(key) == 'large')
                     and math.hypot(d[0] - last[0], d[1] - last[1]) < (0.4 if out else 1.0)]
                if c:
                    d = min(c, key=lambda d: math.hypot(d[0] - last[0], d[1] - last[1]))
                    last = np.array(d[:2])
                    out.append((t, d[0], d[1]))
        self.objs[key] = last
        self.set_objs()
        return np.array(out)

    def velocity(self, key):
        """From two 1.5 s averages 2 s apart, robot still (single sightings jitter by a few cm)."""
        a = self.track(key, 1.5)
        self.wait(2.0)
        b = self.track(key, 1.5)
        if len(a) < 5 or len(b) < 5:
            self.log(f'lost sight of {key}')
            return np.zeros(2)
        return (b[:, 1:].mean(0) - a[:, 1:].mean(0)) / (b[:, 0].mean() - a[:, 0].mean())

    def gap(self, key, h):
        """Distance along h from the plate to the object's near side."""
        x, y, _ = self.pose()
        return max(0.0, float((self.objs[key] - (x, y)) @ unit(h)) - FACE - RADIUS[kind(key)])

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
    def watch(self, key, timeout):
        """Wait until a pushed ball is in the bay or has stopped."""
        t_end = self.now() + timeout
        while self.now() < t_end:
            v = self.velocity(key)
            if in_bay(self.objs[key], RADIUS[kind(key)]) or np.hypot(*v) < 0.01:
                break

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

    def shoot(self, key, test):
        r = RADIUS[kind(key)]
        plan = self.approach(key, lambda b: shot(b, r, self.clr, (key,)))
        if plan is None:
            return 'fail'
        h, push = plan
        if test:                                    # small object: tap it and see if it rolls
            self.turn_to(h)
            g = self.gap(key, h)
            self.drive(h, [(max(0.0, g - SLOW), 0.1), (min(g, SLOW) + 0.12, TAP)])
            self.back(0.35)
            if np.hypot(*self.velocity(key)) < 0.4 * TAP:
                self.log(f'{key} stayed put: it is the cylinder')
                return 'cylinder'
            self.rolled.add(key)
            self.log(f'{key} rolls: it is the small sphere, rolling to the bay')
            self.watch(key, 90)
        else:
            self.rolled.add(key)
            self.log(f'shot: {key} from ({self.objs[key][0]:+.2f}, {self.objs[key][1]:+.2f}), '
                     f'heading {math.degrees(h):.0f} deg')
            self.turn_to(h)
            self.drive(h, [(self.gap(key, h), 0.1), (push, 0.2)])
            self.watch(key, 30)
            self.back(0.3)
        return 'ok'

    def roll_and_stop(self, key, p, h, test):
        """Tap the ball slowly towards p, drive ahead, park square-on in its path."""
        r = RADIUS[kind(key)]
        b = self.objs[key]
        d = math.dist(b, p)
        v_tap = min(0.04, max(0.01, d / (d / 0.1 + 60.0)))   # slow enough to get ahead of it (Nav2 takes ~60 s)
        self.log(f'rolling {key} from ({b[0]:+.2f}, {b[1]:+.2f}) to ({p[0]:+.2f}, {p[1]:+.2f}) at {v_tap:.3f} m/s')
        if self.approach(key, lambda b: (heading(b, p),)) is None:
            return 'fail'
        b0 = self.objs[key].copy()                  # measured from close by: good to a few cm
        h = heading(b0, p)
        self.turn_to(h)
        g = self.gap(key, h)
        self.drive(h, [(max(0.0, g - SLOW), 0.1), (min(g, SLOW) + 0.12, v_tap)])
        self.back(0.35)
        # It rolls along the robot's heading (tested); a few cm of measured travel only gives its
        # direction to ~20 deg, so take just the speed from it.
        uv = unit(h)
        speed = float(self.velocity(key) @ uv)
        self.log(f'{key} at ({self.objs[key][0]:+.2f}, {self.objs[key][1]:+.2f}) moving {speed:.3f} m/s')
        if speed < max(0.006, 0.4 * v_tap):
            if test:
                self.log(f'{key} stayed put: it is the cylinder')
                return 'cylinder'
            return 'retry'
        self.rolled.add(key)
        bn = b0 + float((self.objs[key] - b0) @ uv) * uv    # where it is, on its line
        here = self.pose()[:2]
        ahead = max(0.3, float((p - bn) @ uv))
        for s in ahead + np.arange(0.0, 1.7, 0.2):      # the first spot along its line the robot reaches first
            spot = catch_spot(bn, bn + s * uv, r, self.clr, (key,))
            if spot is not None and s / speed > math.dist(here, spot[0]) / 0.1 + 30.0:
                break
        else:
            self.log('no room to stop it in time')
            return 'retry'
        self.go_to(*spot, fine=False)               # stops RUN_IN short: further along the ball's line
        self.track(key, 1.0)
        left = float((bn + (s + RUN_IN) * uv - self.objs[key]) @ uv)   # to where it meets the plate
        if left < 0.05:
            self.log(f'too late: {key} has passed')
            return 'retry'
        left -= RUN_IN - self.short
        if self.short and left > self.short + 0.4:  # time to move up to the planned spot
            self.drive(spot[1], [(self.short, 0.1)])
            left -= self.short
        self.wait(left / speed + 4.0)
        self.back(0.3)
        return 'ok'

    def deliver_ball(self, key, test=False):
        """Returns 'in', 'fail' or 'cylinder' (a tested small object that did not roll)."""
        r = RADIUS[kind(key)]
        for _ in range(6):
            if not self.find(key):
                self.log(f'cannot find {key}')
                return 'fail'
            b = self.objs[key]
            if at_bay(b):
                return 'in'
            if shot(b, r, self.clr, (key,)) is not None:
                res = self.shoot(key, test)
            else:
                stop_at = plan_hop(b, r, self.clr, (key,))
                if stop_at is None:
                    self.log(f'no way found for {key} at ({b[0]:+.2f}, {b[1]:+.2f}); others at '
                             + ', '.join(f'{k} ({p[0]:+.2f}, {p[1]:+.2f})' for k, p in self.objs.items() if k != key))
                    return 'fail'
                res = self.roll_and_stop(key, *stop_at, test)
            if res == 'cylinder':
                return res
            test = test and key not in self.rolled
        self.refresh(key)
        return 'in' if at_bay(self.objs[key]) else 'fail'

    def deliver_cylinder(self, key):
        for _ in range(15):
            if not self.find(key):
                self.log(f'cannot find {key}')
                return 'fail'
            c = self.objs[key]
            if in_bay(c, RADIUS['small']):
                return 'in'
            route = cylinder_route(c, self.clr, (key,))
            if route is None:
                self.log(f'no axis route for the cylinder at ({c[0]:+.2f}, {c[1]:+.2f})')
                return 'fail'
            q = next(w for w in route if math.dist(w, c) > 0.05)
            h = round(heading(c, q) / (math.pi / 2)) * (math.pi / 2)     # the legs are along the axes
            u = unit(h)
            length = min(MAX_LEG, float((q - c) @ u))
            self.log(f'cylinder leg: ({c[0]:+.2f}, {c[1]:+.2f}) {length:.2f} m at {math.degrees(h):.0f} deg')
            if self.approach(key, lambda b: (h,)) is not None:
                length = min(MAX_LEG, float((q - self.objs[key]) @ u))
                self.drive(h, [(self.gap(key, h), 0.1), (length, 0.15)])
                self.objs[key] = self.objs[key] + length * u      # it slides with the plate and stops with it
                self.back(0.35)
        self.refresh(key)
        return 'in' if in_bay(self.objs[key], RADIUS['small']) else 'fail'

    def wings(self, out):
        """Swing the wings out flush with the plate (0.86 m face) or fold them back along the sides."""
        m = Float64MultiArray()
        m.data = [0.0, 0.0] if out else [math.pi / 2, -math.pi / 2]
        self.wing_cmd.publish(m)
        self.wait(2.0)

    def guard(self):
        """Sweep the lane in front of the bay with the wings out, then park in the opening as its
        door. A sphere in the bay rolls back out at a few mm/s and never stops by itself: this
        pushes back any that have left, and the 0.86 m face holds them in (7 cm gaps each side
        are too narrow for the small sphere)."""
        self.refresh()
        lane = [p[1] for p in self.objs.values() if abs(p[0]) < 0.55 and p[1] < OPEN[1]]
        y0 = max(-2.0, min([0.3] + [y - 0.8 for y in lane]))     # start behind anything in the lane
        if not self.go_to(np.array((0.0, y0)), math.pi / 2):
            return
        self.wings(True)
        self.drive(math.pi / 2, [(OPEN[1] - 0.15 - FACE - self.pose()[1], 0.2)])   # plate 15 cm short of the walls
        self.wings(False)                                      # 0.48 m through the 1.0 m opening
        self.drive(math.pi / 2, [(1.80 - FACE - self.pose()[1], 0.1)])            # plate at y 1.80
        self.wings(True)
        self.log('parked in the opening as its door')

    # ---- the mission --------------------------------------------------------------
    def run(self):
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
        cyl = None
        for k in smalls:
            others = [o for o in smalls if o != k]
            res = self.deliver_ball(k, test=True)
            if res == 'cylinder':
                cyl = k
                if others:
                    results['small sphere'] = self.deliver_ball(others[0])
                break
            if k in self.rolled:
                results['small sphere'] = res
                cyl = others[0] if others else None
                break
            self.log(f'{k} could not be tested; trying the other small object')
        if cyl is not None:
            results['cylinder'] = self.deliver_cylinder(cyl)
        if 'large' in self.objs:
            results['large sphere'] = self.deliver_ball('large')
        self.guard()
        self.log(f'done in {self.now() - t_start:.0f} s: ' +
                 ', '.join(f'{k} {v}' for k, v in results.items()))


def main(args=None):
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

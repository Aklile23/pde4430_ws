"""The arena, the robot's size and arm poses, the checks for room around an object, and the
colour check on a camera image.

Everything here is plain maths: no ROS node. Positions are in the world frame (bay opening at
(0, 1.6)). robot.py and push_mission.py import what they need from here.
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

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
PLAN_FOOT = [(0.30, 0.30), (0.30, -0.30), (-0.38, -0.30), (-0.38, 0.30)]   # what the planner gets when empty: 0.30 m clear all round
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

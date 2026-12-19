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

This file is the task. Driving, Nav2 goals and the arms are in robot.py; the arena's sizes,
the arm poses and the checks for room are in geometry.py.
"""
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Float64MultiArray

from bayrobot_tasks.geometry import (CAGE, CAGED, CAM_X, CARRY_Y, CYL_IN, DOOR_Y, FACE, FOLDED,
                                     FUNNEL, IN_CAGE, IN_TRAP, LARGE_MIN_R, LET_GO_Y, LIDAR_X,
                                     LOOKOUTS, NEAR, OPEN, RADIUS, RELEASE, RUN_IN, SPHERE_IN,
                                     STAND, SWEEP, TRAP, TRAPPED, at_bay, cage_heading, colour_at,
                                     funnel_room, glide_heading, heading, kind, unit, wrap)
from bayrobot_tasks.robot import Robot


class Mission(Robot):
    """The whole task: find the three objects, deliver them, park in the bay's opening."""
    def __init__(self):
        """Start the robot and what the mission remembers about the objects."""
        super().__init__()
        self.objs = {}                       # key -> np.array([x, y])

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

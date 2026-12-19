"""What the robot can do: know where it is, drive, turn, go somewhere with Nav2, move its arms.

Robot is a ROS node with the publishers, the inputs and the Nav2 clients. It knows nothing
about the task; Mission in push_mission.py builds the task on top of it.
"""
import math
import time
from collections import deque

import numpy as np
from bayrobot_interfaces.msg import DetectedObjects
from geometry_msgs.msg import Point32, Polygon, PoseStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from bayrobot_tasks.geometry import (Clearance, FOOT, PLAN_FOOT, RUN_IN, TRAPPED, fits, glide_heading,
                                     heading, map_to_world, unit, world_to_map, wrap)


class Robot(Node):
    """The robot's inputs and moves: position, driving, Nav2 goals, arms and the carrying outline."""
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

    # ---- arms and carrying --------------------------------------------------------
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
        for p, empty in zip(self.foot_pubs, (FOOT, PLAN_FOOT)):     # local costmap, then the planner's
            p.publish(Polygon(points=[Point32(x=float(x), y=float(y))
                                      for x, y in (outline if on else empty)]))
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

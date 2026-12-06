#!/usr/bin/env python3
"""
spawn_objects.py - add the three coursework objects to the assessment_bay world.

Objects: large_sphere (blue), small_sphere (red), cylinder (green, upright).

Parameters
  layout  'fixed' (default): the same positions every run, see bay_layout.FIXED_LAYOUT
          'random': new positions, kept clear of walls, obstacles, the bay and the start pad
  seed    integer seed for 'random' (-1 = different every run). The seed used is logged,
          so a random layout can be repeated.
  clear_existing  true (default): remove old copies of the objects before spawning.
          The main launch file sets it false on a fresh world, where there is nothing to
          remove (Gazebo would otherwise print harmless "not found" errors).

Re-running this node removes the existing objects first, so it doubles as a reset:
    ros2 launch assessment_bay spawn_objects.launch.py layout:=random seed:=7

It talks to Gazebo through two bridged services:
    /world/assessment_bay/create  (ros_gz_interfaces/srv/SpawnEntity)
    /world/assessment_bay/remove  (ros_gz_interfaces/srv/DeleteEntity)
"""
import math
import random
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Point, Quaternion
from ros_gz_interfaces.msg import Entity, EntityFactory
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity

import bay_layout as L


def object_sdf(name, spec):
    """Return an SDF <model> string for one object, with inertia matching its shape."""
    m, r, rgb, mu = spec["mass"], spec["radius"], spec["rgb"], spec["mu"]
    if spec["shape"] == "sphere":
        geom = f"<sphere><radius>{r}</radius></sphere>"
        ixx = iyy = izz = 0.4 * m * r * r                       # solid sphere: 2/5 m r^2
    else:
        h = spec["length"]
        geom = f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>"
        ixx = iyy = m * (3 * r * r + h * h) / 12.0              # solid cylinder
        izz = 0.5 * m * r * r
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <inertial>
        <mass>{m}</mass>
        <inertia><ixx>{ixx:.6f}</ixx><iyy>{iyy:.6f}</iyy><izz>{izz:.6f}</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="collision">
        <geometry>{geom}</geometry>
        <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry>{geom}</geometry>
        <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>
                  <specular>0.3 0.3 0.3 1</specular></material>
      </visual>
    </link>
    <!-- Ground-truth pose on /model/{name}/pose, used only by bay_checker.py.
         Robot nodes must not subscribe to it (coursework rules). -->
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_model_pose>true</publish_model_pose>
      <publish_link_pose>false</publish_link_pose>
      <publish_nested_model_pose>false</publish_nested_model_pose>
      <use_pose_vector_msg>true</use_pose_vector_msg>
      <update_frequency>10</update_frequency>
    </plugin>
  </model>
</sdf>"""


def position_is_clear(x, y, r, placed):
    """Check a candidate floor position (x, y) for an object of footprint radius r.
    Margins leave room for a 0.5 m robot to get behind the object and push it."""
    robot_gap = 0.35   # around obstacles and the bay
    wall_gap = 0.6     # from the arena walls: a 0.5 m robot must fit behind the object
    # arena walls
    if abs(x) > L.ARENA_INNER - r - wall_gap or abs(y) > L.ARENA_INNER - r - wall_gap:
        return False
    # obstacles
    for _, ox, oy, orad in L.OBSTACLES:
        if math.hypot(x - ox, y - oy) < r + orad + robot_gap:
            return False
    # the bay itself and the approach area in front of its opening
    hw = L.BAY_INNER_W / 2 + L.BAY_WALL_T
    if (abs(x - L.BAY_CX) < hw + r + robot_gap
            and L.BAY_OPEN_Y - 1.0 - r < y < L.BAY_OPEN_Y + L.BAY_INNER_D + L.BAY_WALL_T + r + robot_gap):
        return False
    # the robot start pad
    if math.hypot(x - L.START_X, y - L.START_Y) < 1.0 + r:
        return False
    # the other objects
    for px, py, pr in placed:
        if math.hypot(x - px, y - py) < r + pr + 0.5:
            return False
    return True


class ObjectSpawner(Node):
    def __init__(self):
        super().__init__("object_spawner")
        self.declare_parameter("layout", "fixed")
        self.declare_parameter("seed", -1)
        self.declare_parameter("clear_existing", True)
        world = L.WORLD_NAME
        self.create_cli = self.create_client(SpawnEntity, f"/world/{world}/create")
        self.remove_cli = self.create_client(DeleteEntity, f"/world/{world}/remove")

    def wait_for_gazebo(self, timeout=30.0):
        """Block until both bridged services exist, or give up after timeout seconds."""
        start = time.time()
        for cli in (self.create_cli, self.remove_cli):
            while not cli.wait_for_service(timeout_sec=1.0):
                if time.time() - start > timeout:
                    self.get_logger().error(
                        f"{cli.srv_name} not available after {timeout:.0f} s. Is Gazebo running "
                        "with the assessment_bay world, and is the spawn bridge up?")
                    return False
                self.get_logger().info(f"Waiting for {cli.srv_name} ...")
        return True

    def call(self, cli, req):
        future = cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        return future.result()

    def remove(self, name):
        """Ask Gazebo to remove a model by name. Gazebo accepts the request whether or
        not the model exists, so this is safe to call on a fresh world."""
        req = DeleteEntity.Request()
        req.entity = Entity(name=name, type=Entity.MODEL)
        res = self.call(self.remove_cli, req)
        return res is not None and res.success

    def spawn(self, name, spec, x, y):
        """Spawn one object resting on the floor at (x, y)."""
        z = spec["radius"] if spec["shape"] == "sphere" else spec["length"] / 2
        req = SpawnEntity.Request()
        req.entity_factory = EntityFactory(
            name=name, sdf=object_sdf(name, spec), allow_renaming=False,
            pose=Pose(position=Point(x=float(x), y=float(y), z=z + 0.002),
                      orientation=Quaternion(w=1.0)))
        res = self.call(self.create_cli, req)
        if res is not None and res.success:
            self.get_logger().info(f"Spawned {name:13s} at ({x:+.2f}, {y:+.2f})  "
                                   f"mass {spec['mass']} kg")
            return True
        self.get_logger().error(f"Failed to spawn {name}")
        return False

    def choose_positions(self):
        """Return {name: (x, y)} for the chosen layout."""
        layout = self.get_parameter("layout").value
        if layout == "fixed":
            self.get_logger().info("Layout: fixed")
            return dict(L.FIXED_LAYOUT)
        if layout != "random":
            self.get_logger().warn(f"Unknown layout '{layout}', using fixed")
            return dict(L.FIXED_LAYOUT)

        seed = self.get_parameter("seed").value
        if seed < 0:
            seed = random.randrange(100000)
        rng = random.Random(seed)
        self.get_logger().info(f"Layout: random, seed {seed} (pass seed:={seed} to repeat it)")
        positions, placed = {}, []
        # place the largest object first: it is the hardest to fit
        for name in sorted(L.OBJECTS, key=lambda n: -L.OBJECTS[n]["radius"]):
            r = L.OBJECTS[name]["radius"]
            for _ in range(5000):
                x = rng.uniform(-L.ARENA_INNER, L.ARENA_INNER)
                y = rng.uniform(-L.ARENA_INNER, L.ARENA_INNER)
                if position_is_clear(x, y, r, placed):
                    break
            else:
                self.get_logger().warn(f"No clear spot found for {name}; using its fixed position")
                x, y = L.FIXED_LAYOUT[name]
            positions[name] = (x, y)
            placed.append((x, y, r))
        return positions

    def run(self):
        if not self.wait_for_gazebo():
            return False
        positions = self.choose_positions()
        # Remove old copies first; Gazebo deletes them on its next step, so wait a moment
        # before re-using the names.
        if (self.get_parameter("clear_existing").value
                and any([self.remove(name) for name in positions])):
            self.get_logger().info("Cleared any previous objects")
            time.sleep(1.0)
        ok = True
        for name, (x, y) in positions.items():
            ok &= self.spawn(name, L.OBJECTS[name], x, y)
        if ok:
            self.get_logger().info("All three objects spawned.")
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = ObjectSpawner()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

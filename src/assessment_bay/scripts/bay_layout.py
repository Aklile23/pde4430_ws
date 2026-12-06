"""
bay_layout.py - single source of truth for the assessment_bay geometry.

Used by:
  tools/gen_world.py      to write worlds/assessment_bay.sdf
  scripts/spawn_objects.py to place the three objects clear of obstacles
  scripts/bay_checker.py   to decide whether an object is inside the bay

All values are in metres, in the Gazebo world frame (origin at the arena centre,
+x east, +y north). If you change anything here, regenerate the world:
    python3 tools/gen_world.py worlds/assessment_bay.sdf
"""

WORLD_NAME = "assessment_bay"

# Arena: 8 m x 8 m outer walls, 0.1 m thick, so the free interior is +/-3.95 m.
ARENA_SIZE = 8.0
ARENA_WALL_T = 0.1
ARENA_WALL_H = 2.0
ARENA_INNER = ARENA_SIZE / 2 - ARENA_WALL_T / 2   # 3.95

# Loading bay: three walls (west, east, back) with one opening facing south (-y).
BAY_CX = 0.0          # x of the bay centre line
BAY_OPEN_Y = 1.6      # y of the opening (the open side of the U)
BAY_INNER_W = 1.0     # clear width between the side walls = width of the opening
BAY_INNER_D = 1.2     # clear depth from the opening to the back wall
BAY_WALL_T = 0.1
BAY_WALL_H = 0.5

# Coloured strip on the floor across the opening (visual only, no collision).
STRIP_DEPTH = 0.1                          # centred on BAY_OPEN_Y
STRIP_INNER_Y = BAY_OPEN_Y + STRIP_DEPTH / 2   # an object is "in" once fully past this line
STRIP_RGB = "1.0 0.8 0.0"                  # yellow

# Robot start pad: a 0.5 m x 0.5 m square, the maximum footprint at spawn.
START_X, START_Y, START_YAW = 0.0, -2.6, 1.5708   # facing north, towards the bay
START_PAD = 0.5

# Static cylindrical obstacles: (name, x, y, radius). Height 1.0 m.
OBSTACLES = [
    ("obstacle_1", -1.5,  1.2, 0.15),
    ("obstacle_2",  1.0, -1.5, 0.25),
    ("obstacle_3",  1.8,  1.0, 0.10),
    ("obstacle_4", -1.2, -0.8, 0.175),
    ("obstacle_5", -2.6,  0.6, 0.20),   # moved out of the approach to the bay opening
    ("obstacle_6", -2.8, -2.5, 0.125),
    ("obstacle_7",  2.5, -2.0, 0.225),
    ("obstacle_8", -0.5, -3.2, 0.15),
    ("obstacle_9",  3.0,  1.5, 0.175),
]
OBSTACLE_H = 1.0

# The three objects to deliver. 'radius' is the footprint radius on the floor.
OBJECTS = {
    "large_sphere": dict(shape="sphere",   radius=0.30, mass=1.0, rgb="0.1 0.3 0.9", mu=0.8),
    "small_sphere": dict(shape="sphere",   radius=0.10, mass=0.3, rgb="0.9 0.1 0.1", mu=0.8),
    "cylinder":     dict(shape="cylinder", radius=0.10, length=0.40, mass=0.5,
                         rgb="0.1 0.7 0.2", mu=0.5),
}

# Default ("fixed") layout, so every run and every marking session starts the same.
FIXED_LAYOUT = {
    "large_sphere": (2.2, 0.0),
    "small_sphere": (-2.2, -1.5),
    "cylinder":     (-2.5, 2.5),
}


def bay_walls():
    """Return the three bay walls as (name, cx, cy, size_x, size_y)."""
    hw, t = BAY_INNER_W / 2, BAY_WALL_T
    back_y = BAY_OPEN_Y + BAY_INNER_D
    side_len = BAY_INNER_D + t
    return [
        ("bay_wall_west", BAY_CX - hw - t / 2, BAY_OPEN_Y + side_len / 2, t, side_len),
        ("bay_wall_east", BAY_CX + hw + t / 2, BAY_OPEN_Y + side_len / 2, t, side_len),
        ("bay_wall_back", BAY_CX, back_y + t / 2, BAY_INNER_W + 2 * t, t),
    ]


def object_in_bay(x, y, footprint_r):
    """True if a round footprint of radius footprint_r centred at (x, y) is wholly
    inside the bay: between the side walls, in front of the back wall, and fully
    past the inner edge of the floor strip."""
    hw = BAY_INNER_W / 2
    return (abs(x - BAY_CX) <= hw - footprint_r + 1e-3
            and y - footprint_r >= STRIP_INNER_Y - 1e-3
            and y + footprint_r <= BAY_OPEN_Y + BAY_INNER_D + 1e-3)

"""Planning checks for push_mission on the saved map (no ROS needed)."""
import math
import os

import numpy as np

from bayrobot_tasks.push_mission import (Clearance, cylinder_route, in_bay, map_to_world, plan_hop,
                                         shot, world_to_map)

MAPS = os.path.join(os.path.dirname(__file__), '..', '..', 'bayrobot_navigation', 'maps')
START = (0.0, -2.47, 1.5708)


def saved_map():
    with open(os.path.join(MAPS, 'assessment_bay.pgm'), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    return Clearance(np.flipud(img > 250), 0.05, (-1.547, -3.996), START)   # pgm row 0 is the top


CLR = saved_map()


def test_frames_round_trip():
    p = np.array([[1.0, 2.0], [-3.0, 0.5]])
    assert np.allclose(map_to_world(world_to_map(p, START), START), p)
    assert np.allclose(map_to_world((0.0, 0.0), START), [[0.0, -2.47]])


def test_map_lines_up_with_the_world():
    assert CLR((0.0, -1.0))[0] > 0.5                  # open floor
    assert CLR((-1.5, 1.2))[0] < 0.1                  # obstacle_1 pillar
    assert CLR((0.55, 2.2))[0] < 0.1                  # bay east wall


def test_in_bay():
    assert in_bay((0.0, 2.4), 0.3) and in_bay((0.0, 1.85), 0.1)
    assert not in_bay((0.0, 1.7), 0.1) and not in_bay((0.45, 2.2), 0.1)


def test_straight_shot_from_in_front():
    h, push = shot(np.array([0.0, -0.4]), 0.3, CLR, ())
    assert abs(h - math.pi / 2) < 1e-6 and abs(push - 1.25) < 1e-6
    assert shot(np.array([3.0, 1.0]), 0.3, CLR, ()) is None       # too far to the side


def test_ball_with_no_shot_gets_a_stop():
    p, h = plan_hop(np.array([3.0, 0.5]), 0.3, CLR, ())
    if shot(p, 0.3, CLR, ()) is None:                 # two stops: the second has the shot
        p, h = plan_hop(p, 0.3, CLR, ())
    assert shot(p, 0.3, CLR, ()) is not None


def test_cylinder_goes_along_the_axes_into_the_bay():
    route = cylinder_route(np.array([1.6, -0.6]), CLR, ())
    pts = [np.array([1.6, -0.6])] + route
    for a, b in zip(pts, pts[1:]):
        assert min(abs(a - b)) < 1e-6                 # every leg along x or y
    assert in_bay(route[-1], 0.1)


def test_ball_left_beside_a_pillar_can_still_move():
    assert plan_hop(np.array([-0.89, -1.10]), 0.3, CLR, ()) is not None   # 3 cm from obstacle_4

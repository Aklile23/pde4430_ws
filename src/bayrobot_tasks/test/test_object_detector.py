import math

import numpy as np

from bayrobot_tasks.object_detector import clusters, fit_object, wall_mask


def circle_scan(centre, r, origin, step):
    """Points a LiDAR at origin sees on the near side of a circle."""
    cx, cy = np.subtract(centre, origin)
    d = math.hypot(cx, cy)
    pts = []
    for a in np.arange(-math.pi, math.pi, step):
        u = np.array([math.cos(a), math.sin(a)])
        b = u @ (cx, cy)
        disc = b * b - (d * d - r * r)
        if disc >= 0 and b > 0:
            pts.append(np.asarray(origin) + (b - math.sqrt(disc)) * u)
    return np.array(pts)


def test_fit_large_and_small():
    step = math.radians(1)
    for centre, r in [((2.0, 1.0), 0.26), ((1.5, -0.5), 0.1), ((3.5, 0.0), 0.1)]:
        pts = circle_scan(centre, r, (0.0, 0.0), step)
        (x, y), r_fit = fit_object(pts, np.zeros(2), step)
        assert math.hypot(x - centre[0], y - centre[1]) < 0.05
        assert abs(r_fit - r) < 0.05


def test_clusters_split_and_join_seam():
    xy = np.array([[1.0, 0.0], [1.0, 0.05], [3.0, 0.0], [3.0, 0.05], [1.0, -0.05]])
    assert clusters(xy, 0.15) == [[4, 0, 1], [2, 3]]


def test_wall_mask_grows_walls():
    grid = np.zeros((7, 7), dtype=np.int16)
    grid[3, 3] = 100
    m = wall_mask(grid, 1)
    assert m[3, 4] and m[2, 3] and not m[3, 5] and not m[0, 0]

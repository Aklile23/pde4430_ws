#!/usr/bin/env python3
"""Draw a top view of the assessment_bay world to docs/layout.png.

    python3 tools/draw_layout.py docs/layout.png
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrow, Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import bay_layout as L  # noqa: E402


def rgb(s):
    return tuple(float(v) for v in s.split())


out = sys.argv[1] if len(sys.argv) > 1 else "docs/layout.png"
fig, ax = plt.subplots(figsize=(7.5, 7.5), dpi=150)
h, t = L.ARENA_SIZE / 2, L.ARENA_WALL_T
for x, y, sx, sy in [(0, h, 2 * h, t), (0, -h, 2 * h, t), (h, 0, t, 2 * h), (-h, 0, t, 2 * h)]:
    ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, fc="#888888"))
for _, x, y, sx, sy in L.bay_walls():
    ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy, fc="#555566", zorder=3))
ax.add_patch(Rectangle((L.BAY_CX - L.BAY_INNER_W / 2, L.BAY_OPEN_Y - L.STRIP_DEPTH / 2),
                       L.BAY_INNER_W, L.STRIP_DEPTH, fc=rgb(L.STRIP_RGB), zorder=2))
ax.annotate("loading bay", (L.BAY_CX, L.BAY_OPEN_Y + L.BAY_INNER_D / 2), ha="center",
            va="center", fontsize=9)
ax.annotate(f"opening {L.BAY_INNER_W:g} m (yellow strip)", (L.BAY_CX + 0.75, L.BAY_OPEN_Y - 0.05),
            fontsize=8, va="center")
for _, x, y, r in L.OBSTACLES:
    ax.add_patch(Circle((x, y), r, fc="#aaaaaa", ec="#666666", zorder=2))
for name, (x, y) in L.FIXED_LAYOUT.items():
    spec = L.OBJECTS[name]
    ax.add_patch(Circle((x, y), spec["radius"], fc=rgb(spec["rgb"]), ec="black", zorder=4))
    ax.annotate(name.replace("_", " "), (x, y - spec["radius"] - 0.22), ha="center", fontsize=8)
p = L.START_PAD
ax.add_patch(Rectangle((L.START_X - p / 2, L.START_Y - p / 2), p, p, fc=(0.55, 0.7, 0.95), zorder=2))
ax.add_patch(FancyArrow(L.START_X, L.START_Y, 0, 0.45, width=0.03, color="#2659bf", zorder=3))
ax.annotate(f"start pad {p:g} x {p:g} m\n({L.START_X:g}, {L.START_Y:g}), facing +y",
            (L.START_X + 0.4, L.START_Y - 0.1), fontsize=8)
ax.set_xlim(-4.3, 4.3); ax.set_ylim(-4.3, 4.3); ax.set_aspect("equal")
ax.set_xticks(range(-4, 5)); ax.set_yticks(range(-4, 5)); ax.grid(alpha=0.3)
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title("assessment_bay world, top view (fixed layout)")
fig.tight_layout(); fig.savefig(out)
print(f"wrote {out}")

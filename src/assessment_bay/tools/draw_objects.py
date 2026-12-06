#!/usr/bin/env python3
"""Draw the three objects to scale, with dimensions, to docs/objects.png.

    python3 tools/draw_objects.py docs/objects.png

Left: side view (what a pusher or gripper meets). Right: top view against the
0.5 m spawn footprint and the 1.0 m bay opening.
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import bay_layout as L  # noqa: E402


def rgb(s):
    return tuple(float(v) for v in s.split())


def hdim(ax, x0, x1, y, text, off=0.035):
    """Horizontal dimension line with arrows and a label above it."""
    ax.annotate("", (x0, y), (x1, y), arrowprops=dict(arrowstyle="<->", lw=0.9, color="#333"))
    ax.text((x0 + x1) / 2, y + off, text, ha="center", va="bottom", fontsize=8.5)


def vdim(ax, x, y0, y1, text, off=0.03, side="left"):
    """Vertical dimension line with arrows and a label beside it."""
    ax.annotate("", (x, y0), (x, y1), arrowprops=dict(arrowstyle="<->", lw=0.9, color="#333"))
    ha = "right" if side == "left" else "left"
    ax.text(x - off if side == "left" else x + off, (y0 + y1) / 2, text,
            ha=ha, va="center", fontsize=8.5)


big, small, cyl = L.OBJECTS["large_sphere"], L.OBJECTS["small_sphere"], L.OBJECTS["cylinder"]
fig, (ax, at) = plt.subplots(1, 2, figsize=(12.5, 4.8), dpi=150,
                             gridspec_kw=dict(width_ratios=[1.45, 1]))

# ---------- side view ----------
ax.axhline(0, color="#777", lw=1.5)
ax.fill_between([-0.2, 2.6], -0.04, 0, color="#ddd")
xs = {"large_sphere": 0.42, "small_sphere": 1.20, "cylinder": 2.05}

r = big["radius"]; x = xs["large_sphere"]
ax.add_patch(Circle((x, r), r, fc=rgb(big["rgb"]), ec="black", alpha=0.9))
hdim(ax, x - r, x + r, 2 * r + 0.06, f"⌀ {2 * r:.2f} m")
vdim(ax, x - r - 0.06, 0, 2 * r, f"{2 * r:.2f} m")

r = small["radius"]; x = xs["small_sphere"]
ax.add_patch(Circle((x, r), r, fc=rgb(small["rgb"]), ec="black", alpha=0.9))
hdim(ax, x - r, x + r, 2 * r + 0.06, f"⌀ {2 * r:.2f} m")
vdim(ax, x - r - 0.06, 0, 2 * r, f"{2 * r:.2f} m")

r, h = cyl["radius"], cyl["length"]; x = xs["cylinder"]
ax.add_patch(Rectangle((x - r, 0), 2 * r, h, fc=rgb(cyl["rgb"]), ec="black", alpha=0.9))
hdim(ax, x - r, x + r, h + 0.06, f"⌀ {2 * r:.2f} m")
vdim(ax, x + r + 0.06, 0, h, f"{h:.2f} m", side="right")

# centres of mass (white +), labelled outside the shapes
for name in xs:
    spec = L.OBJECTS[name]
    zc = spec["radius"] if spec["shape"] == "sphere" else spec["length"] / 2
    ax.plot(xs[name], zc, marker="+", ms=9, mew=1.6, color="white")
r = big["radius"]
ax.text(xs["large_sphere"] + r + 0.03, r, "CoM 0.30 m", fontsize=7.5, va="center")
r = small["radius"]
ax.text(xs["small_sphere"] + r + 0.03, r, "CoM 0.10 m", fontsize=7.5, va="center")
# the cylinder's tipping height
r, zc = cyl["radius"], cyl["length"] / 2
ax.plot([xs["cylinder"] - 0.30, xs["cylinder"]], [zc, zc], ls="--", lw=1, color="#c0392b")
ax.text(xs["cylinder"] - r - 0.02, zc + 0.012, "CoM 0.20 m", fontsize=7.5,
        color="#c0392b", ha="right", va="bottom")
ax.text(xs["cylinder"], -0.19, "push below 0.20 m\nor it may tip", ha="center", va="top",
        fontsize=7.5, color="#c0392b")

# labels
for name, spec in L.OBJECTS.items():
    ax.text(xs[name], -0.07, f"{name}\n{spec['mass']} kg, μ {spec['mu']}",
            ha="center", va="top", fontsize=8.5)
# robot height reference: 0.5 m
ax.plot([2.48, 2.48], [0, 0.5], color="#2659bf", lw=2)
ax.text(2.51, 0.5, "0.5 m\n(reference)", fontsize=7.5, color="#2659bf", va="top")

ax.set_xlim(-0.2, 2.75); ax.set_ylim(-0.3, 0.8); ax.set_aspect("equal")
ax.set_yticks([0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]); ax.set_xticks([])
ax.set_ylabel("height above floor (m)"); ax.grid(axis="y", alpha=0.25)
ax.set_title("Side view, to scale", fontsize=11)
for s in ("top", "right", "bottom"):
    ax.spines[s].set_visible(False)

# ---------- top view ----------
p = L.START_PAD; w = L.BAY_INNER_W
# bay opening as two wall stubs with the strip between
at.add_patch(Rectangle((-w / 2, 0.95), w, L.STRIP_DEPTH, fc=rgb(L.STRIP_RGB)))
for sx in (-w / 2 - L.BAY_WALL_T, w / 2):
    at.add_patch(Rectangle((sx, 0.95), L.BAY_WALL_T, 0.35, fc="#555566"))
hdim(at, -w / 2, w / 2, 1.33, f"bay opening {w:.1f} m")
# spawn footprint with the large sphere in front of it
at.add_patch(Rectangle((-p / 2, -0.25), p, p, fc=(0.55, 0.7, 0.95), ec="#2659bf", lw=1.2))
at.text(0, 0, "robot footprint\nat spawn", ha="center", va="center", fontsize=8)
hdim(at, -p / 2, p / 2, -0.38, f"{p:.1f} m", off=-0.075)
r = big["radius"]
at.add_patch(Circle((0, 0.25 + r), r, fc=rgb(big["rgb"]), ec="black", alpha=0.85))
at.text(0, 0.25 + r, "large sphere\n0.60 m", ha="center", va="center", fontsize=8, color="white")
at.text(0.36, 0.55, "0.60 m sphere,\n0.5 m robot:\nit won't fit\nbetween jaws\nat spawn width", fontsize=7.5, color="#c0392b", va="center")
r = small["radius"]
at.add_patch(Circle((0.62, -0.05), r, fc=rgb(small["rgb"]), ec="black"))
at.text(0.62, -0.19, "small sphere", ha="center", va="top", fontsize=7.5)
r = cyl["radius"]
at.add_patch(Circle((-0.62, -0.05), r, fc=rgb(cyl["rgb"]), ec="black"))
at.text(-0.62, -0.19, "cylinder", ha="center", va="top", fontsize=7.5)
at.set_xlim(-0.85, 0.85); at.set_ylim(-0.5, 1.45); at.set_aspect("equal")
at.axis("off"); at.set_title("Top view, to scale", fontsize=11)

fig.suptitle("assessment_bay objects: dimensions", fontsize=12.5, y=0.98)
fig.tight_layout()
out = sys.argv[1] if len(sys.argv) > 1 else "docs/objects.png"
fig.savefig(out)
print(f"wrote {out}")

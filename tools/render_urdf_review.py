"""Stage 4 review renders: URDF visual meshes placed by FK (link poses from results/stage4/consistency_metrics.json),
coloured per link, with each link's COM (from cad/exports/urdf_links.json); and the primitive collision model
overlaid on the visual mesh. Writes results/stage4/review_*.png."""
import json
import struct
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calculations.params import load  # noqa: E402

MESH = ROOT / "ros2_ws/src/rover_description/meshes"
OUT = ROOT / "results/stage4"
COLORS = {"base_link": "#e0b030", "mast_link": "#9aa4ad", "pan_link": "#5b8bd6", "head_link": "#3d3d44",
          "left_front_wheel": "#202020", "left_rear_wheel": "#202020", "right_front_wheel": "#202020", "right_rear_wheel": "#202020"}


def tris(name):
    data = (MESH / f"{name}.stl").read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    return np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n, offset=84)["v"].reshape(n, 3, 3).astype(float)


def setup(ax, elev, azim, title):
    ax.view_init(elev=elev, azim=azim)
    ax.set_box_aspect((0.72, 0.54, 1.05))
    ax.set_xlim(-0.36, 0.36); ax.set_ylim(-0.27, 0.27); ax.set_zlim(0, 1.05)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
    ax.set_title(title, fontsize=10)


def box_faces(c, s):
    x0, x1 = c[0] - s[0] / 2, c[0] + s[0] / 2
    y0, y1 = c[1] - s[1] / 2, c[1] + s[1] / 2
    z0, z1 = c[2] - s[2] / 2, c[2] + s[2] / 2
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    idx = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4]]
    return [v[i] for i in idx]


def cyl_faces(c, r, h, axis, n=24):
    a = np.linspace(0, 2 * np.pi, n + 1)
    faces = []
    for i in range(n):
        q = []
        for ang in (a[i], a[i + 1]):
            for s in (-h / 2, h / 2):
                if axis == "y":
                    q.append([c[0] + r * np.cos(ang), c[1] + s, c[2] + r * np.sin(ang)])
                else:
                    q.append([c[0] + r * np.cos(ang), c[1] + r * np.sin(ang), c[2] + s])
        faces.append(np.array([q[0], q[1], q[3], q[2]]))
    return faces


def main():
    p = load()
    met = json.loads((OUT / "consistency_metrics.json").read_text())
    links = json.loads((ROOT / "cad/exports/urdf_links.json").read_text())["links"]
    poses = {k: np.array(v) for k, v in met["link_poses"].items()}
    meshes = {k: tris(k) + poses[k] for k in poses}

    fig = plt.figure(figsize=(15, 5.2))
    for i, (elev, azim, title) in enumerate(((22, -55, "isometric"), (0, -90, "side (x-z), from the right"),
                                             (0, 0, "front (y-z)"))):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        for name, t in meshes.items():
            ax.add_collection3d(Poly3DCollection(t, facecolor=COLORS[name], edgecolor="none", alpha=0.55))
        for name, l in links.items():
            c = poses[name] + np.array(l["com"])
            ax.scatter(*c, color="red", s=18, depthshade=False)
        setup(ax, elev, azim, title)
    fig.suptitle("Stage 4 URDF: CAD visual meshes placed by forward kinematics (red = link COM from CAD)", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "review_meshes.png", dpi=110)

    # collision primitives vs visual mesh
    g, s = p["geometry"], p["sensors"]
    bl = poses["base_link"]
    fig = plt.figure(figsize=(10, 5.2))
    for i, (elev, azim, title) in enumerate(((22, -55, "visual mesh (grey) vs collision primitives (blue)"),
                                             (90, -90, "top view"))):
        ax = fig.add_subplot(1, 2, i + 1, projection="3d")
        for name, t in meshes.items():
            ax.add_collection3d(Poly3DCollection(t, facecolor="#bbbbbb", edgecolor="none", alpha=0.35))
        col = box_faces(bl, (g["chassis_length"], g["chassis_width"], g["chassis_height"]))
        for w in ("left_front_wheel", "left_rear_wheel", "right_front_wheel", "right_rear_wheel"):
            col += cyl_faces(poses[w], g["wheel_diameter"] / 2, g["wheel_width"], "y")
        mast = poses["mast_link"] + np.array([0, 0, g["mast_height_above_deck"] / 2])
        col += cyl_faces(mast, s["mast_radius"], g["mast_height_above_deck"], "z")
        col += box_faces(poses["head_link"], s["head_size"])
        ax.add_collection3d(Poly3DCollection(col, facecolor="#3070d0", edgecolor="#1a3f80", linewidth=0.2, alpha=0.35))
        setup(ax, elev, azim, title)
    fig.tight_layout()
    fig.savefig(OUT / "review_collision.png", dpi=110)
    print("wrote", OUT / "review_meshes.png", OUT / "review_collision.png")


if __name__ == "__main__":
    main()

"""List every collision primitive's z-extent (and x-extent) in the base_footprint frame (fixed joints only, zero joint angles)."""
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

xacro = sys.argv[1] if len(sys.argv) > 1 else None
root = ET.fromstring(subprocess.run(["xacro", xacro, "use_sim:=true"], capture_output=True, text=True, check=True).stdout)


def tf(origin):
    xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
    r, p, y = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = xyz
    return T


parent = {j.find("child").get("link"): (j.find("parent").get("link"), tf(j.find("origin"))) for j in root.findall("joint")}


def world(link):
    T = np.eye(4)
    while link in parent:
        p, Tj = parent[link]
        T = Tj @ T
        link = p
    return T


for link in root.findall("link"):
    for c in link.findall("collision"):
        T = world(link.get("name")) @ tf(c.find("origin"))
        g = c.find("geometry")[0]
        if g.tag == "box":
            s = np.array([float(v) for v in g.get("size").split()]) / 2
            corners = np.array([[sx, sy, sz, 1] for sx in (-s[0], s[0]) for sy in (-s[1], s[1]) for sz in (-s[2], s[2])])
        elif g.tag == "cylinder":
            r, h = float(g.get("radius")), float(g.get("length")) / 2
            corners = np.array([[r * np.cos(a), r * np.sin(a), z, 1] for a in np.linspace(0, 2 * np.pi, 36) for z in (-h, h)])
        elif g.tag == "sphere":
            r = float(g.get("radius"))
            corners = np.array([[r * np.cos(a), 0, r * np.sin(a), 1] for a in np.linspace(0, 2 * np.pi, 36)])
        else:
            continue
        w = (T @ corners.T).T
        print(f"{link.get('name'):22s} {c.get('name') or '':18s} {g.tag:8s} z {w[:, 2].min():+.3f}..{w[:, 2].max():+.3f}  x {w[:, 0].min():+.3f}..{w[:, 0].max():+.3f}")

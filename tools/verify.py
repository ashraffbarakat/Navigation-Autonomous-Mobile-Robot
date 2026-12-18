"""Check the expanded model, world, saved map and actual recordings."""

import csv
import hashlib
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import yaml

root = Path("src/edges_description")
robot = ET.fromstring(
    subprocess.check_output(["xacro", root / "urdf/edges_mobile_robot.xacro"])
)
links = {v.attrib["name"]: v for v in robot.findall("link")}
children = [v.attrib["link"] for v in robot.findall("joint/child")]
assert len(set(children)) == len(children) == len(links) - 1
assert set(links) - set(children) == {"base_footprint"}
for name, link in links.items():
    if name == "base_footprint":
        continue
    g = link.find("collision/geometry")[0]
    v = link.find("visual/geometry")[0]
    assert (g.tag, g.attrib) == (v.tag, v.attrib)
    m = float(link.find("inertial/mass").get("value"))
    inertia = link.find("inertial/inertia")
    if g.tag == "box":
        a, b, c = map(float, g.get("size").split())
        expected = [m * (u * u + v * v) / 12 for u, v in [(b, c), (a, c), (a, b)]]
    else:
        r = float(g.get("radius"))
        if g.tag == "sphere":
            expected = [0.4 * m * r * r] * 3
        else:
            h = float(g.get("length"))
            expected = [m * (3 * r * r + h * h) / 12] * 2 + [m * r * r / 2]
    actual = [float(inertia.get(k)) for k in ["ixx", "iyy", "izz"]]
    assert all(math.isclose(x, y, rel_tol=5e-5) for x, y in zip(actual, expected))
    print(name, g.attrib, actual)
world = ET.parse(root / "worlds/obstacle_world.sdf")
walls = [
    m
    for m in world.findall("world/model")
    if "wall" in m.get("name") or m.get("name").startswith("outer")
]
assert len(walls) == 11 and all(m.find("link/collision") is not None for m in walls)
maps = Path("src/edges_bringup/maps")
metadata = yaml.safe_load((maps / "maze_map.yaml").read_text())
data = (maps / metadata["image"]).read_bytes()
magic, dims, level, raw = data.split(b"\n", 3)
assert magic == b"P5" and len(raw) == math.prod(map(int, dims.split()))
print("Map", dims, metadata, "pixels", set(raw))
for filename in ["path.csv", "mission.csv"]:
    with open(filename) as f:
        rows = [list(map(float, r)) for r in list(csv.reader(f))[1:]]
    assert all(
        len(r) == 7
        and all(map(math.isfinite, r))
        and abs(r[0] - rows[0][0] - r[1]) < 1e-5
        for r in rows
    )
    assert all(b[0] > a[0] for a, b in zip(rows, rows[1:]))
    length = sum(math.dist(a[2:4], b[2:4]) for a, b in zip(rows, rows[1:]))
    print(
        filename,
        len(rows),
        "samples",
        rows[-1][1],
        "seconds",
        length,
        "metres",
        hashlib.sha256(Path(filename).read_bytes()).hexdigest(),
    )

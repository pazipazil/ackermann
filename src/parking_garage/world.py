"""Generate the two underground decks. Coordinates in metres, B1 at z=0."""

import xml.etree.ElementTree as ET
from math import atan, cos, hypot, sin
from pathlib import Path


def add(parent, tag, text=None, **attrs):
    el = ET.SubElement(parent, tag, **attrs)
    if text is not None:
        el.text = text
    return el


def vec(*v):
    return " ".join(f"{x:.7g}" for x in v)


sdf = ET.Element("sdf", version="1.6")
world = add(sdf, "world", name="garage")
scene = add(world, "scene")
add(scene, "ambient", "0.72 0.74 0.78 1")
add(scene, "shadows", "false")
add(add(world, "include"), "uri", "model://sun")
add(add(add(world, "gui"), "camera", name="overview"), "pose", "-12 -24 19 0 0.52 0.72")
plugin = add(world, "plugin", name="garage_state", filename="libgazebo_ros_state.so")
add(plugin, "update_rate", "20")
add(add(plugin, "ros"), "namespace", "/garage")
gray = "0.36 0.39 0.42"
white = "0.88 0.90 0.91"
amber = "1 0.63 0.08"
orange = "0.95 0.22 0.04"
black = "0.06 0.08 0.10"


def model(name):
    m = add(world, "model", name=name)
    add(m, "static", "true")
    return add(m, "link", name="body")


def box(link, name, pos, size, color, pitch=0, solid=True, tire=False):
    for tag in ["visual", "collision"] if solid else ["visual"]:
        item = add(link, tag, name=name)
        add(item, "pose", vec(*pos, 1.570796 if tire else 0, pitch, 0))
        geom = add(item, "geometry")
        if tire:
            wheel = add(geom, "cylinder")
            add(wheel, "radius", "0.30")
            add(wheel, "length", "0.22")
        else:
            add(add(geom, "box"), "size", vec(*size))
        if tag == "visual":
            mat = add(item, "material")
            for key in ["ambient", "diffuse"]:
                add(mat, key, color + " 1")


# B1 slab cut out exactly above the ramp. B2 continues under the ramp.
for floor, z in [("B1", 0), ("B2", -2.7)]:
    deck = model(floor + "_deck")
    spans = (
        [(-9, 36, -12, 12)]
        if z
        else [(-9, 5, -12, 12), (23, 36, -12, 12), (5, 23, -12, -2.6), (5, 23, 2.6, 12)]
    )
    for i, (a, b, c, d) in enumerate(spans):
        box(
            deck,
            "slab" + str(i),
            ((a + b) / 2, (c + d) / 2, z - 0.1),
            (b - a, d - c, 0.2),
            gray,
        )
    for side in (-1, 1):
        box(
            deck, "wall" + str(side), (13.5, side * 12, z + 1.25), (45, 0.2, 2.5), white
        )
        box(
            deck,
            "end" + str(side),
            (13.5 + 22.5 * side, 0, z + 1.25),
            (0.2, 24, 2.5),
            white,
        )
        for j, x in enumerate([-6, 2, 10, 18, 26, 34]):
            p = model(f"{floor}_column_{side}_{j}")
            box(p, "concrete", (x, side * 4.7, z + 1.25), (0.6, 0.6, 2.5), white)
            box(
                p,
                "band",
                (x, side * 4.7, z + 0.75),
                (0.61, 0.61, 0.55),
                amber if not z else "0.05 0.54 0.74",
                solid=False,
            )
        for j in range(16):
            box(
                deck,
                f"line_{side}_{j}",
                (-7.5 + j * 2.8, side * 9, z + 0.003),
                (0.08, 5, 0.005),
                white,
                solid=False,
            )
        for j in (
            [0, 2, 3, 6, 9, 11, 13]
            if (side > 0) == bool(z)
            else [1, 4, 5, 7, 10, 12, 14]
        ):
            x, y = -6.1 + 2.8 * j, side * 9
            car = model(f"{floor}_parked_{side}_{j}")
            color = ["0.66 0.1 0.09", "0.12 0.28 0.55", white, "0.15 0.36 0.33"][j % 4]
            box(car, "body", (x, y, z + 0.61), (1.86, 4.35, 0.76), color)
            box(
                car,
                "glass",
                (x, y + 0.12, z + 1.22),
                (1.66, 2.62, 0.56),
                "0.09 0.16 0.22",
            )
            box(car, "roof", (x, y + 0.12, z + 1.53), (1.68, 2.66, 0.09), color)
            for a in (-1, 1):
                for b in (-1, 1):
                    box(
                        car,
                        f"tire{a}_{b}",
                        (x + 0.86 * a, y + 1.39 * b, z + 0.31),
                        (),
                        black,
                        tire=True,
                    )
                    box(
                        car,
                        f"lamp{a}_{b}",
                        (x + 0.6 * a, y + 2.18 * b, z + 0.67),
                        (0.39, 0.03, 0.16),
                        white if b > 0 else orange,
                        solid=False,
                    )
    for i, (x, y) in enumerate(
        [(-4, -2), (2.8, 2.4), (14, -4), (21, 3.9), (28, -2.2), (32, 2.6)]
    ):
        box(deck, "barrier" + str(i), (x, y, z + 0.42), (0.85, 1.1, 0.84), orange)
ramp = model("B1_to_B2")
angle = atan(2.7 / 18)


def slope(name, y, h, width, thick, color, solid=True):
    box(
        ramp,
        name,
        (14 + h * sin(angle), y, -1.35 + h * cos(angle)),
        (hypot(18, 2.7), width, thick),
        color,
        angle,
        solid,
    )


slope("road", 0, -0.09, 5.2, 0.18, gray)
for side in (-1, 1):
    slope("rail" + str(side), 2.48 * side, 0.45, 0.20, 0.90, amber)
    slope("edge" + str(side), 2.13 * side, 0.004, 0.10, 0.006, white, False)
    box(ramp, "guard" + str(side), (14, 2.67 * side, 0.48), (18, 0.14, 0.96), amber)
    # Enclose the unusable space below the ramp.
    box(ramp, "side" + str(side), (14, 2.57 * side, -1.45), (18, 0.06, 2.50), gray)
box(ramp, "back", (5, 0, -1.45), (0.18, 5.2, 2.5), gray)
ET.ElementTree(sdf).write(Path(__file__).with_name("garage.world"))

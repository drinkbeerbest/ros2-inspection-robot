"""Fixtures anchored to the same metric footprints as the occupancy grid."""

import math

from PIL import Image, ImageDraw, ImageFilter

from lab_mesh import Mesh, rotate


def floor_tiles(folder, obstacles):
    """Bake tile joints and soft contact shadows into one 12 × 9 m floor."""
    floor = Image.new("RGB", (1024, 1024), "#c8d2d3")
    pen = ImageDraw.Draw(floor)

    def bounds(x, y, w, d):
        return tuple(
            round(c * 1024)
            for c in (
                (x + 6 - w / 2) / 12,
                (8 - y - d / 2) / 9,
                (x + 6 + w / 2) / 12,
                (8 - y + d / 2) / 9,
            )
        )

    for x, y, w, d, col in [
        (-2.175, 6.7, 7.65, 2.6, "#a2c7be"),
        (3.825, 6.7, 4.35, 2.6, "#9eb6c2"),
        (2.55, 1, 6.9, 4, "#afb8c1"),
        (-3.45, 1, 5.1, 4, "#dacdaf"),
    ]:
        pen.rectangle(bounds(x, y, w, d), col)
    for n in range(21):
        x = round(n * 1024 / 20)
        pen.line((x, 0, x, 1023), "#94a8ac")
    for n in range(16):
        y = round(n * 1024 / 15)
        pen.line((0, y, 1023, y), "#94a8ac")
    for y in (3.19, 5.21):
        pen.rectangle(bounds(0, y, 11.68, 0.041), "#fff3c4")
    for y in (0.99, 2.10):
        pen.rectangle(bounds(2.75, y, 2.25, 0.05), "#f0bb32")
    shadow = Image.new("L", floor.size, 0)
    brush = ImageDraw.Draw(shadow)
    for item in obstacles:
        brush.rectangle(bounds(item.x, item.y, item.width + 0.055, item.depth + 0.055), 128)
    floor.paste((25, 42, 56), mask=shadow.filter(ImageFilter.GaussianBlur(6)))
    floor.save(folder / "lab_floor.png")
    mesh = Mesh("lab_floor.png")
    mesh.panel((0, 3.5, 0.002), 12, 9, (0, 0, 1024, 1024), "+z")
    mesh.write(folder, "tiles")


def wall(m, item, detail):
    w, d = item.width, item.depth
    m.box((0, 0, 1.175), (w, d, 2.35), "wall")
    m.box((0, 0, 0.448), (w + 0.005, d + 0.005, 0.896), "mist")
    m.box((0, 0, 0.897), (w + 0.009, d + 0.009, 0.038), "teal")
    m.box((0, 0, 0.064), (w + 0.013, d + 0.013, 0.126), "slate")
    m.box((0, 0, 2.34), (w + 0.014, d + 0.014, 0.04), "navy")
    if detail and w > 1.4:
        for s in (-1, 1):
            for k in range(int(w / 2.6)):
                x = 1.3 + 2.6 * k - w / 2
                m.box((x, s * (d / 2 + 0.04), 2.216), (1.02, 0.08, 0.077), "trim")
                m.box((x, s * (d / 2 + 0.082), 2.208), (0.96, 0.01, 0.039), "white")


def door(m, x, y, key, sign):
    local = Mesh()
    local.box((0, -0.081, 1.04), (1.06, 0.021, 2.08), "blue")
    for a in (-0.55, 0.55):
        local.box((a, -0.09, 1.078), (0.054, 0.052, 2.156), "slate")
    local.box((0, -0.09, 2.122), (1.143, 0.053, 0.068), "slate")
    local.box((0, -0.1, 1.494), (0.487, 0.019, 0.46), "steel")
    local.box((0, -0.112, 1.494), (0.433, 0.009, 0.403), "glass")
    local.box((0, -0.122, 1.506), (0.42, 0.01, 0.015), "mist")
    local.box((0.395, -0.112, 0.995), (0.046, 0.06, 0.216), "steel")
    local.box((0.366, -0.152, 1.039), (0.124, 0.025, 0.029), "pearl")
    local.panel((0, -0.096, 1.9), 0.58, 0.219, key)
    m.join(local, (x, y, 0), 0 if sign < 0 else math.pi)


def rack(m, detailed):
    m.box((0, 0, 0.925), (0.77, 0.67, 1.85), "slate")
    m.box((0, -0.339, 0.918), (0.712, 0.016, 1.761), "black")
    m.panel((0, -0.349, 0.92), 0.63, 1.6, "rack")
    m.panel((0, 0, 1.851), 0.545, 0.241, "grill", "+z")
    if detailed:
        m.box((0.341, -0.365, 0.965), (0.019, 0.049, 0.35), "steel")
        for y in (-0.198, 0.198):
            m.panel((0, y, 1.851), 0.556, 0.12, "grill", "+z")
        for j in range(3):
            m.box((-0.338 + j * 0.044, -0.351, 1.761), (0.023, 0.008, 0.023), "green")
        for i in range(4):
            m.box((0, -0.351, 0.29 + 0.382 * i), (0.641, 0.009, 0.012), "steel")
        for j in range(4):
            m.cyl((-0.33 + 0.011 * j, -0.359, 1.264), 0.005, 0.44, "blue" if j % 2 else "aqua", 6)


def cabinet(m, detailed):
    m.box((0, 0, 0.885), (0.91, 0.6, 1.77), "pearl")
    m.box((0, 0.301, 0.89), (0.86, 0.009, 1.66), "white")
    m.box((0, 0.303, 1.219), (0.86, 0.012, 0.014), "slate")
    m.box((0, 0.304, 1.673), (0.84, 0.014, 0.058), "teal")
    m.panel((0, 0.307, 1.489), 0.784, 0.29, "meters", "+y")
    m.panel((0, 0.307, 1.129), 0.235, 0.152, "danger", "+y")
    m.panel((0, 0.307, 0.205), 0.65, 0.111, "grill", "+y")
    if detailed:
        m.box((-0.377, 0.326, 0.985), (0.033, 0.06, 0.26), "slate")
        for i, color in enumerate(["green", "red", "yellow"]):
            x = (i - 1) * 0.249
            m.cyl((x, 0.316, 1.286), 0.035, 0.014, "black", 12, 1)
            m.cyl((x, 0.329, 1.286), 0.025, 0.017, color, 12, 1)
        for z in (0.39, 1.43):
            m.box((0.421, 0.317, z), (0.026, 0.031, 0.117), "steel")


def env_monitor(m, detailed):
    m.box((0, 0, 0.74), (0.23, 0.72, 1.48), "teal")
    m.box((-0.119, 0, 0.757), (0.01, 0.688, 1.41), "white")
    m.panel((-0.126, 0, 1.244), 0.619, 0.304, "env", "-x")
    m.panel((-0.126, 0, 0.216), 0.49, 0.076, "grill", "-x")
    if detailed:
        m.cyl((-0.037, 0.23, 1.541), 0.022, 0.131, "slate", 12)
        for i, c in enumerate(["green", "yellow", "red"]):
            m.cyl((-0.128, -0.089 + 0.089 * i, 1.046), 0.014, 0.01, c, 10, 0)


def bench(m, kind, w, d, detail):
    top = 0.84 if kind == "repair_island" else 0.92
    for s in (-1, 1):
        for t in (-1, 1):
            m.box((s * (w / 2 - 0.07), t * (d / 2 - 0.07), top / 2), (0.08, 0.08, top), "slate")
    m.box((0, 0, top), (w, d, 0.08), "wood")
    if kind == "electronics_bench":
        for x, display in [(-0.632, "scope"), (0.645, "supply")]:
            m.box((x, 0.086, 1.117), (0.5, 0.32, 0.309), "pearl")
            m.panel((x - 0.048, -0.075, 1.13), 0.338, 0.195, display)
            if detail:
                for i in range(3):
                    m.cyl((x + 0.177, -0.092, 1.04 + 0.073 * i), 0.024, 0.044, "slate", 10, 1)
        m.box((0, -0.046, 0.966), (0.59, 0.56, 0.012), "teal")
        m.panel((0, -0.145, 0.974), 0.31, 0.127, "board", "+z")
        if detail:
            m.box((0, 0.211, 1.137), (0.055, 0.068, 0.35), "slate")
            m.box((0, 0.228, 1.34), (0.579, 0.056, 0.348), "black")
            m.panel((0, 0.198, 1.34), 0.544, 0.289, "scope")
            m.box((0.917, -0.242, 0.989), (0.139, 0.24, 0.055), "orange")
            m.panel((0.917, -0.199, 1.018), 0.115, 0.07, "supply", "+z")
            m.cyl((0.917, -0.29, 1.025), 0.035, 0.023, "rubber", 12)
    elif kind == "repair_bench":
        m.box((0, -0.354, 1.277), (w * 0.93, 0.095, 0.626), "steel")
        for i in range(7):
            x = -0.914 + i * 0.285
            m.box((x, -0.283, 1.286), (0.043, 0.045, 0.277), "pearl")
            m.box((x, -0.283, 1.147), (0.071, 0.054, 0.158), "orange")
            if detail:
                m.box((x, -0.283, 1.439), (0.151, 0.053, 0.057), "slate")
        m.box((0.71, 0.171, 1.08), (0.34, 0.302, 0.24), "navy")
    else:
        m.box((0.154, 0, 0.933), (0.62, 0.418, 0.106), "orange")
        if detail:
            for i in range(5):
                m.cyl((i * 0.09, 0, 1.009), 0.025, 0.265, "slate", 10, 1)


def furniture(m, kind, box, detail):
    w, d, h = box.width, box.depth, box.height
    if kind == "stool":
        for r, height, z, c in [
            (0.23, 0.06, 0.03, "slate"),
            (0.055, 0.44, 0.27, "steel"),
            (0.25, 0.10, 0.53, "teal"),
        ]:
            m.cyl((0, 0, z), r, height, c, 20 if detail else 10)
    elif kind == "shelf":
        for x in (-0.83, 0.83):
            m.box((x, 0, h / 2), (0.063, d, h), "slate")
        for z in (0.282, 0.689, 1.09, 1.486):
            m.box((0, 0, z), (w, d, 0.056), "steel")
            for i, c in enumerate(["teal", "orange", "navy"]):
                m.box(((i - 1) * 0.493, 0, z + 0.139), (0.428, 0.55, 0.219), c)
                if detail:
                    m.box(((i - 1) * 0.493, 0.276, z + 0.151), (0.18, 0.012, 0.059), "pearl")
    elif kind == "cabinet":
        m.box((0, 0, h / 2), (w, d, h), "orange" if "repair" in box.name else "pearl")
        side = -1 if box.name == "lab_supply_cabinet" else 1
        for j in range(4):
            z = h * (0.19 + j * 0.22)
            m.box((0, side * d / 2, z), (0.88 * w, 0.023, 0.155 * h), "slate")
            if detail:
                m.box((0, side * (d / 2 + 0.023), z), (0.43 * w, 0.04, 0.022), "steel")
    else:
        bench(m, kind, w, d, detail)


def station_trim(m, station):
    # Keep the black/white texture, optical centre and quiet zone untouched.
    yaw = station.yaw - math.pi / 2
    local = Mesh()
    local.box((0, 0.003, 0.69), (0.631, 0.002, 0.631), "navy")
    local.panel((0, 0.001, 0.327), 0.397, 0.096, station.asset)
    dx, dy = rotate(0, station.distance, yaw)
    m.join(local, (station.x + dx, station.y + dy, 0), yaw)
    mark = Mesh()
    for s in (-1, 1):
        for t in (-1, 1):
            mark.box((s * 0.208, t * 0.276, 0.006), (0.149, 0.023, 0.003), "teal")
            mark.box((s * 0.276, t * 0.208, 0.006), (0.023, 0.149, 0.003), "teal")
    mark.face([(-0.119, 0.187, 0.008), (0.119, 0.187, 0.008), (0, 0.273, 0.008)], "teal")
    m.join(mark, (station.x, station.y, 0), yaw)


def interior(folder, structure, furnishings, stations, detail):
    mesh = Mesh()
    for box in structure:
        local = Mesh()
        if box.name.startswith("network_rack"):
            rack(local, detail)
        elif box.name.startswith("power_cabinet"):
            cabinet(local, detail)
        elif box.name == "environment_station":
            env_monitor(local, detail)
        elif box.name in ("network_workbench", "power_storage"):
            local.box((0, 0, box.height / 2), (box.width, box.depth, box.height), "slate")
            local.box(
                (0, 0, box.height - 0.014), (box.width + 0.012, box.depth + 0.012, 0.054), "wood"
            )
            local.panel((box.width / 2 + 0.001, 0, 0.57), 0.817, 0.177, "grill", "+x")
        else:
            wall(local, box, detail)
        mesh.join(local, (box.x, box.y, 0))
    for kind, box in furnishings:
        local = Mesh()
        furniture(local, kind, box, detail)
        mesh.join(local, (box.x, box.y, 0))
    for s in (-1, 1):
        door(mesh, -4.4, 5.4, "lab", s)
        door(mesh, 2.75, 3, "repair", s)
    for station in stations:
        station_trim(mesh, station)
    for x, y, side, key in [
        (2.26, 5.319, "-y", "net"),
        (-1.14, 3.081, "+y", "power"),
        (-3.294, 5.319, "-y", "lab"),
        (1.664, 3.081, "+y", "repair"),
    ]:
        mesh.panel((x, y, 1.656), 0.857, 0.352, key, side)
    mesh.panel((-5.921, 4.20, 1.998), 0.79, 0.302, "exit", "+x")
    mesh.panel((-5.921, 1.997, 1.473), 0.612, 0.684, "rules", "+x")
    mesh.box((-3.082, 1.279, 0.004), (2.202, 0.57, 0.002), "mint")
    if detail:
        # Wall equipment above the scan plane. No extra collision bodies.
        mesh.box((5.83, 6.42, 1.856), (0.184, 1.126, 0.367), "white")
        mesh.panel((5.736, 6.42, 1.792), 0.977, 0.115, "grill", "-x")
        mesh.box((-0.233, 5.261, 0.978), (0.687, 0.118, 0.881), "red")
        mesh.panel((-0.233, 5.199, 1.133), 0.576, 0.239, "fire")
        mesh.box((-0.233, 5.198, 0.824), (0.505, 0.012, 0.266), "glass")
        for x in (-0.373, -0.093):
            mesh.cyl((x, 5.18, 0.807), 0.059, 0.201, "red", 16)
        for x in (2.9, 4.45, -3.4, -1.8):
            y = 5.4 if x > 0 else 3
            mesh.box((x, y, 1.149), (0.021, 0.17, 2.298), "slate")
            mesh.panel((x, y - 0.087, 1.21), 0.02, 0.33, "stripe")
        for i in range(5):
            mesh.box(
                (-5.32, 0.239 + i * 0.232, 1.151),
                (0.353, 0.19, 0.167),
                "blue" if i % 2 else "orange",
            )
    mesh.write(folder, "fixtures" if detail else "fixtures_lite")

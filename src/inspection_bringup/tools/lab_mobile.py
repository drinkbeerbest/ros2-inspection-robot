"""Metric robot shell, technician and trolley meshes, separate from physics."""

import math
from xml.etree import ElementTree as ET

from lab_mesh import Mesh


def robot():
    m = Mesh()
    # Preserve the circular envelope. The separate LED cylinder is exposed at z=.124.
    m.lathe((0, 0, 0), [(0.024, 0.184), (0.032, 0.210), (0.057, 0.216)], "black", 40)
    m.lathe(
        (0, 0, 0), [(0.043, 0.212), (0.05, 0.226), (0.072, 0.226), (0.078, 0.215)], "rubber", 40
    )
    m.lathe((0, 0, 0), [(0.075, 0.212), (0.09, 0.22), (0.115, 0.22), (0.118, 0.216)], "white", 40)
    m.lathe((0, 0, 0), [(0.13, 0.219), (0.15, 0.219), (0.168, 0.204), (0.175, 0.18)], "pearl", 40)
    m.cyl((0, 0, 0.176), 0.177, 0.005, "white", 40)
    for angle in (math.pi, math.pi / 3, -math.pi / 3):
        wheel = Mesh()
        wheel.cyl((0.166, 0, 0.038), 0.038, 0.041, "rubber", 16, 0)
        wheel.cyl((0.188, 0, 0.038), 0.021, 0.004, "steel", 12, 0)
        for i in range(8):
            t = i * math.pi / 4
            wheel.cyl(
                (0.188, 0.03 * math.cos(t), 0.038 + 0.03 * math.sin(t)), 0.008, 0.014, "slate", 8, 0
            )
        m.join(wheel, yaw=angle)
    for i in range(8):
        vent = Mesh()
        vent.box((0.217, 0, 0.096), (0.006, 0.066, 0.025), "black")
        vent.panel((0.2205, 0, 0.096), 0.06, 0.018, "battery" if i == 0 else "grill", "+x")
        m.join(vent, yaw=i * math.pi / 4)
    # The lidar's scan plane is z=.15+.06. Keep the wraparound band unobstructed.
    for z, r, h, c in [
        (0.185, 0.091, 0.015, "steel"),
        (0.211, 0.074, 0.041, "rubber"),
        (0.234, 0.082, 0.009, "teal"),
        (0.243, 0.081, 0.011, "pearl"),
    ]:
        m.cyl((0, 0, z), r, h, c, 32)
    m.box((-0.012, 0, 0.446), (0.084, 0.085, 0.398), "slate")
    m.box((0.032, 0, 0.446), (0.008, 0.066, 0.366), "pearl")
    m.box((0.037, 0, 0.446), (0.003, 0.012, 0.336), "teal")
    for s in (-1, 1):
        m.box((-0.013, s * 0.044, 0.445), (0.061, 0.007, 0.359), "steel")
        m.box((-0.013, s * 0.048, 0.445), (0.026, 0.003, 0.338), "black")
        for z in (0.285, 0.606):
            m.cyl((-0.014, s * 0.05, z), 0.006, 0.005, "pearl", 8, 1)
    m.box((-0.055, 0, 0.387), (0.014, 0.079, 0.138), "navy")
    m.panel((-0.0625, 0, 0.415), 0.076, 0.033, "robot", "-x")
    m.panel((-0.0625, 0, 0.368), 0.061, 0.016, "battery", "-x")
    m.box((0.015, 0, 0.635), (0.132, 0.11, 0.031), "black")
    # Both front lens and bezel terminate behind the optical origin x=.13.
    m.box((0.04, 0, 0.69), (0.127, 0.166, 0.092), "white")
    m.box((0.105, 0, 0.69), (0.011, 0.156, 0.076), "black")
    for x, r, h, c in [
        (0.112, 0.034, 0.01, "steel"),
        (0.119, 0.029, 0.009, "rubber"),
        (0.124, 0.023, 0.005, "blue"),
        (0.127, 0.017, 0.003, "black"),
    ]:
        m.cyl((x, 0, 0.69), r, h, c, 24, 0)
    m.cyl((0.129, 0.007, 0.698), 0.004, 0.001, "mist", 10, 0)
    for s in (-1, 1):
        m.cyl((0.112, 0.059 * s, 0.69), 0.008, 0.004, "aqua", 12, 0)
        m.panel((0.041, 0.0835 * s, 0.69), 0.084, 0.024, "grill", "+y" if s == 1 else "-y")
    m.box((0.04, 0, 0.737), (0.112, 0.15, 0.004), "teal")
    m.panel((0.04, 0, 0.7395), 0.085, 0.037, "robot", "+z")
    m.cyl((-0.126, 0, 0.181), 0.033, 0.008, "yellow", 20)
    m.cyl((-0.126, 0, 0.192), 0.022, 0.016, "red", 20)
    m.cyl((-0.072, 0.088, 0.183), 0.012, 0.01, "black")
    return m


def trolley(detailed):
    m = Mesh()
    for x in (-0.49, 0.49):
        for y in (-0.225, 0.225):
            m.cyl((x, y, 0.077), 0.077, 0.062, "rubber", 16, 1)
            m.cyl((x, y, 0.077), 0.043, 0.065, "steel", 12, 1)
            m.box((x, y, 0.136), (0.062, 0.07, 0.09), "slate")
            m.box((x, y, 0.347), (0.037, 0.037, 0.375), "steel")
    for z in (0.18, 0.54):
        m.box((0, 0, z), (1.32, 0.58, 0.065), "orange")
        m.box((0, 0, z + 0.038), (1.28, 0.55, 0.019), "slate")
        for s in (-1, 1):
            m.panel((0, s * 0.291, z), 1.29, 0.052, "stripe", "-y" if s < 0 else "+y")
    for y in (-0.227, 0.227):
        m.cyl((0.575, y, 0.54), 0.025, 0.723, "steel")
    m.cyl((0.575, 0, 0.894), 0.034, 0.50, "rubber", 16, 1)
    m.box((-0.151, 0, 0.694), (0.754, 0.414, 0.212), "orange")
    m.box((-0.151, 0, 0.789), (0.77, 0.426, 0.048), "black")
    m.box((-0.151, 0, 0.818), (0.72, 0.402, 0.016), "orange")
    for s in (-1, 1):
        m.panel((-0.15, s * 0.208, 0.681), 0.34, 0.14, "cart", "-y" if s < 0 else "+y")
        for x in (-0.445, 0.136):
            m.box((x, s * 0.215, 0.761), (0.045, 0.015, 0.092), "pearl")
    for x in (-0.24, -0.06):
        m.box((x, 0, 0.845), (0.02, 0.036, 0.056), "black")
    m.box((-0.15, 0, 0.871), (0.2, 0.036, 0.022), "black")
    if detailed:
        for i in range(4):
            m.box((-0.35 + i * 0.23, 0, 0.316), (0.21, 0.39, 0.172), "navy" if i % 2 else "teal")
        for i in range(3):
            m.cyl((0.36, -0.12 + i * 0.12, 0.62), 0.025, 0.19, "steel", 12, 0)
            m.cyl((0.32, -0.12 + i * 0.12, 0.62), 0.042, 0.114, "orange", 12, 0)
    return m


def technician(detailed):
    # Faces +Y, matching the direction in lab_blockers.yaml. Limbs pivot at hips/shoulders.
    m = Mesh()
    n = 16 if detailed else 10
    m.lathe(
        (0, 0, 0),
        [(0.785, 0.148), (0.93, 0.157), (1.22, 0.197), (1.32, 0.168), (1.36, 0.11)],
        "blue",
        n,
    )
    m.lathe((0, 0, 0), [(0.899, 0.166), (1.25, 0.203), (1.302, 0.177)], "orange", n)
    for z, r in [(0.982, 0.181), (1.05, 0.189)]:
        m.cyl((0, 0, z), r, 0.027, "white", n)
    m.cyl((0, 0, 1.363), 0.075, 0.09, "wood", n)
    m.lathe((0, 0, 0), [(1.39, 0.068), (1.445, 0.11), (1.57, 0.12), (1.63, 0.074)], "wood", n)
    m.cyl((0, 0.021, 1.56), 0.145, 0.019, "yellow", n)
    m.lathe((0, 0, 0), [(1.56, 0.132), (1.62, 0.118), (1.68, 0.044)], "yellow", n)
    m.box((0, 0.105, 1.505), (0.184, 0.035, 0.044), "navy")
    pieces = {"technician": m}
    for s, label in [(-1, "left"), (1, "right")]:
        m.box((s * 0.085, 0.168, 1.188), (0.038, 0.022, 0.18), "pearl")
        arm = Mesh()
        arm.lathe(
            (0, 0, 0),
            [(-0.50, 0.042), (-0.24, 0.055), (-0.075, 0.071), (0, 0.06), (0.042, 0.03)],
            "blue",
            n,
        )
        arm.cyl((0, 0, -0.41), 0.05, 0.035, "mist", n)
        arm.cyl((0, 0, -0.523), 0.041, 0.091, "black", n)
        leg = Mesh()
        leg.lathe(
            (0, 0, 0), [(-0.734, 0.065), (-0.42, 0.073), (-0.06, 0.091), (0.047, 0.078)], "navy", n
        )
        leg.box((0, 0.037, -0.781), (0.145, 0.24, 0.115), "rubber")
        leg.cyl((0, 0, -0.624), 0.073, 0.035, "steel", n)
        for part, mesh, pos in [
            ("arm", arm, (s * 0.219, 0, 1.25)),
            ("leg", leg, (s * 0.097, 0, 0.844)),
        ]:
            if detailed:
                pieces[part + "_" + label] = (mesh, pos)
            else:
                m.join(mesh, pos)
    return pieces


def obstacle(folder, detailed, person):
    name = "corridor_crossing" if person else "network_cart"
    suffix = "" if detailed else "_lite"
    tree = ET.Element("sdf", version="1.6")
    model = ET.SubElement(tree, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="pedestrian" if person else "cart")
    col = ET.SubElement(link, "collision", name="occupied_space")
    ET.SubElement(col, "pose").text = "0 0 0.78 0 0 0" if person else "0 0 0.28 0 0 0"
    shape = ET.SubElement(ET.SubElement(col, "geometry"), "cylinder" if person else "box")
    if person:
        ET.SubElement(shape, "radius").text = "0.23"
        ET.SubElement(shape, "length").text = "1.50"
    else:
        ET.SubElement(shape, "size").text = "1.32 0.58 0.34"
    parts = technician(detailed) if person else {"trolley": trolley(detailed)}
    for key, part in parts.items():
        mesh, pos = part if isinstance(part, tuple) else (part, (0, 0, 0))
        mesh.write(folder, key + suffix)
        visual = ET.SubElement(link, "visual", name=key)
        ET.SubElement(visual, "pose").text = " ".join(map(str, pos)) + " 0 0 0"
        geom = ET.SubElement(visual, "geometry")
        ET.SubElement(ET.SubElement(geom, "mesh"), "uri").text = (
            f"model://lab_assets/{key}{suffix}.dae"
        )
    if detailed and person:
        plugin = ET.SubElement(model, "plugin", name="stride", filename="libinspection_visuals.so")
        ET.SubElement(plugin, "walking").text = "true"
    ET.indent(tree)
    ET.ElementTree(tree).write(
        folder.parent / f"{name}{suffix}.sdf", encoding="utf-8", xml_declaration=True
    )

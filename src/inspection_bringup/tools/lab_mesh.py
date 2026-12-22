"""Small indexed COLLADA writer. All parts in one batch share a single atlas."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

from PIL import Image, ImageDraw, ImageFont

PALETTE = dict(
    white="ecf2f5",
    pearl="d5e0e5",
    steel="8499a6",
    slate="475765",
    black="17222e",
    rubber="0c131a",
    blue="21547a",
    glass="548197",
    teal="008f94",
    aqua="27d9cf",
    orange="ef8429",
    red="d33938",
    yellow="ffcd4b",
    green="74ed93",
    wood="cead80",
    wall="edece6",
    trim="869ea9",
    navy="18334b",
    mist="b4c9cc",
    mint="b5dbd3",
)
REGIONS = {key: (i * 48 + 20, 20, 2, 2) for i, key in enumerate(PALETTE)}
COLOR = {key: "#" + value for key, value in PALETTE.items()}


def atlas(output):
    """Generate original equipment graphics at build time, never on the robot."""
    img = Image.new("RGB", (1024, 1024), COLOR["navy"])
    draw = ImageDraw.Draw(img)
    for i, color in enumerate(COLOR.values()):
        draw.rectangle((48 * i, 0, 48 * i + 47, 47), color)

    def section(key, x, y, w, h, color="navy"):
        REGIONS[key] = (x + 1, y + 1, w - 2, h - 2)
        draw.rectangle((x, y, x + w - 1, y + h - 1), COLOR[color])

    def text(x, y, value, size, color="white"):
        font = ImageFont.truetype("NotoSansCJK-Bold.ttc", size, index=2)
        draw.text((x, y), value, font=font, anchor="mm", fill=COLOR[color])

    for i, (key, title, sub) in enumerate(
        [
            ("net", "网络机房", "101   /   SERVER ROOM"),
            ("power", "配电间", "102   /   POWER ROOM"),
            ("lab", "电子实验室", "103   /   ELECTRONICS"),
            ("repair", "设备维修间", "104   /   WORKSHOP"),
            ("exit", "安全出口   →", "EXIT"),
            ("cart", "设备维修中", "MAINTENANCE"),
            ("robot", "巡检机器人", "INSPECT    /    01"),
            ("fire", "消火栓", "FIRE    119"),
        ]
    ):
        x, y = i % 4 * 256, 52 + 108 * (i // 4)
        section(
            key,
            x,
            y,
            252,
            104,
            ["blue", "navy", "teal", "slate", "teal", "orange", "navy", "red"][i],
        )
        draw.rectangle((x + 4, y + 7, x + 10, y + 95), COLOR["yellow" if i in (1, 3) else "aqua"])
        text(x + 132, y + 36, title, 34)
        text(x + 132, y + 79, sub, 16)

    section("rack", 0, 272, 320, 592, "black")
    for row in range(13):
        y = 280 + 44 * row
        draw.rounded_rectangle((9, y, 310, y + 40), 3, COLOR["slate"])
        for j in range(8):
            x = 18 + j * 29
            draw.rectangle((x, y + 5, x + 25, y + 35), COLOR["rubber"])
            for k in range(3):
                draw.line((x + 4, y + 10 + 5 * k, x + 20, y + 10 + 5 * k), COLOR["slate"], 2)
            draw.rectangle((x + 3, y + 27, x + 20, y + 31), COLOR["steel"])
        for k in range(3):
            x = 261 + 15 * k
            draw.ellipse((x, y + 7, x + 7, y + 14), COLOR["green" if (row + k) % 4 else "yellow"])
        draw.rectangle((258, y + 23, 300, y + 32), COLOR["pearl"])
    section("meters", 328, 272, 512, 184, "pearl")
    for j, unit in enumerate(("V", "A", "Hz")):
        x = 419 + j * 165
        draw.rounded_rectangle((x - 72, 287, x + 72, 422), 8, COLOR["black"])
        draw.rectangle((x - 63, 296, x + 63, 410), COLOR["white"])
        for n in range(21):
            t = math.radians(210 + n * 6)

            def pt(r):
                return (x + math.cos(t) * r, 383 + math.sin(t) * r)

            draw.line([pt(60), pt(49 if n % 5 == 0 else 55)], COLOR["black"], 2)
        draw.line([(x, 383), pt(54)], COLOR["red"], 3)
        text(x, 397, unit, 20, "black")
    section("env", 328, 464, 384, 188, "black")
    text(521, 494, "环境监测    /    ENV-S01", 24, "pearl")
    text(521, 552, "23.6°C    48%", 46, "aqua")
    text(521, 612, "CO₂    486 ppm    •    正常", 23, "green")
    section("scope", 328, 660, 384, 200, "black")
    for i in range(16):
        draw.line((335 + i * 24, 666, 335 + i * 24, 845), COLOR["slate"])
    for i in range(8):
        draw.line((334, 671 + i * 24, 706, 671 + i * 24), COLOR["slate"])
    for j, c in enumerate(("yellow", "aqua")):
        draw.line(
            [(x, 737 + 52 * j + 30 * math.sin(x * 0.052 + j)) for x in range(335, 705)], COLOR[c], 3
        )
    text(525, 685, "CH 1    2.00 V     500 µs", 16)
    section("danger", 720, 464, 300, 192, "yellow")
    draw.polygon(
        [(878, 473), (821, 553), (864, 553), (849, 605), (921, 524), (877, 524)], COLOR["black"]
    )
    text(868, 626, "当心触电", 31, "black")
    section("supply", 720, 664, 300, 104, "black")
    text(870, 712, "12.00 V", 51, "green")
    section("stripe", 720, 776, 300, 84, "yellow")
    for x in range(722, 970, 50):
        draw.polygon([(x, 857), (x + 25, 857), (x + 54, 779), (x + 29, 779)], COLOR["black"])
    section("rules", 848, 272, 172, 184, "white")
    text(934, 298, "安全操作规程", 21, "navy")
    for i, content in enumerate(["穿戴防护用品", "作业前先断电", "验电确认安全", "严禁带电检修"]):
        text(934, 333 + 30 * i, str(i + 1) + "  " + content, 17, "slate")
    for i, name in enumerate(["NET-R01", "PWR-C01", "LAB-E01", "ENV-S01"]):
        x = 256 * i
        section(name, x, 872, 252, 68)
        text(x + 126, 903, name, 32)
    section("battery", 0, 948, 256, 72, "black")
    for x in range(15, 218, 40):
        draw.rectangle((x, 960, x + 29, 1007), COLOR["aqua" if x < 205 else "slate"])
    section("grill", 264, 948, 484, 72, "slate")
    for x in range(269, 736, 12):
        draw.rectangle((x, 955, x + 6, 1011), COLOR["black"])
    section("board", 756, 948, 264, 72, "teal")
    for x in range(765, 995, 34):
        draw.rectangle((x, 965, x + 22, 1004), COLOR["black"])
        for j in range(4):
            draw.line((x + 3 + j * 5, 959, x + 3 + j * 5, 967), COLOR["white"], 2)
    img.save(output / "lab_atlas.png")


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def axis(k, value):
    return tuple(value if i == k else 0 for i in range(3))


def rotate(x, y, angle):
    return (x * math.cos(angle) - y * math.sin(angle), x * math.sin(angle) + y * math.cos(angle))


class Mesh:
    """Metres, right-handed Z-up. Faces wind counter-clockwise from outside."""

    def __init__(self, texture="lab_atlas.png"):
        self.texture = texture
        self.points, self.normals, self.uv = {}, {}, {}
        self.indices = []

    def face(self, vertices, region):
        a, b, c = vertices[:3]
        u, v = [tuple(t - s for t, s in zip(p, a)) for p in (b, c)]
        normal = tuple(u[i] * v[j] - u[j] * v[i] for i, j in [(1, 2), (2, 0), (0, 1)])
        length = math.hypot(*normal)
        normal = tuple(round(n / length, 6) for n in normal)
        x, y, w, h = REGIONS[region] if isinstance(region, str) else region
        uv = [(x, y + h), (x + w, y + h), (x + w, y), (x, y)]
        data = []
        for i, vertex in enumerate(vertices):
            coord = tuple(round(k, 5) for k in vertex)
            s, t = uv[i % 4]
            data.append(
                (
                    self.points.setdefault(coord, len(self.points)),
                    self.normals.setdefault(normal, len(self.normals)),
                    self.uv.setdefault((s / 1024, 1 - t / 1024), len(self.uv)),
                )
            )
        for i in range(1, len(vertices) - 1):
            self.indices.extend((*data[0], *data[i], *data[i + 1]))

    def panel(self, center, width, height, region, side="-y"):
        # Local right/up determine the reading direction of each sign.
        right, up = {
            "-y": (1, 3),
            "+y": (-1, 3),
            "-x": (-2, 3),
            "+x": (2, 3),
            "+z": (1, 2),
            "-z": (1, -2),
        }[side]

        def offset(direction, distance):
            return axis(abs(direction) - 1, distance * (1 if direction > 0 else -1))

        self.face(
            [
                add(center, add(offset(right, s * width / 2), offset(up, t * height / 2)))
                for s, t in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
            ],
            region,
        )

    def box(self, center, size, color):
        for k, label in enumerate("xyz"):
            width, height = [d for i, d in enumerate(size) if k != i]
            for side, sign in [("+", 1), ("-", -1)]:
                self.panel(
                    add(center, axis(k, sign * size[k] / 2)), width, height, color, side + label
                )

    def lathe(self, center, profile, color, sides=16, along=2):
        """Revolve a list of (height, radius) stations, including chamfers."""

        def ring(z, r):
            points = []
            for i in range(sides):
                x, y = rotate(r, 0, math.tau * i / sides)
                coords = [(z, x, y), (y, z, x), (x, y, z)][along]
                points.append(add(center, coords))
            return points

        rings = [ring(z, r) for z, r in profile]
        self.face(rings[0][::-1], color)
        self.face(rings[-1], color)
        for bottom, top in zip(rings, rings[1:]):
            for i in range(sides):
                self.face([bottom[i - 1], bottom[i], top[i], top[i - 1]], color)

    def cyl(self, center, radius, length, color, sides=16, along=2):
        self.lathe(center, [(-length / 2, radius), (length / 2, radius)], color, sides, along)

    def join(self, other, pos=(0, 0, 0), yaw=0):
        for data, target, stride in [
            (other.points, self.points, 0),
            (other.normals, self.normals, 1),
            (other.uv, self.uv, 2),
        ]:
            remap = []
            for point in data:
                if stride != 2:
                    point = (*rotate(*point[:2], yaw), point[2])
                    if stride == 0:
                        point = add(pos, point)
                    point = tuple(round(c, 6) for c in point)
                remap.append(target.setdefault(point, len(target)))
            if stride == 0:
                idx = list(other.indices)
            for i in range(stride, len(idx), 3):
                idx[i] = remap[idx[i]]
        self.indices.extend(idx)

    def write(self, folder, name):
        root = ET.fromstring(f"""<COLLADA version="1.4.1">
 <asset><created>2026-01-01T00:00:00Z</created><modified>2026-01-01T00:00:00Z</modified>
 <unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
 <library_images><image id="atlas"><init_from>{self.texture}</init_from></image></library_images>
 <library_effects><effect id="paint"><profile_COMMON>
 <newparam sid="surface"><surface type="2D"><init_from>atlas</init_from></surface></newparam>
 <newparam sid="sampler"><sampler2D><source>surface</source></sampler2D></newparam>
 <technique sid="common"><lambert>
 <ambient><color>0.85 0.85 0.85 1</color></ambient>
 <diffuse><texture texture="sampler" texcoord="UVMap"/></diffuse>
 </lambert></technique></profile_COMMON></effect></library_effects>
 <library_materials><material id="finish" name="{name}_paint"><instance_effect url="#paint"/></material></library_materials>
 <library_geometries><geometry id="geometry" name="{name}"><mesh/></geometry></library_geometries>
 <library_visual_scenes><visual_scene id="Scene"><node id="part" name="{name}">
 <instance_geometry url="#geometry"><bind_material><technique_common>
 <instance_material symbol="finish" target="#finish"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>
 </technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
 <scene><instance_visual_scene url="#Scene"/></scene></COLLADA>""")
        root.set("xmlns", "http://www.collada.org/2005/11/COLLADASchema")
        mesh = root.find(".//mesh")
        for src, data, params in [
            ("pos", self.points, "XYZ"),
            ("norm", self.normals, "XYZ"),
            ("uv", self.uv, "ST"),
        ]:
            tag = ET.SubElement(mesh, "source", id=src)
            flat = ET.SubElement(
                tag, "float_array", id=src + "-data", count=str(len(data) * len(params))
            )
            flat.text = " ".join(f"{n:.8g}" for p in data for n in p)
            acc = ET.SubElement(
                ET.SubElement(tag, "technique_common"),
                "accessor",
                source="#" + src + "-data",
                count=str(len(data)),
                stride=str(len(params)),
            )
            for label in params:
                ET.SubElement(acc, "param", name=label, type="float")
        vertices = ET.SubElement(mesh, "vertices", id="vertices")
        ET.SubElement(vertices, "input", semantic="POSITION", source="#pos")
        tris = ET.SubElement(
            mesh, "triangles", material="finish", count=str(len(self.indices) // 9)
        )
        for offset, (semantic, src) in enumerate(
            [("VERTEX", "vertices"), ("NORMAL", "norm"), ("TEXCOORD", "uv")]
        ):
            ET.SubElement(
                tris,
                "input",
                semantic=semantic,
                source="#" + src,
                offset=str(offset),
                **({"set": "0"} if offset == 2 else {}),
            )
        ET.SubElement(tris, "p").text = " ".join(map(str, self.indices))
        ET.indent(root)
        ET.ElementTree(root).write(
            Path(folder) / f"{name}.dae", encoding="utf-8", xml_declaration=True
        )
        print(name, len(self.indices) // 9, "triangles")

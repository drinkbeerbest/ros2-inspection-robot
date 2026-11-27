#!/usr/bin/env python3
"""Build the laboratory SDF, static navigation map and QR checkpoints together."""

import math
from pathlib import Path
from typing import NamedTuple

import qrcode
import yaml


class Box(NamedTuple):
    name: str
    x: float
    y: float
    width: float
    depth: float
    height: float
    color: str


WALL = '0.70 0.75 0.80 1'
PARTITION = '0.31 0.48 0.58 1'
RACK = '0.14 0.20 0.26 1'
CABINET = '0.40 0.48 0.52 1'
STEEL = '0.22 0.29 0.33 1'
LAMINATE = '0.72 0.67 0.55 1'
ORANGE = '0.85 0.45 0.14 1'
MAP_ORIGIN = (-6.3, -1.3)
MAP_SIZE = (252, 192)
RESOLUTION = 0.05


def wall(name, x1, y1, x2, y2, color=WALL):
    return Box(name, (x1 + x2) / 2, (y1 + y2) / 2,
               abs(x2 - x1) or 0.15, abs(y2 - y1) or 0.15, 2.35, color)


STRUCTURE = [
    wall('west_wall', -6, -1, -6, 8),
    wall('east_wall', 6, -1, 6, 8),
    wall('south_wall', -6, -1, 6, -1),
    wall('north_wall', -6, 8, 6, 8),
    wall('lab_front', -6, 5.4, 2.9, 5.4, PARTITION),
    wall('network_door_east', 4.45, 5.4, 6, 5.4, PARTITION),
    wall('network_partition', 1.65, 5.4, 1.65, 8),
    wall('power_door_west', -6, 3, -3.4, 3, PARTITION),
    wall('power_door_east', -1.8, 3, 6, 3, PARTITION),
    wall('power_partition', -0.9, -1, -0.9, 3),
    Box('network_rack_01', 3.68, 7.58, 0.77, 0.67, 1.85, RACK),
    Box('network_rack_02', 4.53, 7.58, 0.77, 0.67, 1.85, RACK),
    Box('network_rack_03', 5.32, 7.58, 0.77, 0.67, 1.85, RACK),
    Box('network_workbench', 2.10, 6.66, 0.54, 1.57, 0.88, CABINET),
    Box('power_cabinet_01', -2.60, 0.62, 0.91, 0.60, 1.77, CABINET),
    Box('power_cabinet_02', -3.59, 0.62, 0.91, 0.60, 1.77, CABINET),
    Box('power_storage', -5.32, 0.70, 0.54, 1.54, 1.06, RACK),
    Box('environment_station', 5.80, 4.29, 0.23, 0.72, 1.48, '0.28 0.49 0.47 1'),
]

FURNISHINGS = [
    ('electronics_bench', Box('lab_bench_west', -4.30, 7.21, 2.50, 0.80, 1.32, LAMINATE)),
    ('electronics_bench', Box('lab_bench_east', -1.05, 7.21, 2.50, 0.80, 1.32, LAMINATE)),
    ('stool', Box('lab_stool_west', -4.25, 6.22, 0.52, 0.52, 0.58, PARTITION)),
    ('stool', Box('lab_stool_east', -1.10, 6.22, 0.52, 0.52, 0.58, PARTITION)),
    ('cabinet', Box('lab_supply_cabinet', 1.00, 7.10, 0.79, 0.67, 1.51, CABINET)),
    ('repair_bench', Box('repair_workbench', 0.98, 0.01, 2.55, 0.89, 1.62, LAMINATE)),
    ('repair_island', Box('repair_service_island', 2.75, 1.55, 1.70, 0.80, 0.99, STEEL)),
    ('shelf', Box('repair_parts_shelf', 4.70, 0.13, 1.78, 0.88, 1.76, STEEL)),
    ('cabinet', Box('repair_tool_chest', 5.10, 1.79, 1.12, 0.62, 1.10, ORANGE)),
]


class Station(NamedTuple):
    task_id: str
    name: str
    asset: str
    x: float
    y: float
    yaw: float
    distance: float
    priority: float


STATIONS = [
    Station('A', 'Network rack', 'NET-R01', 3.68, 6.27, math.pi / 2, 0.93, 2.8),
    Station('B', 'Power cabinet', 'PWR-C01', -2.60, 1.86, -math.pi / 2, 0.92, 1.8),
    Station('C', 'Electronics lab entrance', 'LAB-E01', -4.40, 4.29, math.pi / 2, 1.012, 1.0),
    Station('D', 'Corridor environment monitor', 'ENV-S01', 4.74, 4.29, 0.0, 0.92, 0.8),
]


def box_shape(width, depth, height):
    return f'<box><size>{width:.4f} {depth:.4f} {height:.4f}</size></box>'


def model(name, x, y, content):
    return (f'    <model name="{name}"><static>true</static>'
            f'<pose>{x:.4f} {y:.4f} 0 0 0 0</pose><link name="geometry">\n'
            f'{content}    </link></model>\n')


def visual(name, geometry, pose, color):
    return (f'      <visual name="{name}"><pose>{pose}</pose><geometry>{geometry}'
            f'</geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse>'
            '</material></visual>\n')


def box_visual(name, size, center, color):
    x, y, z = center
    return visual(name, box_shape(*size), f'{x:.4f} {y:.4f} {z:.4f} 0 0 0', color)


def box_collision(geometry, pose):
    return (f'      <collision name="base"><pose>{pose}</pose>'
            f'<geometry>{geometry}</geometry></collision>\n')


def solid(box):
    geometry = box_shape(box.width, box.depth, box.height)
    pose = f'0 0 {box.height / 2:.4f} 0 0 0'
    contents = box_collision(geometry, pose)
    contents += visual('base', geometry, pose, box.color)
    if 'rack_' in box.name or 'cabinet_' in box.name:
        face = -box.depth / 2 if 'rack_' in box.name else box.depth / 2
        contents += visual('front_frame', box_shape(box.width * 0.87, 0.025, 1.40),
                           f'0 {face:.4f} 0.91 0 0 0', '0.06 0.09 0.11 1')
        for index in range(5):
            contents += visual(f'vent_{index}', box_shape(box.width * 0.72, 0.034, 0.055),
                               f'0 {face:.4f} {1.02 + index * 0.095:.4f} 0 0 0', CABINET)
        contents += visual('status_light', box_shape(0.035, 0.040, 0.055),
                           f'{box.width * 0.35:.4f} {face:.4f} 1.56 0 0 0', '0.1 0.85 0.5 1')
    elif box.name == 'environment_station':
        face = -box.width / 2
        contents += visual('display', box_shape(0.026, 0.45, 0.24),
                           f'{face:.4f} 0 1.18 0 0 0', '0.08 0.17 0.20 1')
        for index, y in enumerate((-0.12, 0.0, 0.12)):
            contents += visual(f'indicator_{index}', box_shape(0.038, 0.063, 0.024),
                               f'{face:.4f} {y} 1.17 0 0 0', '0.16 0.86 0.64 1')
    return model(box.name, box.x, box.y, contents)


def frame(box, height):
    parts = ''
    for i, x in enumerate((-box.width / 2 + 0.07, box.width / 2 - 0.07)):
        for j, y in enumerate((-box.depth / 2 + 0.07, box.depth / 2 - 0.07)):
            parts += box_visual(f'post_{i}_{j}', (0.09, 0.09, height), (x, y, height / 2), STEEL)
    return parts


def bench(box, kind):
    top = 0.84 if kind == 'repair_island' else 0.92
    parts = frame(box, top)
    parts += box_visual('worktop', (box.width, box.depth, 0.08), (0, 0, top), box.color)
    if kind == 'electronics_bench':
        for name, x, width in (('oscilloscope', -0.48, 0.54), ('power_supply', 0.40, 0.40)):
            parts += box_visual(name, (width, 0.33, 0.30), (x, 0.05, 1.11), STEEL)
            parts += box_visual(f'{name}_screen', (width * 0.70, 0.03, 0.16),
                                (x, -0.12, 1.15), '0.18 0.71 0.67 1')
        parts += box_visual('soldering_mat', (0.42, 0.30, 0.02), (0.08, -0.18, 0.97), PARTITION)
    elif kind == 'repair_bench':
        parts += box_visual('tool_board', (box.width * 0.92, 0.10, 0.60), (0, -0.36, 1.27), CABINET)
        for index, x in enumerate((-0.66, -0.25, 0.18, 0.62)):
            parts += box_visual(f'hand_tool_{index}', (0.07, 0.035, 0.29), (x, -0.296, 1.30), ORANGE)
        parts += box_visual('vise', (0.35, 0.31, 0.24), (0.72, 0.17, 1.08), STEEL)
    else:
        parts += box_visual('parts_tray', (0.66, 0.42, 0.10), (0.14, 0, 0.93), ORANGE)
    return parts


def interior_object(kind, box):
    size = box_shape(box.width, box.depth, box.height)
    shape = f'0 0 {box.height / 2:.4f} 0 0 0'
    contents = box_collision(size, shape)
    if kind in ('electronics_bench', 'repair_bench', 'repair_island'):
        contents += bench(box, kind)
    elif kind == 'shelf':
        contents += frame(box, box.height)
        bins = ((-0.48, PARTITION), (0, LAMINATE), (0.48, ORANGE))
        for level, z in enumerate((0.32, 0.71, 1.10, 1.48)):
            contents += box_visual(f'shelf_{level}', (box.width, box.depth, 0.055), (0, 0, z), STEEL)
            for bin_index, (x, color) in enumerate(bins):
                contents += box_visual(f'bin_{level}_{bin_index}', (0.42, 0.55, 0.20),
                                       (x, 0.04, z + 0.13), color)
    elif kind == 'stool':
        for name, radius, length, z, color in (
                ('foot', 0.23, 0.06, 0.03, STEEL), ('stem', 0.055, 0.44, 0.27, STEEL),
                ('seat', 0.25, 0.10, 0.53, box.color)):
            shape = f'<cylinder><radius>{radius}</radius><length>{length}</length></cylinder>'
            contents += visual(name, shape, f'0 0 {z} 0 0 0', color)
    else:
        contents += visual('case', size, shape, box.color)
        side = -1 if box.name == 'lab_supply_cabinet' else 1
        for index in range(4):
            z = box.height * (0.24 + 0.17 * index)
            contents += box_visual(f'drawer_{index}', (box.width * 0.84, 0.02, 0.13),
                                   (0, side * box.depth / 2, z), STEEL)
            contents += box_visual(f'pull_{index}', (box.width * 0.32, 0.034, 0.025),
                                   (0, side * box.depth / 2, z), LAMINATE)
    return model(box.name, box.x, box.y, contents)


def floor(name, x, y, width, depth, color, height=0.003):
    return model(name, x, y, visual('paint', box_shape(width, depth, 0.002),
                                    f'0 0 {height:.4f} 0 0 0', color))


def closed_door(name, x, y, side):
    contents = visual('leaf', box_shape(1.06, 0.020, 2.08),
                      f'0 {side * 0.082:.3f} 1.04 0 0 0', '0.20 0.34 0.44 1')
    frame = '0.12 0.20 0.25 1'
    for jamb, offset in (('left_jamb', -0.55), ('right_jamb', 0.55)):
        contents += visual(jamb, box_shape(0.05, 0.05, 2.15),
                           f'{offset} {side * 0.090:.3f} 1.075 0 0 0', frame)
    contents += visual('header', box_shape(1.15, 0.05, 0.07), f'0 {side * 0.090:.3f} 2.12 0 0 0', frame)
    contents += visual('observation_window', box_shape(0.38, 0.018, 0.42),
                       f'0 {side * 0.102:.3f} 1.49 0 0 0', '0.46 0.63 0.67 1')
    contents += visual('handle', box_shape(0.13, 0.06, 0.033),
                       f'0.36 {side * 0.130:.3f} 0.98 0 0 0', '0.72 0.76 0.78 1')
    return model(name, x, y, contents)


def checkpoint(station):
    x = station.x + station.distance * math.cos(station.yaw)
    y = station.y + station.distance * math.sin(station.yaw)
    rotation = station.yaw - math.pi / 2
    display = f'''      <visual name="qr">
        <pose>0 0 0.69 1.570796 0 {rotation:.6f}</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><plane><normal>0 0 1</normal><size>0.60 0.60</size></plane></geometry>
        <material><script>
          <uri>model://lab_tags/materials/scripts</uri>
          <uri>model://lab_tags/materials/textures</uri>
          <name>Lab/{station.asset}</name>
        </script></material>
      </visual>
'''
    return model(f'tag_{station.asset}', x, y, display)


def world():
    contents = '''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="lab_inspection">
    <light name="overhead" type="directional">
      <cast_shadows>false</cast_shadows><diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular><direction>-0.3 0.2 -1</direction>
    </light>
    <model name="ground"><static>true</static><link name="floor">
      <collision name="floor"><geometry>
        <plane><normal>0 0 1</normal><size>30 30</size></plane>
      </geometry></collision>
      <visual name="floor"><geometry>
        <plane><normal>0 0 1</normal><size>30 30</size></plane>
      </geometry><material><ambient>0.36 0.39 0.41 1</ambient></material></visual>
    </link></model>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene><ambient>0.65 0.65 0.65 1</ambient><shadows>false</shadows></scene>
    <plugin name="scenario_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros><update_rate>10</update_rate>
    </plugin>
    <gui><camera name="lab_overview"><pose>-8.37 1.09 19.70 0 1.142 0.2915</pose></camera></gui>
'''
    contents += floor('corridor_floor', 0, 4.2, 12, 2.4, '0.54 0.62 0.66 1')
    contents += floor('network_floor', 3.83, 6.7, 4.35, 2.6, '0.29 0.43 0.49 1')
    contents += floor('power_floor', -3.45, 1, 5.10, 4, '0.60 0.54 0.41 1')
    contents += floor('electronics_floor', -2.175, 6.7, 7.65, 2.6, '0.36 0.54 0.50 1')
    contents += floor('repair_floor', 2.55, 1, 6.90, 4, '0.44 0.47 0.52 1')
    for edge in (0.99, 2.10):
        contents += floor(f'repair_bay_edge_{edge}', 2.75, edge, 2.25, 0.05,
                          '0.94 0.72 0.30 1', 0.007)
    for edge in (3.17, 5.23):
        contents += floor(f'walkway_edge_{edge}', 0, edge, 11.68, 0.035,
                          '0.94 0.87 0.57 1', 0.007)
    for item in STRUCTURE:
        contents += solid(item)
    for kind, item in FURNISHINGS:
        contents += interior_object(kind, item)
    contents += closed_door('electronics_lab_door', -4.40, 5.40, -1)
    contents += closed_door('electronics_lab_inner_door', -4.40, 5.40, 1)
    contents += closed_door('repair_room_door', 2.75, 3.0, 1)
    contents += closed_door('repair_room_inner_door', 2.75, 3.0, -1)
    for station in STATIONS:
        contents += floor(f'stance_{station.asset}', station.x, station.y, 0.57, 0.57,
                          '0.27 0.75 0.68 1', 0.007)
        contents += checkpoint(station)
    return contents + '  </world>\n</sdf>\n'


def occupancy():
    width, height = MAP_SIZE
    x0, y0 = MAP_ORIGIN
    obstacles = STRUCTURE + [box for _, box in FURNISHINGS]
    pixels = bytearray()
    for row in range(height):
        y = y0 + (height - row - 0.5) * RESOLUTION
        for column in range(width):
            x = x0 + (column + 0.5) * RESOLUTION
            occupied = (not (-6 < x < 6 and -1 < y < 8) or any(
                abs(x - item.x) <= item.width / 2
                and abs(y - item.y) <= item.depth / 2 for item in obstacles))
            pixels.append(0 if occupied else 254)
    return f'P5\n{width} {height}\n255\n'.encode() + pixels


def write_tags(folder):
    materials = folder / 'materials'
    for subdir in ('scripts', 'textures'):
        (materials / subdir).mkdir(parents=True, exist_ok=True)
    definitions = []
    for station in STATIONS:
        code = qrcode.QRCode(box_size=8, border=4)
        code.add_data(station.asset)
        code.make_image().convert('RGB').save(materials / 'textures' / f'{station.asset}.png')
        definitions.append(f'''material Lab/{station.asset}
{{
  technique
  {{
    pass
    {{
      lighting off
      texture_unit
      {{
        texture {station.asset}.png
        filtering none
      }}
    }}
  }}
}}
''')
    (materials / 'scripts' / 'lab_tags.material').write_text('\n'.join(definitions))


def main():
    root = Path(__file__).resolve().parents[1]
    (root / 'worlds' / 'lab_inspection.world').write_text(world())
    (root / 'maps' / 'lab_inspection.pgm').write_bytes(occupancy())
    (root / 'maps' / 'lab_inspection.yaml').write_text(yaml.safe_dump({
        'image': 'lab_inspection.pgm', 'mode': 'trinary', 'resolution': RESOLUTION,
        'origin': [*MAP_ORIGIN, 0], 'negate': 0, 'occupied_thresh': 0.65,
        'free_thresh': 0.25,
    }, sort_keys=False))
    (root / 'config' / 'lab_tasks.yaml').write_text(yaml.safe_dump({'tasks': [
        dict(id=station.task_id, name=station.name, x=station.x, y=station.y,
             yaw=station.yaw, priority=station.priority, asset_id=station.asset)
        for station in STATIONS
    ]}, sort_keys=False))
    write_tags(root / 'models' / 'lab_tags')


if __name__ == '__main__':
    main()

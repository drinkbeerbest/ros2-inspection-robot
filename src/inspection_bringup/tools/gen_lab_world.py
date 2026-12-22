#!/usr/bin/env python3
"""Build the laboratory SDF, static navigation map and QR checkpoints together."""

import math
from pathlib import Path
from typing import NamedTuple

import qrcode
import yaml

from lab_interior import floor_tiles, interior
from lab_mesh import atlas
from lab_mobile import obstacle, robot


class Box(NamedTuple):
    name: str
    x: float
    y: float
    width: float
    depth: float
    height: float


MAP_ORIGIN = (-6.3, -1.3)
MAP_SIZE = (252, 192)
RESOLUTION = 0.05


def wall(name, x1, y1, x2, y2):
    return Box(name, (x1 + x2) / 2, (y1 + y2) / 2,
               abs(x2 - x1) or 0.15, abs(y2 - y1) or 0.15, 2.35)


STRUCTURE = [
    wall('west_wall', -6, -1, -6, 8),
    wall('east_wall', 6, -1, 6, 8),
    wall('south_wall', -6, -1, 6, -1),
    wall('north_wall', -6, 8, 6, 8),
    wall('lab_front', -6, 5.4, 2.9, 5.4),
    wall('network_door_east', 4.45, 5.4, 6, 5.4),
    wall('network_partition', 1.65, 5.4, 1.65, 8),
    wall('power_door_west', -6, 3, -3.4, 3),
    wall('power_door_east', -1.8, 3, 6, 3),
    wall('power_partition', -0.9, -1, -0.9, 3),
    Box('network_rack_01', 3.68, 7.58, 0.77, 0.67, 1.85),
    Box('network_rack_02', 4.53, 7.58, 0.77, 0.67, 1.85),
    Box('network_rack_03', 5.32, 7.58, 0.77, 0.67, 1.85),
    Box('network_workbench', 2.10, 6.66, 0.54, 1.57, 0.88),
    Box('power_cabinet_01', -2.60, 0.62, 0.91, 0.60, 1.77),
    Box('power_cabinet_02', -3.59, 0.62, 0.91, 0.60, 1.77),
    Box('power_storage', -5.32, 0.70, 0.54, 1.54, 1.06),
    Box('environment_station', 5.80, 4.29, 0.23, 0.72, 1.48),
]

FURNISHINGS = [
    ('electronics_bench', Box('lab_bench_west', -4.30, 7.21, 2.50, 0.80, 1.32)),
    ('electronics_bench', Box('lab_bench_east', -1.05, 7.21, 2.50, 0.80, 1.32)),
    ('stool', Box('lab_stool_west', -4.25, 6.22, 0.52, 0.52, 0.58)),
    ('stool', Box('lab_stool_east', -1.10, 6.22, 0.52, 0.52, 0.58)),
    ('cabinet', Box('lab_supply_cabinet', 1.00, 7.10, 0.79, 0.67, 1.51)),
    ('repair_bench', Box('repair_workbench', 0.98, 0.01, 2.55, 0.89, 1.62)),
    ('repair_island', Box('repair_service_island', 2.75, 1.55, 1.70, 0.80, 0.99)),
    ('shelf', Box('repair_parts_shelf', 4.70, 0.13, 1.78, 0.88, 1.76)),
    ('cabinet', Box('repair_tool_chest', 5.10, 1.79, 1.12, 0.62, 1.10)),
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


def solid(box):
    shape = box_shape(box.width, box.depth, box.height)
    return model(box.name, box.x, box.y,
                 f'      <collision name="base"><pose>0 0 {box.height / 2:.4f} 0 0 0</pose>'
                 f'<geometry>{shape}</geometry></collision>\n')


def batch(name):
    return model(name, 0, 0, f'      <visual name="finish"><geometry><mesh>'
                 f'<uri>model://lab_assets/{name}.dae</uri>'
                 '</mesh></geometry><cast_shadows>false</cast_shadows></visual>\n')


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


def world(detail=True):
    contents = '''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="lab_inspection">
    <light name="overhead" type="directional">
      <cast_shadows>false</cast_shadows><diffuse>0.62 0.62 0.62 1</diffuse>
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
    <scene><ambient>0.58 0.58 0.58 1</ambient><shadows>false</shadows></scene>
    <plugin name="scenario_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros><update_rate>10</update_rate>
    </plugin>
    <gui><camera name="lab_overview"><pose>-8.37 1.09 19.70 0 1.142 0.2915</pose></camera></gui>
'''
    contents += batch('tiles')
    contents += batch('fixtures' if detail else 'fixtures_lite')
    for item in STRUCTURE + [box for _, box in FURNISHINGS]:
        contents += solid(item)
    for station in STATIONS:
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
    folder = root / 'models' / 'lab_assets'
    folder.mkdir(exist_ok=True)
    atlas(folder)
    robot().write(folder, 'inspector')
    floor_tiles(folder, STRUCTURE + [box for _, box in FURNISHINGS])
    for detailed in (True, False):
        suffix = '' if detailed else '_lite'
        interior(folder, STRUCTURE, FURNISHINGS, STATIONS, detailed)
        obstacle(folder, detailed, person=True)
        obstacle(folder, detailed, person=False)
        (root / 'worlds' / f'lab_inspection{suffix}.world').write_text(world(detailed))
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
    blockers = (root / 'config' / 'lab_blockers.yaml').read_text()
    (root / 'config' / 'lab_blockers_lite.yaml').write_text(
        blockers.replace('.sdf', '_lite.sdf'))
    write_tags(root / 'models' / 'lab_tags')


if __name__ == '__main__':
    main()

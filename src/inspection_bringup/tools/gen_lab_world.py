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


def solid(box):
    geometry = box_shape(box.width, box.depth, box.height)
    pose = f'0 0 {box.height / 2:.4f} 0 0 0'
    contents = (f'      <collision name="base"><pose>{pose}</pose>'
                f'<geometry>{geometry}</geometry></collision>\n')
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


def floor(name, x, y, width, depth, color, height=0.003):
    return model(name, x, y, visual('paint', box_shape(width, depth, 0.002),
                                    f'0 0 {height:.4f} 0 0 0', color))


def lab_door():
    contents = visual('leaf', box_shape(1.06, 0.020, 2.08),
                      '0 -0.082 1.04 0 0 0', '0.20 0.34 0.44 1')
    frame = '0.12 0.20 0.25 1'
    for name, x in (('left_jamb', -0.55), ('right_jamb', 0.55)):
        contents += visual(name, box_shape(0.05, 0.05, 2.15), f'{x} -0.090 1.075 0 0 0', frame)
    contents += visual('header', box_shape(1.15, 0.05, 0.07), '0 -0.090 2.12 0 0 0', frame)
    contents += visual('observation_window', box_shape(0.38, 0.018, 0.42),
                       '0 -0.102 1.49 0 0 0', '0.46 0.63 0.67 1')
    contents += visual('handle', box_shape(0.13, 0.06, 0.033),
                       '0.36 -0.130 0.98 0 0 0', '0.72 0.76 0.78 1')
    return model('electronics_lab_door', -4.40, 5.40, contents)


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
    <gui><camera name="lab_overview"><pose>8 -9 13 0 0.72 2.27</pose></camera></gui>
'''
    contents += floor('corridor_floor', 0, 4.2, 12, 2.4, '0.54 0.62 0.66 1')
    contents += floor('network_floor', 3.83, 6.7, 4.35, 2.6, '0.29 0.43 0.49 1')
    contents += floor('power_floor', -3.45, 1, 5.10, 4, '0.60 0.54 0.41 1')
    for edge in (3.17, 5.23):
        contents += floor(f'walkway_edge_{edge}', 0, edge, 11.68, 0.035,
                          '0.94 0.87 0.57 1', 0.007)
    for item in STRUCTURE:
        contents += solid(item)
    contents += lab_door()
    for station in STATIONS:
        contents += floor(f'stance_{station.asset}', station.x, station.y, 0.57, 0.57,
                          '0.27 0.75 0.68 1', 0.007)
        contents += checkpoint(station)
    return contents + '  </world>\n</sdf>\n'


def occupancy():
    width, height = MAP_SIZE
    x0, y0 = MAP_ORIGIN
    pixels = bytearray()
    for row in range(height):
        y = y0 + (height - row - 0.5) * RESOLUTION
        for column in range(width):
            x = x0 + (column + 0.5) * RESOLUTION
            occupied = (not (-6 < x < 6 and -1 < y < 8) or any(
                abs(x - item.x) <= item.width / 2
                and abs(y - item.y) <= item.depth / 2 for item in STRUCTURE))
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

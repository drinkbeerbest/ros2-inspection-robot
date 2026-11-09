#!/usr/bin/env python3

import math
import os

THICKNESS = 0.15
HEIGHT = 2.0
WALL_Z = HEIGHT / 2.0


def wall(name, x1, y1, x2, y2):
    cx = (x1 + x2) / 2.0
    cy = (y1 + y2) / 2.0
    length = math.hypot(x2 - x1, y2 - y1)
    yaw = math.atan2(y2 - y1, x2 - x1)
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {WALL_Z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{length:.3f} {THICKNESS} {HEIGHT}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{length:.3f} {THICKNESS} {HEIGHT}</size></box></geometry>
          <material><script><name>Gazebo/Grey</name></script></material>
        </visual>
      </link>
    </model>"""


def block(name, cx, cy, sx, sy, height, color):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {height / 2.0:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {height:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {height:.3f}</size></box></geometry>
          <material><script><name>{color}</name></script></material>
        </visual>
      </link>
    </model>"""


def marker(name, x, y, color):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0.01 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>0.35</radius><length>0.02</length></cylinder></geometry>
          <material><script><name>{color}</name></script></material>
        </visual>
      </link>
    </model>"""


WALLS = [
    ("north_wall_a", -8.0, 6.0, -0.8, 6.0),
    ("north_wall_b", 0.8, 6.0, 8.0, 6.0),
    ("south_wall_a", -8.0, -6.0, -0.8, -6.0),
    ("south_wall_b", 0.8, -6.0, 8.0, -6.0),
    ("east_wall_a", 8.0, -6.0, 8.0, 2.2),
    ("east_wall_b", 8.0, 3.8, 8.0, 6.0),
    ("west_wall_a", -8.0, -6.0, -8.0, -3.8),
    ("west_wall_b", -8.0, -2.2, -8.0, 6.0),
    ("east_room_north", 8.0, 4.5, 12.0, 4.5),
    ("east_room_south", 8.0, 1.5, 12.0, 1.5),
    ("east_room_east", 12.0, 1.5, 12.0, 4.5),
    ("west_room_north", -12.0, -1.5, -8.0, -1.5),
    ("west_room_south", -12.0, -4.5, -8.0, -4.5),
    ("west_room_west", -12.0, -4.5, -12.0, -1.5),
    ("north_room_west", -2.0, 6.0, -2.0, 9.0),
    ("north_room_east", 2.0, 6.0, 2.0, 9.0),
    ("north_room_north", -2.0, 9.0, 2.0, 9.0),
    ("south_room_west", -2.0, -9.0, -2.0, -6.0),
    ("south_room_east", 2.0, -9.0, 2.0, -6.0),
    ("south_room_south", -2.0, -9.0, 2.0, -9.0),
    ("inner_wall_north", -4.0, 2.5, 4.0, 2.5),
    ("inner_wall_south", -4.0, -2.5, 4.0, -2.5),
    ("inner_wall_east", 4.0, -2.5, 4.0, 2.5),
    ("inner_wall_west", -4.0, -2.5, -4.0, 2.5),
]

MARKERS = [
    ("point_a", 10.0, 3.0, "Gazebo/Red"),
    ("point_b", -10.0, -3.0, "Gazebo/Blue"),
    ("point_c", 0.0, 7.5, "Gazebo/Green"),
    ("point_d", 0.0, -7.5, "Gazebo/Yellow"),
]

DECOR = []


def build():
    parts = []
    parts.append("""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="inspection_world">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.85 0.9 0.95 1</background>
      <shadows>true</shadows>
    </scene>""")
    for name, x1, y1, x2, y2 in WALLS:
        parts.append(wall(name, x1, y1, x2, y2))
    parts.append(block("inner_block", 0.0, 0.0, 8.0, 5.0, HEIGHT, "Gazebo/Grey"))
    for name, cx, cy, sx, sy, h, color in DECOR:
        parts.append(block(name, cx, cy, sx, sy, h, color))
    for name, x, y, color in MARKERS:
        parts.append(marker(name, x, y, color))
    parts.append("\n  </world>\n</sdf>\n")
    return "".join(parts)


if __name__ == "__main__":
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_dir = os.path.join(root, "worlds")
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "inspection.world")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(build())
    print(out_path)

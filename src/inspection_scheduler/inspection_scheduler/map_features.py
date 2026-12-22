import heapq
import math
import os

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt, label

FEATURE_NAMES = [
    'euclid',
    'path_len',
    'tortuosity',
    'min_clearance',
    'mean_clearance',
    'narrow_ratio',
    'goal_clearance',
    'turn_ratio',
]


class MapGeometry:

    def __init__(self, yaml_path, robot_radius=0.22, safety_margin=0.08):
        with open(yaml_path, 'r') as handle:
            meta = yaml.safe_load(handle)
        image_path = meta['image']
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(yaml_path), image_path)
        image = np.array(Image.open(image_path).convert('L'))
        self.height, self.width = image.shape
        self.resolution = float(meta['resolution'])
        self.origin_x = float(meta['origin'][0])
        self.origin_y = float(meta['origin'][1])
        self.occupied = image < 100
        self.free_mask = image > 230
        self.components, _ = label(self.free_mask)
        self.clearance = distance_transform_edt(~self.occupied) * self.resolution
        self.min_clearance = robot_radius + safety_margin
        self.passable = self.free_mask & (self.clearance >= self.min_clearance)
        self._cache = {}

    def to_pixel(self, x, y):
        col = int((x - self.origin_x) / self.resolution)
        row = self.height - 1 - int((y - self.origin_y) / self.resolution)
        return row, col

    def to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (self.height - row - 0.5) * self.resolution
        return x, y

    def inside(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def free_component(self, point):
        row, col = self.to_pixel(point[0], point[1])
        if not self.inside(row, col) or not self.free_mask[row, col]:
            return 0
        return int(self.components[row, col])

    def nearest_passable(self, row, col, radius=12):
        if self.inside(row, col) and self.passable[row, col]:
            return row, col
        best = None
        best_dist = 1e9
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                rr, cc = row + dr, col + dc
                if not self.inside(rr, cc) or not self.passable[rr, cc]:
                    continue
                dist = dr * dr + dc * dc
                if dist < best_dist:
                    best_dist = dist
                    best = (rr, cc)
        return best

    def plan(self, start, goal):
        start_px = self.nearest_passable(*self.to_pixel(start[0], start[1]))
        goal_px = self.nearest_passable(*self.to_pixel(goal[0], goal[1]))
        if start_px is None or goal_px is None:
            return None
        key = (start_px, goal_px)
        if key in self._cache:
            return self._cache[key]

        moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        open_heap = [(0.0, start_px)]
        cost = {start_px: 0.0}
        parent = {start_px: None}
        closed = set()

        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            if current == goal_px:
                break
            closed.add(current)
            for dr, dc, step in moves:
                nr, nc = current[0] + dr, current[1] + dc
                if not self.inside(nr, nc) or not self.passable[nr, nc]:
                    continue
                new_cost = cost[current] + step
                node = (nr, nc)
                if new_cost < cost.get(node, 1e18):
                    cost[node] = new_cost
                    heuristic = math.hypot(goal_px[0] - nr, goal_px[1] - nc)
                    heapq.heappush(open_heap, (new_cost + heuristic, node))
                    parent[node] = current

        if goal_px not in parent:
            self._cache[key] = None
            return None

        cells = []
        node = goal_px
        while node is not None:
            cells.append(node)
            node = parent[node]
        cells.reverse()
        path = np.array([self.to_world(r, c) for r, c in cells])
        self._cache[key] = path
        return path

    def features(self, start, goal):
        path = self.plan(start, goal)
        euclid = math.hypot(goal[0] - start[0], goal[1] - start[1])
        if path is None:
            return {
                'euclid': euclid,
                'path_len': euclid * 3.0,
                'tortuosity': 3.0,
                'min_clearance': 0.0,
                'mean_clearance': 0.0,
                'narrow_ratio': 1.0,
                'goal_clearance': self.clearance_at(goal),
                'turn_ratio': 1.0,
                'reachable': 0.0,
            }

        deltas = np.diff(path, axis=0)
        segments = np.hypot(deltas[:, 0], deltas[:, 1])
        path_len = float(segments.sum())
        if path_len < 1e-6:
            path_len = 1e-6

        rows = np.array([self.to_pixel(p[0], p[1])[0] for p in path])
        cols = np.array([self.to_pixel(p[0], p[1])[1] for p in path])
        rows = np.clip(rows, 0, self.height - 1)
        cols = np.clip(cols, 0, self.width - 1)
        clearances = self.clearance[rows, cols]

        headings = np.arctan2(deltas[:, 1], deltas[:, 0])
        if len(headings) > 1:
            turns = np.abs(np.diff(np.unwrap(headings)))
            turn_ratio = float(turns.sum() / math.pi)
        else:
            turn_ratio = 0.0

        return {
            'euclid': euclid,
            'path_len': path_len,
            'tortuosity': path_len / max(euclid, 1e-6),
            'min_clearance': float(clearances.min()),
            'mean_clearance': float(clearances.mean()),
            'narrow_ratio': float((clearances < 0.75).mean()),
            'goal_clearance': self.clearance_at(goal),
            'turn_ratio': turn_ratio,
            'reachable': 1.0,
        }

    def clearance_at(self, point):
        row, col = self.to_pixel(point[0], point[1])
        if not self.inside(row, col):
            return 0.0
        return float(self.clearance[row, col])

    def feature_vector(self, features):
        return [float(features[name]) for name in FEATURE_NAMES]

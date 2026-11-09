#!/usr/bin/env python3

import argparse
import csv
import math
import random
import sys

import numpy as np

from inspection_scheduler.map_features import FEATURE_NAMES, MapGeometry


def proxy_label(features):
    base = 0.45
    narrow = 1.60 * features['narrow_ratio']
    tortuosity = 0.35 * max(0.0, features['tortuosity'] - 1.0)
    tight = 0.90 * max(0.0, 0.80 - features['min_clearance'])
    turning = 0.08 * features['turn_ratio']
    value = base + narrow + tortuosity + tight + turning
    return float(np.clip(value, 0.5, 4.0))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--samples', type=int, default=120)
    parser.add_argument('--seed', type=int, default=17)
    args = parser.parse_args()

    geometry = MapGeometry(args.map)
    random.seed(args.seed)
    np.random.seed(args.seed)
    free_rows, free_cols = np.nonzero(geometry.passable)
    indices = list(range(len(free_rows)))

    rows = []
    attempts = 0
    while len(rows) < args.samples and attempts < args.samples * 40:
        attempts += 1
        first, second = random.sample(indices, 2)
        start = geometry.to_world(free_rows[first], free_cols[first])
        goal = geometry.to_world(free_rows[second], free_cols[second])
        distance = math.hypot(goal[0] - start[0], goal[1] - start[1])
        if distance < 2.5 or distance > 9.0:
            continue
        features = geometry.features(start, goal)
        if features.get('reachable', 0.0) < 0.5:
            continue
        label = proxy_label(features)
        row = {name: features[name] for name in FEATURE_NAMES}
        row['travel_time'] = round(label * features['path_len'], 3)
        row['status'] = 'succeeded'
        row['start_x'] = round(start[0], 3)
        row['start_y'] = round(start[1], 3)
        row['goal_x'] = round(goal[0], 3)
        row['goal_y'] = round(goal[1], 3)
        rows.append(row)

    fieldnames = FEATURE_NAMES + [
        'travel_time', 'status', 'start_x', 'start_y', 'goal_x', 'goal_y']
    with open(args.out, 'w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
    print(f'{len(rows)} samples -> {args.out}')


if __name__ == '__main__':
    main()

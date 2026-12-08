#!/usr/bin/env python3

import argparse
import csv
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image

TASK_COLORS = {
    'A': '#4c72b0',
    'B': '#dd8452',
    'C': '#55a868',
    'D': '#c44e52',
}

TASK_POINTS = {
    'A': (10.2, 3.0),
    'B': (-10.2, -3.0),
    'C': (0.0, 7.6),
    'D': (0.0, -7.6),
}


def load_task_points(task_yaml):
    if not task_yaml or not os.path.exists(task_yaml):
        return TASK_POINTS
    with open(task_yaml, 'r') as handle:
        data = yaml.safe_load(handle)
    points = {}
    for item in data.get('tasks', []):
        label = item['id']
        if item.get('asset_id'):
            label = f"{item['id']} ({item['asset_id']})"
        points[label] = (float(item['x']), float(item['y']), item['id'])
    return points


def plot_map(map_yaml, output, task_yaml=''):
    with open(map_yaml, 'r') as handle:
        meta = yaml.safe_load(handle)
    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(map_yaml), image_path)
    image = np.array(Image.open(image_path).convert('L'))
    height, width = image.shape
    resolution = meta['resolution']
    origin_x, origin_y = meta['origin'][0], meta['origin'][1]
    extent = [origin_x, origin_x + width * resolution,
              origin_y, origin_y + height * resolution]
    figure, axis = plt.subplots(figsize=(9, 6.5))
    axis.imshow(image, cmap='gray', origin='upper', extent=extent,
                vmin=0, vmax=255, alpha=0.85)
    points = load_task_points(task_yaml)
    for label, point in points.items():
        task_key = point[2] if len(point) > 2 else label
        axis.plot(point[0], point[1], 'o', markersize=10,
                  color=TASK_COLORS.get(task_key, '#4c72b0'), markeredgecolor='black')
        axis.text(point[0] + 0.18, point[1] + 0.18, label, fontsize=10,
                  fontweight='bold')
    axis.plot(0.0, 4.2, 's', markersize=9, color='#2ca02c',
              markeredgecolor='black')
    axis.text(0.18, 3.85, 'Start', fontsize=10, fontweight='bold')
    axis.set_xlabel('x (m)')
    axis.set_ylabel('y (m)')
    axis.set_title('Lab map and QR inspection stations')
    axis.set_aspect('equal')
    figure.tight_layout()
    figure.savefig(output, dpi=160)
    print(f'saved {output}')


def plot_timeline(csv_path, output):
    events = []
    with open(csv_path, 'r') as handle:
        for row in csv.DictReader(handle):
            events.append(row)
    if not events:
        raise SystemExit('empty log')
    figure, axis = plt.subplots(figsize=(11, 4.5))
    starts = {}
    for row in events:
        task = row['task_id']
        event = row['event']
        moment = float(row['sim_time'])
        if event == 'send_goal':
            starts[task] = moment
        elif event in ('arrive', 'suspend', 'fail', 'recovered') and task in starts:
            begin = starts.pop(task)
            axis.barh(task, moment - begin, left=begin, height=0.45,
                      color=TASK_COLORS.get(task, '#888888'),
                      alpha=0.85 if event in ('arrive', 'recovered') else 0.55,
                      edgecolor='black')
            axis.text(moment + 1.0, task, event, va='center', fontsize=8)
    axis.set_xlabel('simulation time (s)')
    axis.set_title('Inspection task timeline')
    axis.grid(True, axis='x', alpha=0.3)
    figure.tight_layout()
    figure.savefig(output, dpi=160)
    print(f'saved {output}')


def plot_model(report_path, output):
    with open(report_path, 'r') as handle:
        report = json.load(handle)
    kinds = list(report['cv'].keys())
    metrics = ['mae', 'rmse', 'rank_accuracy']
    positions = np.arange(len(kinds))
    figure, axes = plt.subplots(1, 3, figsize=(12, 3.8))
    for axis, metric in zip(axes, metrics):
        values = [report['cv'][kind][metric] for kind in kinds]
        bars = axis.bar(positions, values,
                        color=['#4c72b0', '#dd8452', '#55a868'])
        axis.set_title(metric)
        axis.set_xticks(positions)
        axis.set_xticklabels(kinds)
        for bar, value in zip(bars, values):
            axis.text(bar.get_x() + bar.get_width() / 2.0, value,
                      f'{value:.3f}', ha='center', va='bottom', fontsize=8)
    figure.suptitle(f'Cost model cross validation ({report["samples"]} samples)')
    figure.tight_layout()
    figure.savefig(output, dpi=160)
    print(f'saved {output}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', default='')
    parser.add_argument('--tasks', default='')
    parser.add_argument('--csv', default='')
    parser.add_argument('--report', default='')
    parser.add_argument('--out-dir', default='.')
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    if args.map:
        plot_map(args.map, os.path.join(args.out_dir, 'map_points.png'), args.tasks)
    if args.csv:
        plot_timeline(args.csv, os.path.join(args.out_dir, 'timeline.png'))
    if args.report:
        plot_model(args.report, os.path.join(args.out_dir, 'model_cv.png'))


if __name__ == '__main__':
    main()

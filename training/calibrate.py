"""Fit small-sample travel and scan parameters from a clean Gazebo route."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from inspection_env import routes, ROOT
from inspection_scheduler.map_features import MapGeometry
from inspection_scheduler.obstacle_tracker import Tracker


def scan_distances(path):
    """Third largest static-map residual per scan (minimum cluster size is 3)."""
    grid = MapGeometry(ROOT/'src/inspection_bringup/maps/lab_inspection.yaml')
    with path.open('rb') as stream:
        while True:
            header = np.fromfile(stream, dtype='<f8', count=9)
            if not len(header):
                return
            _, x, y, yaw, first, step, low, high, count = header
            ranges = np.fromfile(stream, dtype='<f4', count=int(count))
            if len(ranges) != count:
                raise ValueError('incomplete scan')
            _, points = Tracker.project(ranges, first, step, (x, y, yaw), low, min(high, 3.))
            _, distances = Tracker.map_clearance(grid, points)
            yield float(np.partition(distances, -3)[-3]) if len(distances) >= 3 else 0.


def fit(events, residuals):
    _, paths, _ = routes()
    src = 4
    legs, checks = [], []
    time = None
    verified = set()
    for row in events:
        event = row['event']
        if event in ('scenario_blocked', 'dqn_fallback', 'retry', 'suspend'):
            raise ValueError('expected uninterrupted calibration route')
        if event not in ('send_goal', 'at_station', 'inspection_verified'):
            continue
        station = 'ABCD'.index(row['task_id'])
        now = float(row['sim_time'])
        if event == 'send_goal':
            if time is not None:
                raise ValueError('interrupted leg')
            time = now
        elif event == 'at_station':
            legs.append((paths[src, station][1], now-time))
            src, arrival, time = station, now, None
        else:
            verified.add(station)
            checks.append(now-arrival)
    if len(verified) != 4 or len(legs) != 4 or not len(residuals):
        raise ValueError('missing station or scan data')
    lengths, times = np.array(legs).T
    slope, intercept = np.polyfit(lengths, times, 1)
    if slope <= 0 or intercept < 0:
        raise ValueError('invalid travel fit')
    fit_time = slope*lengths + intercept
    # Keep the upper 1% tail out of the estimate and use map resolution.
    threshold = round(float(np.percentile(residuals, 99)), 2)
    if not .10 <= threshold <= .30:
        raise ValueError('inspect localization before trusting scan calibration')
    return dict(seconds_per_metre=round(float(slope), 5),
                seconds_per_leg=round(float(intercept), 5),
                max_relative_residual=round(float(np.max(np.abs(times/fit_time-1))), 5),
                verification_seconds=round(float(np.median(checks)), 3),
                map_clearance_m=threshold, frames=len(residuals),
                legs=[[round(x, 4), round(y, 3)] for x, y in legs])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events', type=Path)
    parser.add_argument('residuals', type=Path)
    parser.add_argument('--scans', type=Path, help='optional recorded scan.bin')
    args = parser.parse_args()
    if args.scans:
        np.savetxt(args.residuals, list(scan_distances(args.scans)), fmt='%.6f')
    with args.events.open() as stream:
        print(json.dumps(fit(csv.DictReader(stream), np.loadtxt(args.residuals)), indent=2))

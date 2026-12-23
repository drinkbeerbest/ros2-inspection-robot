"""Verify actions against exported weights and the state actually seen in Gazebo."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/inspection_scheduler'))
from inspection_scheduler.dqn_policy import ACTIONS, DETOUR, DIM, Policy, STATIONS


def verify(rows, policy, other=None):
    decisions = changes = 0
    for row in rows:
        if row['event'] != 'decision':
            continue
        data = json.loads(row['detail'])
        x = np.asarray(data['state'], dtype=np.float32)
        mask = np.asarray(data['mask'], dtype=bool)
        if x.shape != (DIM,) or mask.shape != (len(ACTIONS),):
            raise ValueError('incorrect dimensions')
        if 'bypass' in data:
            if mask[DETOUR] != (data['bypass'] == 'available'):
                raise ValueError('detour mask conflicts with route check')
            for station in data['shared_routes']:
                if station not in STATIONS or mask[ACTIONS.index(station)]:
                    raise ValueError('shared route was not masked')
        action, scores = policy.choose(x, mask)
        # The node writes scores rounded to 4 decimal places.
        if ACTIONS[action] != row['action'] or not np.allclose(scores, data['q'], rtol=0., atol=.00006):
            raise ValueError(f"mismatch in {row['trial']} at {row['sim_time']}")
        decisions += 1
        if other is not None:
            changes += action != other.choose(x, mask)[0]
    if not decisions:
        raise ValueError('no decisions')
    return decisions, changes


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events', type=Path)
    parser.add_argument('policy', type=Path)
    parser.add_argument('--compare', type=Path)
    args = parser.parse_args()
    with args.events.open() as source:
        count, changed = verify(csv.DictReader(source), Policy(args.policy),
                                Policy(args.compare) if args.compare else None)
    print('Verified decisions', count)
    if args.compare:
        print('Different actions on those same inputs', changed)

"""Paired comparisons in the event-driven surrogate, never Gazebo timings."""
import argparse
import csv
from pathlib import Path
import time

import numpy as np

from inspection_env import InspectionEnv, ROOT, SCENES
from inspection_scheduler.dqn_policy import Policy, DETOUR, WAIT

STRATEGIES = ('fixed', 'rule', 'learned', 'dqn', 'no_motion', 'no_priority')
MODEL = ROOT / 'src/inspection_scheduler/models/dueling_ddqn.npz'


def baseline(env, strategy, mask):
    """Approximate Nav2 by taking an available bypass before switching on timeout."""
    active = env.active
    if active >= 0:
        if mask[DETOUR]:
            return DETOUR
        # Effective launch overrides in inspection.launch.py.
        threshold = 8.
        if strategy == 'learned':
            threshold = 4.*(1.+.35*env.priority[active])*(.65 if env.attempts[active] else 1.)
        if strategy == 'fixed' or env.waited < threshold or not mask[2:].any():
            return WAIT
    ids = np.flatnonzero(mask[2:])
    if strategy == 'fixed':
        return int(ids[0])+2

    def score(i):
        s = env.stations[i]
        if strategy == 'rule':
            return -s.distance
        return s.priority-.012*s.cost-.10*s.distance-.35*(s.attempts > 0)

    return int(max(ids, key=score))+2


def evaluate(net, count, output, calibration=None):
    env = InspectionEnv(calibration)
    times = []
    with output.open('w', newline='') as handle:
        w = csv.writer(handle, lineterminator='\n')
        w.writerow(['strategy', 'scene', 'episodes', 'completion', 'seconds', 'distance',
                    'waiting', 'switches', 'detours', 'return'])
        for strategy in STRATEGIES:
            for scene in SCENES:
                rows = []
                for i in range(count):
                    x, info = env.reset(seed=2000000+i, options={
                        'scenario': scene, 'fixed_order': strategy == 'fixed'})
                    total = 0.
                    while not env.done:
                        if strategy in ('fixed', 'rule', 'learned'):
                            a = baseline(env, strategy, info['mask'])
                        else:
                            if strategy == 'no_motion':
                                x[3:5] = 0.
                            if strategy == 'no_priority':
                                x[[11, 19, 24, 29, 34]] = 0.
                            start = time.perf_counter_ns()
                            a, _ = net.choose(x, info['mask'])
                            times.append((time.perf_counter_ns()-start)/1e6)
                        x, reward, _, _, info = env.step(a)
                        total += reward
                    rows.append([len(env.done_tasks)/4, env.elapsed, env.distance, env.wait_total,
                                 env.switches, env.detours, total])
                w.writerow([strategy, scene, count]+np.mean(rows, axis=0).round(5).tolist())
    print('NumPy inference median/p95 (ms)', np.percentile(times, [50, 95]).round(4))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--count', type=int, default=50)
    parser.add_argument('--model', type=Path, default=MODEL)
    parser.add_argument('--output', type=Path, default=ROOT/'results/dqn/compare.csv')
    parser.add_argument('--calibration', type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    evaluate(Policy(args.model), args.count, args.output, args.calibration)

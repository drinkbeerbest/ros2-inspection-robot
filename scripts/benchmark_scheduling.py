"""Run isolated, serial lab trials on a sourced ROS2 Humble workspace."""
import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

SCENES = ('clear', 'crossing', 'maintenance', 'partial_block', 'slow_crossing',
          'long_detour', 'changing', 'mixed')
STRATEGIES = ('fixed', 'rule', 'learned', 'dqn')


def trial(folder, scene, strategy, timeout):
    folder.mkdir(parents=True)
    cmd = ['ros2', 'launch', 'inspection_bringup', 'lab_inspection.launch.py',
           'gui:=false', 'rviz:=false', 'quality:=lite', f'log_dir:={folder}',
           f'strategy:={strategy}', f'scenario:={scene}']
    if not os.environ.get('DISPLAY') and shutil.which('xvfb-run'):
        cmd = ['xvfb-run', '-a'] + cmd
    with (folder/'launch.log').open('w') as log:
        process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            deadline = time.monotonic()+timeout
            while time.monotonic() < deadline:
                summary = next(folder.glob('*_summary.json'), None)
                if summary:
                    try:
                        data = json.loads(summary.read_text())
                    except json.JSONDecodeError:
                        time.sleep(.2)
                        continue
                    with Path(data['log']).open() as events:
                        triggers = sum(r['event'] == 'scenario_blocked' for r in csv.DictReader(events))
                    expected = 0 if scene == 'clear' else 2 if scene == 'mixed' else 1
                    if data.get('dqn_fallback') is not None:
                        status = 'fallback'
                    elif triggers != expected:
                        status = 'scenario_missed'
                    elif data['completed'] < data['total']:
                        status = 'incomplete'
                    else:
                        status = 'ok'
                    return [status, triggers, data['completed'], data['duration'],
                            data['distance'], data['switches'], data['recovered']]
                if process.poll() is not None:
                    return ['exited'] + ['']*6
                time.sleep(1.)
            return ['timeout'] + ['']*6
        finally:
            # Only terminate this trial's process group. Never stop other workspaces.
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    continue
                time.sleep(1.)
            process.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeats', type=int, default=5)
    parser.add_argument('--timeout', type=float, default=900.)
    parser.add_argument('--scenes', choices=SCENES, nargs='+', default=SCENES)
    parser.add_argument('--strategies', choices=STRATEGIES, nargs='+', default=STRATEGIES)
    parser.add_argument('--output', type=Path, default=Path('results/raw'))
    args = parser.parse_args()
    if not shutil.which('ros2'):
        parser.error('source ROS2 Humble and your workspace first')
    root = args.output.resolve()/datetime.now().strftime('scheduling_%Y%m%d_%H%M%S')
    root.mkdir(parents=True)
    with (root/'trials.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['strategy', 'scene', 'repeat', 'status', 'triggers', 'completed',
                         'seconds', 'distance', 'switches', 'recovered'])
        for i in range(1, args.repeats+1):
            for scene in args.scenes:
                for strategy in args.strategies:
                    out = root/f'{strategy}_{scene}_{i}'
                    print(out, flush=True)
                    row = trial(out, scene, strategy, args.timeout)
                    writer.writerow([strategy, scene, i]+row)
                    f.flush()

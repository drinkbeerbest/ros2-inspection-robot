"""Summarize Gazebo runs. Track scenario misses and fallback separately from success."""
import argparse
import csv
import json
from pathlib import Path

SCENES = ('clear', 'crossing', 'maintenance', 'partial_block', 'slow_crossing',
          'long_detour', 'changing', 'mixed')


def summarize(folder, scene):
    summary, = folder.glob('*_summary.json')
    info = json.loads(summary.read_text())
    source = folder / Path(info['log']).name
    with source.open() as handle:
        events = list(csv.DictReader(handle))
    triggers = [r for r in events if r['event'] == 'scenario_blocked']
    expected = 0 if scene == 'clear' else 2 if scene == 'mixed' else 1
    checks = info.get('inspection_checks', [])
    verified = {r['task_id'] for r in checks if r['status'] == 'verified'
                and r['observed_asset_id'] == r['expected_asset_id']}
    fallback = info.get('dqn_fallback')
    issues = []
    if fallback:
        issues.append('fallback')
    if len(triggers) != expected:
        issues.append('scenario_missed')
    if info['completed'] != 4 or verified != set('ABCD'):
        issues.append('incomplete')
    # A decision is a request. Count only acknowledged suspensions as switches.
    requests = []
    before = 0
    active = set()
    matched = []
    order = []
    timeline = []
    for e in events:
        action = ''
        event = e['event']
        if event == 'scenario_blocked':
            active.add(json.loads(e['note'])['name'])
        if event == 'scenario_cleared':
            active.discard(json.loads(e['note'])['name'])
        if event == 'decision':
            data = json.loads(e['note'])
            action = data['action']
            if e['task_id'] != '-':
                requests.append(action)
                if active:
                    matched.append(action)
                if not triggers or float(e['sim_time']) < float(triggers[0]['sim_time']):
                    before += 1
        elif event == 'inspection_verified':
            order.append(e['task_id'])
        if event not in ('run_start', 'select', 'run_end'):
            timeline.append([e['sim_time'], e['task_id'], event, action, '+'.join(sorted(active))])
    metrics = dict(strategy=info['strategy'], scene=scene, status='+'.join(issues) or 'ok',
                   verified=len(verified), order=''.join(order), triggers=len(triggers),
                   duration=info['duration'], distance=info['distance'],
                   switches=info['switches'], recovered=info['recovered'],
                   waits=requests.count('WAIT'), detours=requests.count('DETOUR'),
                   before_obstacle=before, during_obstacle=' '.join(matched),
                   fallback=fallback or '')
    return metrics, timeline


def export(root, out):
    out.mkdir(exist_ok=True, parents=True)
    with (out/'runs.csv').open('w', newline='') as runs, (out/'events.csv').open('w', newline='') as events:
        log = csv.writer(events, lineterminator='\n')
        log.writerow(['trial', 'strategy', 'scene', 'sim_time', 'task', 'event', 'action', 'active'])
        writer = None
        for summary in sorted(root.rglob('*_summary.json')):
            folder = summary.parent
            name = folder.name
            scene = name if name in SCENES else name.partition('_')[2].rpartition('_')[0]
            if scene not in SCENES:
                raise ValueError(f'unknown scene for {folder}')
            metrics, rows = summarize(folder, scene)
            trial = str(folder.relative_to(root))
            if writer is None:
                writer = csv.DictWriter(runs, fieldnames=['trial', *metrics], lineterminator='\n')
                writer.writeheader()
            writer.writerow(dict(trial=trial, **metrics))
            log.writerows([trial, metrics['strategy'], scene, *row] for row in rows)
        if writer is None:
            raise ValueError('no completed Gazebo runs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    export(args.root, args.out)

"""Summarize Gazebo runs. Track scenario misses and fallback separately from success."""
import argparse
import csv
import json
from pathlib import Path

SCENES = ('clear', 'crossing', 'maintenance', 'partial_block', 'slow_crossing',
          'long_detour', 'changing', 'mixed')

# The demonstration is opt-in, separate from the eight benchmark cases.
SUPPORTED_SCENES = SCENES + ('demo',)
DEMO_STAGES = ('power_crossing', 'demo_crate', 'network_cart')


def demo_issues(timeline, require_actions):
    """Audit actual actions under each obstacle, never feed them back to the robot."""
    expected = [(e, name) for name in DEMO_STAGES for e in ('scenario_blocked', 'scenario_cleared')]
    changes = []
    previous = ''
    observed = []
    for _, task, event, action, active, _ in timeline:
        if event == 'scenario_blocked':
            changes.append((event, active))
        elif event == 'scenario_cleared':
            changes.append((event, previous))
        previous = active
        observed.append((event, task, action, active))
    if changes != expected:
        return ['demo_sequence']
    if not require_actions:
        return []
    # Allow extra WAIT requests. A single WAIT at the cart cannot stand in
    # for a WAIT during the pedestrian crossing.
    cart = DEMO_STAGES[2]
    required = [('decision', 'A', 'WAIT', DEMO_STAGES[0]),
                ('decision', 'A', 'DETOUR', DEMO_STAGES[1]),
                ('decision', 'A', 'D', cart),
                ('suspend', 'A', '', cart),
                ('inspection_verified', 'D', '', cart),
                ('inspection_verified', 'A', '', ''),
                ('recovered', 'A', '', '')]
    stream = iter(observed)
    return [] if all(item in stream for item in required) else ['demo_actions']


def summarize(folder, scene):
    summary = next(folder.glob('*_summary.json'), None)
    if summary is not None:
        info = json.loads(summary.read_text())
        source = folder / Path(info['log']).name
    else:
        source, = folder.glob('run_*.csv')
        info = dict(strategy=source.stem.split('_')[1], duration='', distance='',
                    switches='', recovered='', completed=0)
    with source.open() as handle:
        events = list(csv.DictReader(handle))
    triggers = [r for r in events if r['event'] == 'scenario_blocked']
    expected = {'clear': 0, 'mixed': 2, 'demo': len(DEMO_STAGES)}.get(scene, 1)
    checks = info.get('inspection_checks', [])
    fallback = info.get('dqn_fallback')
    issues = []
    if summary is None:
        issues.append('no_summary')
        checks = [json.loads(r['note']) for r in events if r['event'] == 'inspection_verified']
        info['switches'] = sum(r['event'] == 'suspend' for r in events)
        info['recovered'] = sum(r['event'] == 'recovered' for r in events)
        fallback = next((r['note'] for r in events if r['event'] == 'dqn_fallback'), '')
    verified = {r['task_id'] for r in checks if r['status'] == 'verified'
                and r['observed_asset_id'] == r['expected_asset_id']}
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
        action = detail = ''
        event = e['event']
        if event == 'scenario_blocked':
            active.add(json.loads(e['note'])['name'])
        if event == 'scenario_cleared':
            active.discard(json.loads(e['note'])['name'])
        if event == 'decision':
            data = json.loads(e['note'])
            action = data['action']
            fields = ('state', 'mask', 'q', 'inference_ms', 'bypass', 'shared_routes')
            detail = json.dumps({k: data[k] for k in fields if k in data}, separators=(',', ':'))
            if e['task_id'] != '-':
                requests.append(action)
                if active:
                    matched.append(action)
                if not triggers or float(e['sim_time']) < float(triggers[0]['sim_time']):
                    before += 1
        elif event.startswith('inspection_'):
            check = json.loads(e['note'])
            detail = f"{check['expected_asset_id']} / {check['observed_asset_id']}"
            if event == 'inspection_verified':
                order.append(e['task_id'])
        elif event in ('suspend', 'retry', 'dqn_fallback', 'nav_recovery'):
            detail = e['note']
        if event not in ('run_start', 'select', 'run_end'):
            timeline.append([e['sim_time'], e['task_id'], event, action, '+'.join(sorted(active)), detail])
    if scene == 'demo':
        issues.extend(demo_issues(timeline, info['strategy'] == 'dqn'))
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
        log.writerow(['trial', 'strategy', 'scene', 'sim_time', 'task', 'event', 'action', 'active', 'detail'])
        writer = None
        for folder in sorted({f.parent for f in root.rglob('run_*.csv')}):
            name = folder.name
            scene = name if name in SUPPORTED_SCENES else name.partition('_')[2].rpartition('_')[0]
            if scene not in SUPPORTED_SCENES:
                raise ValueError(f'unknown scene for {folder}')
            metrics, rows = summarize(folder, scene)
            trial = str(folder.relative_to(root))
            if writer is None:
                writer = csv.DictWriter(runs, fieldnames=['trial', *metrics], lineterminator='\n')
                writer.writeheader()
            writer.writerow(dict(trial=trial, **metrics))
            log.writerows([trial, metrics['strategy'], scene, *row] for row in rows)
        if writer is None:
            raise ValueError('no Gazebo event logs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    export(args.root, args.out)

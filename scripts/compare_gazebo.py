"""Pair complete runs by scene and repetition. Never silently drop a failed run."""
import argparse
import csv
from pathlib import Path
from statistics import mean

from summarize_scheduling import SCENES


def read(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    index = {}
    for row in rows:
        name = Path(row['trial']).name
        run = name.rsplit('_', 1)[-1] if name != row['scene'] else '1'
        key = row['scene'], run
        if key in index:
            raise ValueError(f'duplicate {key}: {path}')
        index[key] = row
    return index


def compare(before, after):
    for scene in SCENES:
        repeats = sorted({r for s, r in before.keys() | after.keys() if s == scene})
        for repeat in repeats or ['1']:
            a, b = before.get((scene, repeat)), after.get((scene, repeat))
            row = dict(scene=scene, repeat=repeat)
            for name, data in [('baseline', a), ('candidate', b)]:
                row[name+'_status'] = data['status'] if data else 'missing'
            for metric in ('duration', 'distance', 'switches'):
                row['baseline_'+metric] = a[metric] if a else ''
                row['candidate_'+metric] = b[metric] if b else ''
                row['delta_'+metric] = ''
                if row['baseline_status'] == row['candidate_status'] == 'ok':
                    row['delta_'+metric] = round(float(b[metric])-float(a[metric]), 3)
            yield row


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    rows = list(compare(read(args.baseline), read(args.candidate)))
    with args.out.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    complete = [r for r in rows if r['delta_duration'] != '']
    print(f'Valid pairs {len(complete)}/{len(rows)}')
    if complete:
        for metric in ('duration', 'distance', 'switches'):
            print(metric, *(round(mean(float(r[k+'_'+metric]) for r in complete), 3)
                            for k in ('baseline', 'candidate', 'delta')))

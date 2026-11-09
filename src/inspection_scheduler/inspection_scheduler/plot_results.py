import argparse
import glob
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


METRICS = [
    ('completed', 'Completed tasks'),
    ('duration', 'Duration (s)'),
    ('distance', 'Travel distance (m)'),
    ('switches', 'Task switches'),
    ('recovered', 'Recovered tasks'),
    ('blocked_events', 'Sustained blockage events'),
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--dir', required=True)
    parser.add_argument('--out', default='results.png')
    args = parser.parse_args()

    summaries = []
    for path in sorted(glob.glob(os.path.join(args.dir, '**', '*_summary.json'),
                                 recursive=True)):
        with open(path, 'r') as handle:
            data = json.load(handle)
        data['file'] = os.path.basename(path)
        data['tag'] = os.path.basename(os.path.dirname(path))
        summaries.append(data)
    summaries.sort(key=lambda item: item['tag'])
    if not summaries:
        raise SystemExit(f'no summary files in {args.dir}')

    labels = [f"{item['tag']}\n{item['strategy']}" for item in summaries]
    positions = np.arange(len(summaries))
    figure, axes = plt.subplots(2, 3, figsize=(15, 8))
    for index, (key, title) in enumerate(METRICS):
        axis = axes[index // 3][index % 3]
        values = [float(item.get(key, 0)) for item in summaries]
        colors = ['#4c72b0', '#dd8452', '#55a868', '#c44e52', '#8172b3']
        bars = axis.bar(positions, values,
                        color=[colors[i % len(colors)] for i in range(len(values))])
        axis.set_title(title)
        axis.set_xticks(positions)
        axis.set_xticklabels(labels, fontsize=7)
        for bar, value in zip(bars, values):
            axis.text(bar.get_x() + bar.get_width() / 2.0, value,
                      f'{value:.1f}', ha='center', va='bottom', fontsize=8)
    figure.suptitle('Inspection scheduling comparison')
    figure.tight_layout()
    figure.savefig(args.out, dpi=160)
    print(f'saved {args.out}')

    header = ['strategy', 'switching', 'selection', 'completed', 'total',
              'duration', 'distance', 'switches', 'recovered',
              'blocked_events']
    print(','.join(header))
    for item in summaries:
        print(','.join(str(item.get(key, '')) for key in header))


if __name__ == '__main__':
    main()

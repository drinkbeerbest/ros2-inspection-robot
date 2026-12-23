"""Render paired Gazebo durations as a standalone SVG, with no plotting dependency."""
import argparse
import csv
from html import escape
from math import ceil
from pathlib import Path

LABELS = dict(clear='通道畅通', crossing='快速横穿', maintenance='维修封门',
              partial_block='局部封堵', slow_crossing='慢速横穿', long_detour='宽挡板绕行',
              changing='中途停留', mixed='混合障碍')


def draw(rows):
    rows = [r for r in rows if r['delta_duration'] != '']
    if not rows:
        raise ValueError('No complete paired trials')
    height = 202 + 64*len(rows)
    limit = 50*ceil(max(float(r[key+'_duration']) for r in rows
                        for key in ('baseline', 'candidate'))/50)
    scale = 620./max(50, limit)
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="{height}" '
             f'viewBox="0 0 1000 {height}" role="img" aria-labelledby="title">',
             '<title id="title">Gazebo 四站巡检耗时对比</title>',
             '<rect width="100%" height="100%" fill="#ffffff"/>',
             '<g font-family="Noto Sans CJK SC,Microsoft YaHei,sans-serif" fill="#17283e">']

    def text(x, y, label, size=15, anchor='start', bold=400):
        parts.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
                     f'font-weight="{bold}">{escape(label)}</text>')

    text(34, 43, 'Gazebo 四站巡检耗时', 25, bold=700)
    text(34, 76, '单位为仿真秒，越短越好。差值为重训策略减去规则策略。', 15)
    styles = [('baseline', '#94a5ba', '原规则'), ('candidate', '#067c73', '重训 DQN')]
    for i, (_, color, legend) in enumerate(styles):
        x = 650 + 132*i
        parts.append(f'<rect x="{x}" y="58" width="22" height="14" rx="3" fill="{color}"/>')
        text(x+30, 71, legend)
    for tick in range(0, limit+1, 50):
        x = round(160+scale*tick, 2)
        text(x, 115, str(tick), 14, 'middle')
        parts.append(f'<path d="M{x} 125 V{height-70}" stroke="#dce5eb"/>')
    text(921, 115, '差值 / 秒', 14, 'middle')
    for i, row in enumerate(rows):
        y = 134+i*64
        label = LABELS[row['scene']]
        if row['repeat'] != '1':
            label += ' #'+row['repeat']
        text(34, y+26, label, 16)
        for j, (key, color, _) in enumerate(styles):
            seconds = float(row[key+'_duration'])
            width, top = round(seconds*scale, 2), y+20*j
            parts.append(f'<rect x="160" y="{top}" width="{width}" height="15" '
                         f'rx="3" fill="{color}"/>')
            text(width+168, top+13, f'{seconds:.1f}', 14)
        text(921, y+26, f"{float(row['delta_duration']):+.1f}", 16, 'middle', 600)
    text(34, height-26, '仅显示障碍按预期触发、四站扫码通过且未降级的配对记录。单次结果受仿真波动影响。', 14)
    return '\n'.join(parts+['</g>', '</svg>'])+'\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pairs', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    with args.pairs.open() as source:
        args.output.write_text(draw(csv.DictReader(source)), encoding='utf-8')

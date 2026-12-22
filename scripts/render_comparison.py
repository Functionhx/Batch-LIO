#!/usr/bin/env python3
"""Render an XY overlay and frame timings from a completed CPU comparison."""
import argparse
import json
from pathlib import Path

import numpy as np

from cpu_benchmark import ORIGINS
from evaluate_trajectory import associate, read_estimate, read_tum_truth


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('truth', type=Path)
    parser.add_argument('svg', type=Path)
    args = parser.parse_args()
    report = json.loads((args.run / 'summary.json').read_text())
    dataset = report['dataset']
    runs = {r['profile']: r for r in report['runs']}
    result = args.run / 'representative'
    transform = json.loads((result / 'trajectory.json').read_text())['se3_alignment']
    ts, xyz, _ = read_estimate(result / 'pos_log.txt', ORIGINS[dataset])
    gt, reference, _ = read_tum_truth(args.truth)
    i, j, _ = associate(ts, gt, .055)
    rotation = np.array(transform['rotation_row_major']).reshape(3, 3)
    xy = (xyz[i] @ rotation.T + transform['translation'])[:, :2]
    truth = reference[j, :2]
    both = np.vstack([truth, xy])
    scale = 294 / np.ptp(both, axis=0).max()
    center = (both.min(0) + both.max(0)) / 2

    def path(points):
        pairs = (points-center) * [scale, -scale] + [892, 197]
        return 'M' + ' '.join(f'{x:.1f},{y:.1f}' for x, y in pairs)

    def text(x, y, label, size=22, color='#ecf6ff', weight=600, anchor='start'):
        return (f'<text x="{x}" y="{y}" fill="{color}" font-size="{size}" '
                f'font-weight="{weight}" text-anchor="{anchor}">{label}</text>')

    label = {'hilti2021': 'HILTI 2021  /  UZH RUN 2', 'hilti2022': 'HILTI 2022  /  EXP 14',
             'tiers_ouster': 'TIERS  /  OUTDOOR ROAD'}[dataset]
    speed = runs['point']['mean_ms'] / runs['representative']['mean_ms']
    teal, gold, gray = '#5cecd4', '#ffb75f', '#9cb5d2'
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 430" width="1120" height="430" '
        'font-family="Inter,Segoe UI,Arial,sans-serif" role="img">',
        f'<title>{label} · CPU frame time and aligned XY trajectories</title>',
        '<defs><pattern id="grid" width="24" height="24" patternUnits="userSpaceOnUse">'
        '<circle cx="2" cy="2" r="1.1" fill="#26425e"/></pattern></defs>',
        '<rect width="1120" height="430" rx="20" fill="#081426"/>',
        '<rect x="690" y="20" width="405" height="350" fill="url(#grid)"/>',
        text(44, 60, label, 23, teal),
        text(42, 143, f'{speed:.1f}×', 74, '#ffffff', 800),
        text(231, 107, 'Representative map', 27),
        text(232, 141, 'vs. point-wise  /  CPU', 22, gray),
    ]
    for n, (key, title, color) in enumerate([('point', 'Point-wise', '#9cb5d2'),
                                             ('batch', 'Batch · 1 ms', '#459eff'),
                                             ('representative', 'Representative', teal)]):
        y = 209 + n * 60
        value = runs[key]['mean_ms']
        length = 257 * value / max(runs[k]['mean_ms'] for k in ['point','batch','representative'])
        svg.extend([text(44, y, title, 22),
                    f'<rect x="244" y="{y-18}" width="{length:.1f}" height="19" rx="5" fill="{color}"/>',
                    text(634, y, f'{value:.2f} ms', 23, color, 700, 'end')])
    svg.extend([text(44, 396, f"Mean frame time   /   {len(i)} matched poses   /   {report['rate']:g}× replay", 20, gray),
                f'<path d="{path(truth)}" fill="none" stroke="{gold}" stroke-width="6" opacity=".92"/>',
                f'<path d="{path(xy)}" fill="none" stroke="{teal}" stroke-width="3" stroke-linejoin="round"/>',
                f'<circle r="6" fill="#fff" stroke="#008e9c" stroke-width="3">'
                f'<animateMotion dur="12s" repeatCount="indefinite" path="{path(xy)}"/></circle>',
                text(724, 396, '━  Ground truth', 20, gold),
                text(914, 396, '━  Batch-LIO', 20, teal), '</svg>'])
    args.svg.write_text('\n'.join(svg) + '\n')


if __name__ == '__main__':
    main()

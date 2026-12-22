#!/usr/bin/env python3
"""Render a paired AGX Orin replay report from summary.json and the two tegrastats logs."""
import argparse
import csv
import json
import math
from pathlib import Path


def traces(folder):
    """Keep relative sample order and rail values, without exposing host time or file paths."""
    from jetson_soak import telemetry

    for label in ['solo', 'tensorrt']:
        log = folder / label / 'tegrastats.log'
        index = 0
        for line in log.read_text().splitlines():
            row = telemetry(line)
            if 'VDD_GPU_SOC_mW' not in row or 'tj_C' not in row:
                continue
            index += 1
            yield label, index, row['VDD_GPU_SOC_mW']['mean'], row['tj_C']['mean']


def draw(report, samples):
    colors = ['#63edd2', '#ffb36b']
    labels = ['LIO alone', 'LIO + TensorRT']
    modes = ['solo', 'tensorrt']
    powers = [[mw/1000 for label, _, mw, _ in samples if label == mode] for mode in modes]
    if min(map(len, powers)) < 2:
        raise ValueError('Both runs need a GPU + SoC power trace and TJ readings')
    limit = max(map(len, powers))
    ceiling = 5 * math.ceil(max(map(max, powers)) / 5)
    content = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 402" width="1120" height="402" '
        'font-family="Inter,Segoe UI,Arial,sans-serif" role="img">',
        '<title>Jetson · LiDAR odometry with and without TensorRT inference</title>',
        '<rect width="1120" height="402" rx="18" fill="#081426"/>',
    ]

    def text(x, y, value, size=20, color='#e7f0fa', weight=500, anchor='start'):
        content.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" '
                       f'font-weight="{weight}" text-anchor="{anchor}">{value}</text>')

    board = 'Jetson AGX Orin' if any(c.startswith('nvidia,p3701-')
                                      for c in report.get('compatible', [])) else 'Jetson'
    mode = 'CPU odometry' if report['profile'] == 'representative' else 'Shared GPU'
    dataset = report['solo']['reports'][0]['dataset']
    label = {'hilti2021': 'HILTI 2021', 'hilti2022': 'HILTI 2022',
             'tiers_ouster': 'TIERS OutdoorRoad'}[dataset]
    text(40, 55, board, 34, weight=700)
    text(40, 91, f'{label}   /   {mode}   /   1× replay', color='#a5bcd7')
    text(634, 56, 'GPU + SoC rail power', 25, weight=700)
    text(1074, 56, 'watts', color='#a5bcd7', anchor='end')
    for j in range(3):
        y = 109 + j*103
        content.append(f'<path d="M634 {y}H1074" stroke="#26405f" stroke-width="1.5"/>')
        text(622, y+6, f'{ceiling*(2-j)/2:g}', 17, '#acc3dc', anchor='end')
    for y, label in [(202, 'P95 odometry'), (259, 'Mean rail power'), (316, 'Peak TJ')]:
        text(40, y, label, 20, '#a5bcd7')
    for i, mode in enumerate(modes):
        data = report[mode]
        x = 290 + 177*i
        color = colors[i]
        text(x, 148, labels[i], 20, color, 700, 'middle')
        text(x, 202, f"{data['median_latency_ms'][1]:.1f} ms", 27, weight=700, anchor='middle')
        text(x, 259, f"{data['telemetry']['VDD_GPU_SOC_mW']['mean']/1000:.1f} W", 27,
             weight=700, anchor='middle')
        text(x, 316, f"{data['telemetry']['tj_C']['max']:.1f} °C", 27, weight=700, anchor='middle')
        points = ' '.join(f'{634+440*j/(limit-1):.1f},{315-206*p/ceiling:.1f}'
                          for j, p in enumerate(powers[i]))
        content.append(f'<polyline points="{points}" fill="none" stroke="{color}" '
                       'stroke-width="2.5" stroke-linejoin="round"/>')
    text(40, 374, 'LiDAR callback to odometry publication', 18, '#a5bcd7')
    text(634, 353, 'Start', 17, '#a5bcd7')
    text(1074, 353, f'{limit} samples   /   1 Hz', 17, '#a5bcd7', anchor='end')
    return '\n'.join(content+['</svg>']) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Paired run directory or exported report')
    parser.add_argument('svg', type=Path)
    parser.add_argument('--export-trace', type=Path, help='Optional anonymized CSV for this board')
    args = parser.parse_args()
    report = json.loads((args.folder / 'summary.json').read_text())
    trace = args.folder / 'samples.csv'
    if trace.is_file():
        with trace.open() as stream:
            reader = csv.reader(stream)
            next(reader)
            samples = [(key, int(i), float(mw), float(tj)) for key, i, mw, tj in reader]
    else:
        samples = list(traces(args.folder))
    if args.export_trace:
        with args.export_trace.open('w', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(['mode', 'sample', 'VDD_GPU_SOC_mW', 'tj_C'])
            writer.writerows(samples)
    args.svg.write_text(draw(report, samples))


if __name__ == '__main__':
    main()

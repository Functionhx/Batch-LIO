#!/usr/bin/env python3
"""Compare sustained ROS 2 replays on a Jetson with and without TensorRT load."""
import argparse
import json
from pathlib import Path
import platform
import re
import shutil
import statistics
import subprocess
import sys
import time
import threading


def telemetry(text):
    """Keep rail names distinct. A frequency change alone does not prove throttling."""
    samples = {}

    def add(key, value):
        samples.setdefault(key, []).append(float(value))

    for line in text.splitlines():
        for rail, mw in re.findall(r'([\w-]+)\s+(\d+)\s*mW\s*/', line):
            add(rail + '_mW', mw)
        for sensor, temp in re.findall(r'([\w-]+)@(-?[\d.]+)C', line):
            add(sensor + '_C', temp)
        ram = re.search(r'RAM\s+(\d+)/\d+MB', line)
        if ram:
            add('RAM_MB', ram[1])
        gpu = re.search(r'GR3D_FREQ\s+(\d+)%(?:@\[?([\d,]+))?', line)
        if gpu:
            add('gpu_pct', gpu[1])
            if gpu[2]:
                for index, freq in enumerate(gpu[2].split(',')):
                    if freq:
                        add(f'gpu{index}_MHz', freq)
        cpu = re.search(r'CPU\s+\[([^]]+)\]', line)
        if cpu:
            for index, core in enumerate(cpu[1].split(',')):
                if '@' in core:
                    add(f'cpu{index}_MHz', core.split('@')[-1])
    return {k: dict(min=min(v), mean=statistics.mean(v), max=max(v), samples=len(v))
            for k, v in samples.items()}


def counters():
    samples = {}
    for path in Path('/sys/class/hwmon').glob('hwmon*/oc*_event_cnt'):
        try:
            samples[str(path)] = int(path.read_text())
        except (OSError, ValueError):
            pass
    return samples


def sample_cooling(done, observations, clocks):
    # Only record exposed CPU/GPU thermal cooling devices. A missing device
    # means there is no direct evidence, not zero throttling.
    devices = {}
    for path in Path('/sys/class/thermal').glob('cooling_device*'):
        try:
            kind = (path / 'type').read_text().strip()
            if re.search('cpu|gpu|throt', kind, flags=re.I):
                devices[path] = path.name + ':' + kind
        except OSError:
            pass
    # Some JetPack releases show GPU utilization without the clock in tegrastats.
    gpu_clocks = list(Path('/sys/class/devfreq').glob('*gpu*/cur_freq'))
    while not done.is_set():
        for path in gpu_clocks:
            try:
                frequency = int(path.read_text()) / 1e6
            except (OSError, ValueError):
                continue
            entry = clocks.setdefault(path.parent.name, {'samples': 0, 'min': frequency,
                                                        'max': frequency})
            entry['samples'] += 1
            entry['min'] = min(entry['min'], frequency)
            entry['max'] = max(entry['max'], frequency)
        for path, label in devices.items():
            try:
                state = int((path / 'cur_state').read_text())
            except (OSError, ValueError):
                continue
            entry = observations.setdefault(label, {'samples': 0, 'active': 0, 'max_state': 0})
            entry['samples'] += 1
            entry['active'] += int(state > 0)
            entry['max_state'] = max(entry['max_state'], state)
        done.wait(1)


def stop(process):
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def measure(args, concurrent):
    folder = args.out / ('tensorrt' if concurrent else 'solo')
    folder.mkdir()
    raw = folder / 'tegrastats.log'
    monitor = sampler = load = None
    cooling, clocks = {}, {}
    done = threading.Event()
    runs = []
    try:
        with (folder / 'trtexec.log').open('w') as output:
            if concurrent:
                # The engine must cover all replays. trtexec uses synthetic inputs.
                load = subprocess.Popen(['stdbuf', '-oL', args.trtexec, '--loadEngine=' + str(args.engine),
                                         '--duration=' + str(args.rounds * 240 + 120),
                                         '--iterations=1', *args.trt_arg],
                                        stdout=output, stderr=subprocess.STDOUT)
                deadline = time.monotonic() + args.warmup + 90
                while True:
                    if load.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError('No TensorRT inference start marker. Inspect trtexec.log.')
                    if 'Starting inference' in (folder / 'trtexec.log').read_text(errors='replace'):
                        break
                    time.sleep(.5)
                time.sleep(args.warmup)
            # Compare identical intervals, excluding engine loading and warmup.
            before = counters()
            monitor = subprocess.Popen(['tegrastats', '--interval', '1000', '--logfile', str(raw)])
            sampler = threading.Thread(target=sample_cooling, args=(done, cooling, clocks), daemon=True)
            sampler.start()
            started = time.monotonic()
            for index in range(args.rounds):
                if monitor.poll() is not None or (load and load.poll() is not None):
                    raise RuntimeError('Telemetry or TensorRT stopped before replay')
                dest = folder / str(index)
                subprocess.run([sys.executable, Path(__file__).with_name('cpu_benchmark.py'),
                                args.dataset, args.bag, args.truth, dest,
                                '--profiles', args.profile,
                                *(['--cuda-min-points', str(args.cuda_min_points)]
                                  if args.cuda_min_points else [])], check=True)
                if monitor.poll() is not None or (load and load.poll() is not None):
                    raise RuntimeError('Telemetry or TensorRT stopped during replay')
                report = json.loads((dest / 'summary.json').read_text())
                run = report['runs'][0]
                if args.profile.startswith('cuda') and not run['map_counters'].get('gpu_batches'):
                    raise RuntimeError('No GPU work in this replay. Choose a lower dispatch threshold.')
                runs.append(report)
            seconds = time.monotonic() - started
    finally:
        done.set()
        if sampler is not None:
            sampler.join(timeout=3)
        stop(load)
        stop(monitor)
    values = telemetry(raw.read_text())
    if not any(k.endswith('_mW') for k in values) or not any(k.endswith('_C') for k in values):
        raise RuntimeError('Missing board telemetry. Check access to sensors in the container.')
    after = counters()
    return dict(elapsed_s=seconds, telemetry=values, reports=runs, cooling=cooling,
                gpu_clocks_mhz=clocks,
                overcurrent_events={k: after[k]-v for k, v in before.items() if k in after})


def identify_board(tree=Path('/proc/device-tree'), mounted=Path('/run/jetson')):
    """Identify the module even when the carrier replaces the model string."""
    for base in (tree, mounted):
        model = base / 'model'
        if not model.is_file():
            continue
        name = model.read_text().strip('\0\n')
        path = base / 'compatible'
        compatible = path.read_text().strip('\0\n').split('\0') if path.is_file() else []
        # P3701 is the Jetson AGX Orin module. A carrier may omit 'Jetson'
        # from the model even though the DT identifies the module and SoC.
        if 'jetson' in name.lower() or ('nvidia,tegra234' in compatible and
                any(c.startswith('nvidia,p3701-') for c in compatible)):
            return name, compatible
    raise ValueError('Expected a supported Jetson device tree')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', choices=['hilti2021', 'hilti2022', 'tiers_ouster'])
    parser.add_argument('bag', type=Path)
    parser.add_argument('truth', type=Path)
    parser.add_argument('engine', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--rounds', type=int, default=5)
    parser.add_argument('--profile', choices=['cuda', 'cuda_mixed', 'cuda_forced', 'representative'],
                        default='cuda_mixed')
    parser.add_argument('--cuda-min-points', type=int)
    parser.add_argument('--trtexec', default='trtexec')
    parser.add_argument('--trt-arg', action='append', default=[])
    parser.add_argument('--warmup', type=int, default=10)
    args = parser.parse_args()
    if platform.machine() != 'aarch64':
        parser.error('Run this test on a Jetson with its device tree visible')
    try:
        model, compatible = identify_board()
    except ValueError as exc:
        parser.error(str(exc))
    if args.cuda_min_points is not None and (args.cuda_min_points < 1 or args.profile != 'cuda'):
        parser.error('Use a positive threshold with --profile cuda')
    if args.rounds < 1 or args.warmup < 1 or not args.engine.is_file():
        parser.error('Provide a readable TensorRT engine and positive rounds and warmup')
    for binary in ('tegrastats', args.trtexec):
        if not shutil.which(binary):
            parser.error(f'Missing executable {binary}')
    args.out.mkdir(parents=True, exist_ok=False)
    result = dict(board=model, compatible=compatible, profile=args.profile, rounds=args.rounds,
                  engine=args.engine.name, cpu_arch=platform.machine(),
                  toolkit=subprocess.check_output(['nvcc', '--version'], text=True).strip())
    release = Path('/etc/nv_tegra_release')
    if release.exists():
        result['l4t'] = release.read_text().strip()
    for label, concurrent in [('solo', False), ('tensorrt', True)]:
        result[label] = measure(args, concurrent)
    reports = result['solo']['reports'] + result['tensorrt']['reports']
    if any(r['runs'][0]['initialization'] != reports[0]['runs'][0]['initialization']
           for r in reports[1:]):
        raise RuntimeError('Different IMU initialization across replays')
    if len({r['timestamps_sha256'] for r in reports}) != 1:
        raise RuntimeError('Different trajectory timestamps across replays')
    for label in ('solo', 'tensorrt'):
        rows = [r['runs'][0] for r in result[label]['reports']]
        result[label]['median_latency_ms'] = [statistics.median(values)
                                              for values in zip(*(r['lidar_to_odom_ms'] for r in rows))]
        result[label]['peak_rss_mib'] = max(r['rss_mib'] for r in rows)
    (args.out / 'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()

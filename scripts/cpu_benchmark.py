#!/usr/bin/env python3
"""Run a CPU comparison on a converted bag in an isolated ROS 2 container."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rosbag2_interfaces.srv import Resume
import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config'
MAPPER = Path(get_package_prefix('batch_lio')) / 'lib/batch_lio/batchlio_mapping'
PROFILES = {
    'point': ['batch_dt:=0.0'],
    'batch': ['batch_dt:=0.001'],
    'uncached': ['batch_dt:=0.001', 'mapping.ivox_reuse_candidates:=false'],
    'poll': ['batch_dt:=0.001', 'event_driven:=false'],
    'serial': ['batch_dt:=0.0002'],
    'omp': ['batch_dt:=0.001', 'batch_omp:=true', 'batch_omp_threads:=2'],
    'information': ['batch_dt:=0.001', 'batch_information_update:=true'],
    'representative': ['batch_dt:=0.001', 'map_backend:=representative_cpu',
                       'representative_prune_radius:=150.0', 'representative_prune_interval:=50'],
}
# Unix timestamp of the first LiDAR scan in each specific cut.
ORIGINS = {'hilti2021': 1630577757.399122953, 'hilti2022': 1649764528.063481092,
           'tiers_ouster': 1747409916.979967117}


def stop(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
        raise


def resume(node, player, mapper, topics):
    client = node.create_client(Resume, '/rosbag2_player/resume')
    try:
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if mapper.poll() is not None or player.poll() is not None:
                raise RuntimeError('Early mapper or player exit. Inspect node.log and play.log.')
            if client.service_is_ready() and all(
                    node.count_publishers(t) and node.count_subscribers(t) for t in topics):
                # Let reliable DDS endpoints finish matching before the first sample.
                time.sleep(1)
                future = client.call_async(Resume.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                if future.done() and future.result() is not None:
                    return
                break
            rclpy.spin_once(node, timeout_sec=.1)
        raise RuntimeError(f'Cannot resume playback for {topics}')
    finally:
        node.destroy_client(client)


def resources(pid):
    proc = Path('/proc') / str(pid)
    fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    seconds = (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')
    hwm = int(re.search(r'VmHWM:\s+(\d+)', (proc / 'status').read_text())[1])
    return seconds, hwm / 1024


def run(node, args, name, out):
    out.mkdir(parents=True, exist_ok=False)
    config = CONFIG / f'benchmark_{args.dataset}.yaml'
    common = yaml.safe_load(config.read_text())['/**']['ros__parameters']['common']
    topics = [common['lid_topic'], common['imu_topic']]
    cmd = [MAPPER, '--ros-args', '--params-file', config, '-p', f'log_directory:={out}']
    for param in PROFILES[name]:
        cmd.extend(['-p', param])
    replay = ['ros2', 'bag', 'play', args.bag, '--rate', str(args.rate),
              '--start-paused', '--disable-keyboard-controls', '--topics', *topics,
              '--qos-profile-overrides-path', CONFIG / 'benchmark_playback_qos.yaml',
              '--wait-for-all-acked', '10000']
    with (out / 'node.log').open('w') as log, (out / 'play.log').open('w') as play_log:
        mapper = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        player = None
        try:
            player = subprocess.Popen(replay, stdout=play_log, stderr=subprocess.STDOUT)
            resume(node, player, mapper, topics)
            cpu_start, _ = resources(mapper.pid)
            start = time.monotonic()
            deadline = start + 30 + 120 / args.rate
            while player.poll() is None:
                if mapper.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f'Mapper exited or playback timed out in {out}')
                time.sleep(.05)
            if player.returncode:
                raise RuntimeError(f'Playback failed in {out}')
            time.sleep(1)
            cpu_end, rss = resources(mapper.pid)
            elapsed = time.monotonic() - start
        finally:
            try:
                stop(player)
            finally:
                stop(mapper)
    if mapper.returncode:
        raise RuntimeError(f'Mapper exited with {mapper.returncode}')
    text = (out / 'node.log').read_text()
    profile = next(line for line in text.splitlines() if 'tag=final stage=frame_total ' in line)
    fields = dict(re.findall(r'(\w+)=([\d.]+)', profile))
    latency = next(line for line in text.splitlines() if 'tag=final stage=lidar_to_odom ' in line)
    times = dict(re.findall(r'(\w+)=([\d.]+)', latency))
    if times['count'] != fields['count']:
        raise RuntimeError('Inconsistent odometry and frame counts')
    trajectory = out / 'pos_log.txt'
    with (out / 'evaluation.log').open('w') as log:
        subprocess.run([sys.executable, ROOT / 'scripts/evaluate_trajectory.py', trajectory,
                        args.truth, '--est-time-origin', str(ORIGINS[args.dataset]),
                        '--json', out / 'trajectory.json'], check=True, stdout=log)
    metrics = json.loads((out / 'trajectory.json').read_text())
    count = int(fields['count'])
    if metrics['estimate_poses'] != count or metrics['matched_poses'] < .9 * count:
        raise RuntimeError(f'Insufficient ground truth matches in {out}')
    result = dict(profile=name, parameters=PROFILES[name], frames=count,
                  matched=metrics['matched_poses'], cpu_pct=round(100 * (cpu_end-cpu_start)/elapsed, 2),
                  rss_mib=round(rss, 2), ate_m=metrics['ate_translation_m']['rmse'],
                  rpe_1s_m=metrics['rpe_translation_m_1s']['rmse'],
                  **{key: float(fields[key]) for key in ('mean_ms','p50_ms','p95_ms','p99_ms')})
    result['lidar_to_odom_ms'] = [float(times[k]) for k in ('p50_ms', 'p95_ms', 'p99_ms')]
    print(json.dumps(result, allow_nan=False), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', choices=ORIGINS)
    parser.add_argument('bag', type=Path)
    parser.add_argument('truth', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--rate', type=float, default=1)
    parser.add_argument('--profiles', nargs='+', choices=PROFILES,
                        default=['point', 'batch', 'representative'])
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0 or not args.truth.is_file():
        parser.error('Provide a positive playback rate and a readable trajectory')
    args.output = args.output.resolve()
    report = dict(dataset=args.dataset, rate=args.rate, ros=os.environ['ROS_DISTRO'],
                  mapper_sha256=hashlib.sha256(MAPPER.read_bytes()).hexdigest(), runs=[])
    rclpy.init()
    node = rclpy.create_node('batch_lio_replay')
    try:
        for name in args.profiles:
            report['runs'].append(run(node, args, name, args.output / name))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    # Match individual frames as well as counts. Equal counts may hide drops
    # on different parts of the trajectory.
    def timestamps(profile):
        log = args.output / profile / 'pos_log.txt'
        return [line.split()[0] for line in log.read_text().splitlines() if line.strip()]

    reference = timestamps(args.profiles[0])
    if any(timestamps(name) != reference for name in args.profiles[1:]):
        raise RuntimeError('Frame timestamps differ. Check playback before comparing speeds.')
    (args.output / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()

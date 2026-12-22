#!/usr/bin/env python3
"""Evaluate a Batch-LIO pos_log trajectory against timestamped 6-DoF truth.

The estimate log uses seconds relative to the first LiDAR frame, so pass that
frame's Unix timestamp with ``--est-time-origin``.  Both trajectories are
associated by time and aligned with one rigid SE(3) transform (no scale).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read_estimate(path: Path, time_origin: float) -> tuple[np.ndarray, np.ndarray, Rotation]:
    rows: list[list[float]] = []
    for line in path.read_text().splitlines():
        fields = line.split()
        if len(fields) < 7:
            continue
        try:
            rows.append([float(value) for value in fields[:7]])
        except ValueError:
            continue
    if not rows:
        raise ValueError(f"no estimate poses found in {path}")
    data = np.asarray(rows, dtype=np.float64)
    return data[:, 0] + time_origin, data[:, 4:7], Rotation.from_euler("xyz", data[:, 1:4])


def read_tum_truth(path: Path) -> tuple[np.ndarray, np.ndarray, Rotation]:
    rows: list[list[float]] = []
    for line in path.read_text().splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        fields = line.split()
        if len(fields) < 8:
            continue
        try:
            rows.append([float(value) for value in fields[:8]])
        except ValueError:
            continue
    if not rows:
        raise ValueError(f"no ground-truth poses found in {path}")
    data = np.asarray(rows, dtype=np.float64)
    order = np.argsort(data[:, 0], kind="stable")
    data = data[order]
    return data[:, 0], data[:, 1:4], Rotation.from_quat(data[:, 4:8])


def associate(
    estimate_time: np.ndarray,
    truth_time: np.ndarray,
    max_difference: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    truth_indices = np.searchsorted(truth_time, estimate_time)
    estimate_out: list[int] = []
    truth_out: list[int] = []
    differences: list[float] = []
    previous_truth = -1
    for estimate_index, right in enumerate(truth_indices):
        candidates = []
        if right < len(truth_time):
            candidates.append(int(right))
        if right > 0:
            candidates.append(int(right - 1))
        if not candidates:
            continue
        truth_index = min(candidates, key=lambda index: abs(truth_time[index] - estimate_time[estimate_index]))
        difference = abs(truth_time[truth_index] - estimate_time[estimate_index])
        if difference <= max_difference and truth_index != previous_truth:
            estimate_out.append(estimate_index)
            truth_out.append(truth_index)
            differences.append(difference)
            previous_truth = truth_index
    return (
        np.asarray(estimate_out, dtype=np.int64),
        np.asarray(truth_out, dtype=np.int64),
        np.asarray(differences, dtype=np.float64),
    )


def rigid_alignment(source: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    left, _, right_t = np.linalg.svd(covariance)
    rotation = right_t.T @ left.T
    if np.linalg.det(rotation) < 0.0:
        right_t[-1, :] *= -1.0
        rotation = right_t.T @ left.T
    translation = target_center - rotation @ source_center
    return rotation, translation


def statistics(values: np.ndarray) -> dict[str, float]:
    if values.size == 0:
        return {key: 0.0 for key in ("rmse", "mean", "median", "p95", "max")}
    return {
        "rmse": float(np.sqrt(np.mean(values * values))),
        "mean": float(np.mean(values)),
        "median": float(np.median(values)),
        "p95": float(np.percentile(values, 95)),
        "max": float(np.max(values)),
    }


def rotation_angle_degrees(matrices: np.ndarray) -> np.ndarray:
    return np.degrees(Rotation.from_matrix(matrices).magnitude())


def relative_pose_errors(
    timestamps: np.ndarray,
    estimate_position: np.ndarray,
    estimate_rotation: np.ndarray,
    truth_position: np.ndarray,
    truth_rotation: np.ndarray,
    delta_seconds: float,
) -> tuple[np.ndarray, np.ndarray]:
    translation_errors: list[float] = []
    rotation_errors: list[float] = []
    if len(timestamps) < 2:
        return np.asarray(translation_errors), np.asarray(rotation_errors)
    typical_step = float(np.median(np.diff(timestamps)))
    tolerance = max(0.05, typical_step * 0.6)
    for first, timestamp in enumerate(timestamps):
        target = timestamp + delta_seconds
        second = int(np.searchsorted(timestamps, target))
        candidates = [index for index in (second - 1, second) if first < index < len(timestamps)]
        if not candidates:
            continue
        second = min(candidates, key=lambda index: abs(timestamps[index] - target))
        if abs(timestamps[second] - target) > tolerance:
            continue

        estimate_relative_rotation = estimate_rotation[first].T @ estimate_rotation[second]
        truth_relative_rotation = truth_rotation[first].T @ truth_rotation[second]
        estimate_relative_translation = estimate_rotation[first].T @ (
            estimate_position[second] - estimate_position[first]
        )
        truth_relative_translation = truth_rotation[first].T @ (
            truth_position[second] - truth_position[first]
        )
        translation_errors.append(float(np.linalg.norm(estimate_relative_translation - truth_relative_translation)))
        rotation_error = truth_relative_rotation.T @ estimate_relative_rotation
        rotation_errors.append(float(rotation_angle_degrees(rotation_error[None, :, :])[0]))
    return np.asarray(translation_errors), np.asarray(rotation_errors)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estimate", type=Path, help="Batch-LIO Log/pos_log.txt")
    parser.add_argument("truth", type=Path, help="TUM: timestamp tx ty tz qx qy qz qw")
    parser.add_argument("--est-time-origin", type=float, required=True)
    parser.add_argument("--max-time-diff", type=float, default=0.055)
    parser.add_argument("--delta-seconds", type=float, default=1.0)
    parser.add_argument("--skip-start", type=float, default=0.0)
    parser.add_argument("--json", type=Path, dest="json_path")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    estimate_time, estimate_position, estimate_rotation_object = read_estimate(
        args.estimate, args.est_time_origin
    )
    truth_time, truth_position, truth_rotation_object = read_tum_truth(args.truth)
    if not (np.isfinite(args.delta_seconds) and args.delta_seconds > 0 and
            np.isfinite(args.max_time_diff) and args.max_time_diff >= 0):
        raise ValueError("Invalid timestamp tolerance or RPE interval")
    if (not np.all(np.isfinite(estimate_time)) or not np.all(np.diff(estimate_time) > 0)
            or not np.all(np.isfinite(truth_time))):
        raise ValueError("Expected finite timestamps and an increasing estimate timeline")
    if args.skip_start > 0.0:
        keep = estimate_time >= estimate_time[0] + args.skip_start
        estimate_time = estimate_time[keep]
        estimate_position = estimate_position[keep]
        estimate_rotation_object = estimate_rotation_object[keep]

    estimate_indices, truth_indices, time_differences = associate(
        estimate_time, truth_time, args.max_time_diff
    )
    if len(estimate_indices) < 3:
        raise ValueError(f"only {len(estimate_indices)} timestamp matches")

    matched_time = estimate_time[estimate_indices]
    estimate_position = estimate_position[estimate_indices]
    truth_position = truth_position[truth_indices]
    estimate_rotation = estimate_rotation_object[estimate_indices].as_matrix()
    truth_rotation = truth_rotation_object[truth_indices].as_matrix()

    alignment_rotation, alignment_translation = rigid_alignment(estimate_position, truth_position)
    estimate_position = (alignment_rotation @ estimate_position.T).T + alignment_translation
    estimate_rotation = alignment_rotation[None, :, :] @ estimate_rotation

    absolute_translation = np.linalg.norm(estimate_position - truth_position, axis=1)
    absolute_rotation = rotation_angle_degrees(
        np.transpose(truth_rotation, (0, 2, 1)) @ estimate_rotation
    )
    relative_translation, relative_rotation = relative_pose_errors(
        matched_time,
        estimate_position,
        estimate_rotation,
        truth_position,
        truth_rotation,
        args.delta_seconds,
    )
    if not len(relative_translation):
        raise ValueError("No pose pairs match the requested RPE interval")
    path_length = float(np.linalg.norm(np.diff(truth_position, axis=0), axis=1).sum())
    result = {
        "estimate_poses": int(len(estimate_time)),
        "matched_poses": int(len(estimate_indices)),
        "matched_duration_s": float(matched_time[-1] - matched_time[0]),
        "matched_truth_path_m": path_length,
        "timestamp_error_s": statistics(time_differences),
        "ate_translation_m": statistics(absolute_translation),
        "ate_rotation_deg": statistics(absolute_rotation),
        f"rpe_translation_m_{args.delta_seconds:g}s": statistics(relative_translation),
        f"rpe_rotation_deg_{args.delta_seconds:g}s": statistics(relative_rotation),
        "rpe_pairs": int(len(relative_translation)),
        "se3_alignment": {
            "rotation_row_major": alignment_rotation.reshape(-1).tolist(),
            "translation": alignment_translation.tolist(),
        },
    }
    output = json.dumps(result, indent=2, sort_keys=True, allow_nan=False)
    print(output)
    if args.json_path:
        args.json_path.parent.mkdir(parents=True, exist_ok=True)
        args.json_path.write_text(output + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

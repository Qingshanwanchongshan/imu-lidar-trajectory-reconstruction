#!/usr/bin/env python3
"""Offline IMU six-face and LiDAR normal-distance calibration (stdlib only).

Examples:
    python tools/calibrate.py imu-six-face --input imu.csv --output imu.json
    python tools/calibrate.py lidar-range --input ranges.csv --output ranges.json

IMU face labels describe the *measured specific-force direction*: +x means
stationary with +g along the sensor's x axis. Acceleration inputs retain gravity.
LiDAR inputs must both be distances along the same target-plane normal; a ray's
slant range must not be mixed with the normal distance.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Any


GRAVITY = 9.80665
FACES = ("+x", "-x", "+y", "-y", "+z", "-z")
IMU_COLUMNS = ("face", "t_s", "ax_m_s2", "ay_m_s2", "az_m_s2",
               "gx_rad_s", "gy_rad_s", "gz_rad_s")
MIN_FACE_SAMPLES = 20
MIN_FACE_DURATION_S = 1.0
MAX_ACCEL_VECTOR_STD = 0.15  # sqrt(sum of per-axis sample variances), m/s^2
MAX_GYRO_VECTOR_STD = 0.01   # same statistic, rad/s
MAX_FACE_MEAN_ERROR_G = 0.15
MAX_POSE_TILT_DEG = 3.0  # engineering pose screening, not a sensor accuracy specification


class CalibrationError(ValueError):
    """Input cannot support the requested calibration."""


def _read_csv(path: Path, required: tuple[str, ...]) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        headers = reader.fieldnames or []
        if len(set(headers)) != len(headers):
            raise CalibrationError("CSV has duplicate column names.")
        missing = set(required).difference(headers)
        if missing:
            raise CalibrationError("Missing CSV columns: " + ", ".join(sorted(missing)))
        for row in reader:
            line = reader.line_num
            if None in row:
                raise CalibrationError(f"CSV line {line}: too many fields.")
            record: dict[str, Any] = {"line": line}
            for key in required:
                value = row.get(key)
                if value is None or not value.strip():
                    raise CalibrationError(f"CSV line {line}: missing {key}.")
                if key == "face":
                    record[key] = value.strip().lower()
                    continue
                try:
                    number = float(value)
                except ValueError as exc:
                    raise CalibrationError(f"CSV line {line}: {key} is not numeric.") from exc
                if not math.isfinite(number):
                    raise CalibrationError(f"CSV line {line}: {key} must be finite.")
                record[key] = number
            rows.append(record)
    if not rows:
        raise CalibrationError("CSV contains no data rows.")
    return rows


def _norm(values: list[float]) -> float:
    return math.hypot(*values)


def _axis_stats(rows: list[dict[str, Any]], keys: tuple[str, ...]) -> dict[str, Any]:
    means = [statistics.mean(row[key] for row in rows) for key in keys]
    stds = [statistics.stdev(row[key] for row in rows) for key in keys]
    return {"mean": means, "sample_std": stds, "vector_std": _norm(stds)}


def calibrate_imu(path: Path, gravity: float = GRAVITY,
                  allow_batched_timestamps: bool = False,
                  max_pose_tilt_deg: float = MAX_POSE_TILT_DEG,
                  accel_scale_min: float | None = None,
                  accel_scale_max: float | None = None) -> dict[str, Any]:
    """Estimate independent accelerometer scale/bias and constant gyro bias."""
    if not math.isfinite(gravity) or gravity <= 0:
        raise CalibrationError("Gravity must be a finite positive value in m/s^2.")
    if not isinstance(allow_batched_timestamps, bool):
        raise CalibrationError("allow_batched_timestamps must be a boolean.")
    if not math.isfinite(max_pose_tilt_deg) or not 0 < max_pose_tilt_deg < 90:
        raise CalibrationError("max-pose-tilt-deg must be finite and between 0 and 90 degrees.")
    for name, limit in (("accel-scale-min", accel_scale_min), ("accel-scale-max", accel_scale_max)):
        if limit is not None and (not math.isfinite(limit) or limit <= 0):
            raise CalibrationError(f"{name} must be a finite positive value when supplied.")
    if (accel_scale_min is not None and accel_scale_max is not None
            and accel_scale_min > accel_scale_max):
        raise CalibrationError("accel-scale-min must not exceed accel-scale-max.")
    rows = _read_csv(path, IMU_COLUMNS)
    grouped: dict[str, list[dict[str, Any]]] = {face: [] for face in FACES}
    for row in rows:
        if row["face"] not in grouped:
            raise CalibrationError(f"CSV line {row['line']}: invalid face {row['face']!r}.")
        grouped[row["face"]].append(row)
    missing = [face for face, group in grouped.items() if not group]
    if missing:
        raise CalibrationError("Missing IMU faces: " + ", ".join(missing))

    accel_keys = ("ax_m_s2", "ay_m_s2", "az_m_s2")
    gyro_keys = ("gx_rad_s", "gy_rad_s", "gz_rad_s")
    face_stats: dict[str, Any] = {}
    for face, group in grouped.items():
        if len(group) < MIN_FACE_SAMPLES:
            raise CalibrationError(f"Face {face}: need at least {MIN_FACE_SAMPLES} samples.")
        times = [row["t_s"] for row in group]
        if allow_batched_timestamps and any(b < a for a, b in zip(times, times[1:])):
            raise CalibrationError(f"Face {face}: batched receive t_s must not move backwards.")
        if not allow_batched_timestamps and any(b <= a for a, b in zip(times, times[1:])):
            raise CalibrationError(f"Face {face}: t_s must strictly increase within each face.")
        duration = times[-1] - times[0]
        if duration < MIN_FACE_DURATION_S:
            raise CalibrationError(f"Face {face}: stationary segment must span at least {MIN_FACE_DURATION_S} s.")
        accel = _axis_stats(group, accel_keys)
        gyro = _axis_stats(group, gyro_keys)
        if accel["vector_std"] > MAX_ACCEL_VECTOR_STD:
            raise CalibrationError(f"Face {face}: acceleration is not sufficiently stationary "
                                   f"(vector std {accel['vector_std']:.6g} > {MAX_ACCEL_VECTOR_STD} m/s^2).")
        if gyro["vector_std"] > MAX_GYRO_VECTOR_STD:
            raise CalibrationError(f"Face {face}: angular rate is not sufficiently stationary "
                                   f"(vector std {gyro['vector_std']:.6g} > {MAX_GYRO_VECTOR_STD} rad/s).")
        face_stats[face] = {"samples": len(group), "duration_s": duration,
                            "distinct_timestamp_count": len(set(times)),
                            "duplicate_timestamp_count": len(times) - len(set(times)),
                            "accel_m_s2": accel, "gyro_rad_s": gyro}

    accel_bias: list[float] = []
    accel_scale: list[float] = []
    for axis, name in enumerate("xyz"):
        pos = face_stats["+" + name]["accel_m_s2"]["mean"][axis]
        neg = face_stats["-" + name]["accel_m_s2"]["mean"][axis]
        bias = (pos + neg) / 2
        scale = (pos - neg) / (2 * gravity)
        if not math.isfinite(scale) or scale <= 1e-9:
            raise CalibrationError(f"Axis {name}: invalid scale; check face labels, units and orientation.")
        if ((accel_scale_min is not None and scale < accel_scale_min)
                or (accel_scale_max is not None and scale > accel_scale_max)):
            raise CalibrationError(f"Axis {name}: fitted accelerometer scale {scale:.6g} is outside "
                                   "the explicitly requested scale bounds; check units and pose.")
        accel_bias.append(bias)
        accel_scale.append(scale)

    face_errors = []
    face_tilts = []
    for face, group in grouped.items():
        mean = face_stats[face]["accel_m_s2"]["mean"]
        corrected = [(mean[i] - accel_bias[i]) / accel_scale[i] for i in range(3)]
        expected = [0.0, 0.0, 0.0]
        expected["xyz".index(face[1])] = gravity if face[0] == "+" else -gravity
        error = _norm([corrected[i] - expected[i] for i in range(3)])
        if error > MAX_FACE_MEAN_ERROR_G * gravity:
            raise CalibrationError(f"Face {face}: corrected mean does not match its gravity direction "
                                   f"(error {error:.6g} m/s^2); check pose, units or cross-axis errors.")
        aligned_axis = "xyz".index(face[1])
        signed_aligned = corrected[aligned_axis] * (1 if face[0] == "+" else -1)
        tangent = _norm([value for index, value in enumerate(corrected) if index != aligned_axis])
        tilt = math.degrees(math.atan2(tangent, signed_aligned))
        if tilt > max_pose_tilt_deg:
            raise CalibrationError(f"Face {face}: estimated gravity direction tilt {tilt:.6g} deg "
                                   f"exceeds the engineering pose limit {max_pose_tilt_deg:.6g} deg; "
                                   "reposition the fixture or investigate cross-axis errors.")
        face_stats[face]["corrected_accel_mean_m_s2"] = corrected
        face_stats[face]["expected_accel_mean_m_s2"] = expected
        face_stats[face]["corrected_mean_error_m_s2"] = error
        face_stats[face]["corrected_gravity_direction_tilt_deg"] = tilt
        face_errors.append(error)
        face_tilts.append(tilt)

    gyro_bias = [statistics.mean(row[key] for row in rows) for key in gyro_keys]
    # A different constant rate on each face indicates a changed bias or movement.
    # Within-face fluctuation alone cannot detect sustained rotation.
    max_gyro_mean_deviation = max(
        _norm([face_stats[face]["gyro_rad_s"]["mean"][i] - gyro_bias[i] for i in range(3)])
        for face in FACES)
    if max_gyro_mean_deviation > 3 * MAX_GYRO_VECTOR_STD:
        raise CalibrationError("Gyro means differ across faces by more than 0.03 rad/s; "
                               "check motion, warm-up and temperature stability.")

    return {
        "schema_version": 1,
        "calibration": "imu-six-face",
        "status": "offline_fit_passed",
        "input_file": str(path.resolve()),
        "samples": len(rows),
        "axis_order": ["x", "y", "z"],
        "gravity_m_s2": gravity,
        "timestamp_mode": "host_receive_batched" if allow_batched_timestamps else "strictly_increasing",
        "timestamp_note": ("Equal receive times are retained and all original samples contribute to statistics; "
                           "no sensor sampling times are inferred or manufactured."
                           if allow_batched_timestamps else
                           "Strict ordering is an input requirement; it does not prove these are sensor sampling times."),
        "accelerometer": {
            "model": "measured_i = scale_i * specific_force_i + bias_i",
            "bias_m_s2": accel_bias,
            "scale": accel_scale,
            "correction": "specific_force_i = (measured_i - bias_i) / scale_i",
            "preserves_gravity": True,
        },
        "gyroscope": {
            "bias_rad_s": gyro_bias,
            "correction": "angular_rate_i = measured_i - bias_i",
            "max_face_mean_deviation_rad_s": max_gyro_mean_deviation,
        },
        "quality_checks": {
            "min_samples_per_face": MIN_FACE_SAMPLES,
            "min_duration_s_per_face": MIN_FACE_DURATION_S,
            "max_accel_vector_sample_std_m_s2": MAX_ACCEL_VECTOR_STD,
            "max_gyro_vector_sample_std_rad_s": MAX_GYRO_VECTOR_STD,
            "max_corrected_face_mean_error_g": MAX_FACE_MEAN_ERROR_G,
            "observed_max_face_mean_error_m_s2": max(face_errors),
            "max_pose_tilt_deg": max_pose_tilt_deg,
            "observed_max_pose_tilt_deg": max(face_tilts),
            "requested_accelerometer_scale_bounds": [accel_scale_min, accel_scale_max],
            "threshold_note": "Input screening thresholds are engineering choices, not manufacturer accuracy specifications.",
        },
        "faces": face_stats,
        "limitations": [
            "Estimates only per-axis accelerometer bias/scale and constant gyroscope bias.",
            "Does not estimate cross-axis misalignment, gyro scale, temperature dependence, time offset, or IMU-LiDAR extrinsics.",
            "Labels describe measured specific force: +x means +g on x while stationary; gravity is not a zero bias.",
            "Low fluctuations do not prove stillness; sustained rotation and fixture errors require independent checks.",
            "Default gravity is standard gravity; use measured local gravity via --gravity when available.",
            "Fit checks use the calibration data, not an independent hardware accuracy validation.",
            "Pose tilt is estimated after the diagonal bias/scale fit; correlated fixture errors can be absorbed by that model and need independent fixture checks.",
            "Optional scale bounds are operator-supplied plausibility checks; the generic fitter cannot identify wrong units from six static means alone.",
        ],
    }


def calibrate_lidar(path: Path) -> dict[str, Any]:
    """Fit measured = scale * reference + bias for plane-normal distances."""
    rows = _read_csv(path, ("target_m", "measured_m"))
    for row in rows:
        if row["target_m"] <= 0 or row["measured_m"] <= 0:
            raise CalibrationError(f"CSV line {row['line']}: distances must be positive metres.")
    x = [row["target_m"] for row in rows]
    y = [row["measured_m"] for row in rows]
    if len(set(x)) < 2:
        raise CalibrationError("Need at least two distinct reference distances.")
    x_mean, y_mean = statistics.mean(x), statistics.mean(y)
    span = max(x) - min(x)
    if span <= 1e-9 * max(1.0, abs(x_mean)):
        raise CalibrationError("Reference distance span is numerically degenerate.")
    sxx = math.fsum((value - x_mean) ** 2 for value in x)
    sxy = math.fsum((a - x_mean) * (b - y_mean) for a, b in zip(x, y))
    scale = sxy / sxx
    bias = y_mean - scale * x_mean
    if not math.isfinite(scale) or not math.isfinite(bias) or scale <= 1e-12:
        raise CalibrationError("Fitted scale must be positive and nonzero; check input units and correspondence.")
    corrected = [(value - bias) / scale for value in y]
    before = [a - b for a, b in zip(y, x)]
    after = [a - b for a, b in zip(corrected, x)]
    rmse = lambda values: math.sqrt(math.fsum(value * value for value in values) / len(values))
    limitations = [
        "Both target_m and measured_m must be distances along the same target-plane normal, in metres.",
        "A slant ray range must be projected onto the plane normal before this fit; it cannot be mixed with normal distance.",
        "Use only within the calibrated reference-distance interval and comparable material, angle, ambient light and settings; extrapolation is unvalidated.",
        "RMSE is calculated on the fitting data and does not establish independent measurement accuracy.",
        "This range calibration does not determine IMU-LiDAR extrinsics or time synchronization.",
    ]
    if len(set(x)) == 2:
        limitations.append("Only two distinct reference distances: use at least three and independent holdout distances to test nonlinearity.")
    return {
        "schema_version": 1,
        "calibration": "lidar-range",
        "status": "offline_fit_passed",
        "input_file": str(path.resolve()),
        "samples": len(rows),
        "distinct_target_distances": len(set(x)),
        "distance_definition": "target-plane normal distance",
        "distance_unit": "m",
        "model": "measured_m = scale * target_m + bias_m",
        "scale": scale,
        "bias_m": bias,
        "correction": "corrected_m = (measured_m - bias_m) / scale",
        "calibrated_target_interval_m": [min(x), max(x)],
        "rmse_before_m": rmse(before),
        "rmse_after_m": rmse(after),
        "fit_residual_degrees_of_freedom": len(rows) - 2,
        "observations": [
            {"target_m": a, "measured_m": b, "corrected_m": c,
             "error_before_m": d, "error_after_m": e}
            for a, b, c, d, e in zip(x, y, corrected, before, after)
        ],
        "limitations": limitations,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    subparsers = parser.add_subparsers(dest="command", required=True)
    imu = subparsers.add_parser("imu-six-face", help="six stationary measured-specific-force directions; gravity retained")
    imu.add_argument("--gravity", type=float, default=GRAVITY, help="positive gravity magnitude, m/s^2 (default 9.80665)")
    imu.add_argument("--allow-batched-timestamps", action="store_true",
                     help="allow nondecreasing host receive times, preserving duplicate times and all samples")
    imu.add_argument("--max-pose-tilt-deg", type=float, default=MAX_POSE_TILT_DEG,
                     help="engineering limit on fitted gravity direction tilt (default 3 degrees)")
    imu.add_argument("--accel-scale-min", type=float, default=None,
                     help="optional positive lower plausibility bound on each fitted acceleration scale")
    imu.add_argument("--accel-scale-max", type=float, default=None,
                     help="optional positive upper plausibility bound on each fitted acceleration scale")
    lidar = subparsers.add_parser("lidar-range", help="OLS fit of matched target-plane normal distances in metres")
    for subparser in (imu, lidar):
        subparser.add_argument("--input", type=Path, required=True, help="UTF-8 CSV input")
        subparser.add_argument("--output", type=Path, required=True, help="JSON output; parent directory must exist")
        subparser.add_argument("--force", action="store_true", help="replace an existing output file")
    args = parser.parse_args(argv)
    try:
        if args.input.resolve() == args.output.resolve():
            raise CalibrationError("Input and output must be different files, even with --force.")
        if args.output.exists() and not args.force:
            raise CalibrationError("Output already exists; choose another path or use --force.")
        result = (calibrate_imu(args.input, args.gravity,
                                allow_batched_timestamps=args.allow_batched_timestamps,
                                max_pose_tilt_deg=args.max_pose_tilt_deg,
                                accel_scale_min=args.accel_scale_min,
                                accel_scale_max=args.accel_scale_max) if args.command == "imu-six-face"
                  else calibrate_lidar(args.input))
        # Serialize before opening the output to avoid leaving a partial JSON on
        # invalid numerical output. Exclusive creation also protects against races.
        encoded = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        with args.output.open("w" if args.force else "x", encoding="utf-8", newline="\n") as stream:
            stream.write(encoded)
    except (CalibrationError, OSError, csv.Error, OverflowError, ValueError) as exc:
        print(f"Calibration failed: {exc}", file=sys.stderr)
        return 2
    print(f"Offline calibration fit saved: {args.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

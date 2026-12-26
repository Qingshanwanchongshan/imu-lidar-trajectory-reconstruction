#!/usr/bin/env python3
"""Fit LiDAR relative-distance scale without an absolute wall-distance datum.

CSV: displacement_m,measured_m. Positive displacement moves the radar away
from the wall along its normal; zero is the initial position. measured_m is
the per-frame distance to the same plane ROI, in metres. A fitted intercept
contains the unknown starting distance and cannot be used as a range bias.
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


class CalibrationError(ValueError):
    """The supplied measurements cannot support a relative scale fit."""


def _read_csv(path: Path) -> list[dict[str, Any]]:
    rows = []
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        headers = reader.fieldnames or []
        if len(headers) != len(set(headers)):
            raise CalibrationError("CSV has duplicate column names.")
        required = ("displacement_m", "measured_m")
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
                try:
                    number = float(value)
                except ValueError as exc:
                    raise CalibrationError(f"CSV line {line}: {key} is not numeric.") from exc
                if not math.isfinite(number):
                    raise CalibrationError(f"CSV line {line}: {key} must be finite.")
                record[key] = number
            if record["measured_m"] <= 0:
                raise CalibrationError(f"CSV line {line}: measured_m must be positive metres.")
            rows.append(record)
    if not rows:
        raise CalibrationError("CSV contains no data rows.")
    return rows


def _error_stats(errors: list[float]) -> dict[str, float]:
    return {
        "mean_error_m": statistics.mean(errors),
        "rmse_m": math.hypot(*errors) / math.sqrt(len(errors)),
        "max_abs_error_m": max(map(abs, errors)),
    }


def _group_rows(rows: list[dict[str, Any]], min_groups: int) -> dict[float, list[float]]:
    grouped: dict[float, list[float]] = {}
    for row in rows:
        grouped.setdefault(row["displacement_m"], []).append(row["measured_m"])
    if 0.0 not in grouped:
        raise CalibrationError("Need a zero displacement_m baseline group.")
    if len(grouped) < min_groups:
        count = "three" if min_groups == 3 else "two"
        raise CalibrationError(f"Need at least {count} distinct displacements including zero.")
    for displacement, measurements in grouped.items():
        if len(measurements) < 2:
            raise CalibrationError(f"Displacement {displacement:g} m: need at least two frames.")
    return grouped


def _summarize_groups(grouped: dict[float, list[float]], scale: float) -> dict[str, Any]:
    """Anchor each dataset to its own zero group, using only the supplied scale."""
    baseline_mean = statistics.mean(grouped[0.0])
    groups = []
    for displacement in sorted(grouped):
        measurements = grouped[displacement]
        measured_mean = statistics.mean(measurements)
        delta = measured_mean - baseline_mean
        corrected_delta = delta / scale
        sample_std = statistics.stdev(measurements)
        groups.append({
            "displacement_m": displacement,
            "frames": len(measurements),
            "measured_mean_m": measured_mean,
            "frame_sample_std_m": sample_std,
            "scale_corrected_frame_sample_std_m": sample_std / scale,
            "measured_delta_from_zero_group_m": delta,
            "corrected_delta_from_zero_group_m": corrected_delta,
            "relative_error_before_m": delta - displacement,
            "relative_error_after_m": corrected_delta - displacement,
        })
    nonzero_groups = [group for group in groups if group["displacement_m"] != 0]
    return {
        "zero_group_measured_mean_m": baseline_mean,
        "relative_group_error_before": _error_stats([group["relative_error_before_m"] for group in nonzero_groups]),
        "relative_group_error_after": _error_stats([group["relative_error_after_m"] for group in nonzero_groups]),
        "groups": groups,
    }


def calibrate_relative(path: Path, validation_input: Path | None = None,
                       independent_capture_declared: bool = False) -> dict[str, Any]:
    """Fit frame observations; optionally evaluate a separate run without refitting."""
    if not isinstance(independent_capture_declared, bool):
        raise CalibrationError("independent_capture_declared must be a boolean.")
    if independent_capture_declared and validation_input is None:
        raise CalibrationError("An independent capture declaration requires validation-input.")
    if validation_input is not None and _same_file(path, validation_input):
        raise CalibrationError("Fitting and validation input must be different files.")
    rows = _read_csv(path)
    grouped = _group_rows(rows, min_groups=3)
    x = [row["displacement_m"] for row in rows]
    y = [row["measured_m"] for row in rows]
    span = max(x) - min(x)
    if not math.isfinite(span) or span <= max(1e-9, 1e-12 * max(map(abs, x))):
        raise CalibrationError("Displacement interval is numerically degenerate.")
    mean_x = statistics.mean(x)
    mean_y = statistics.mean(y)
    centered_x = [value - mean_x for value in x]
    denominator = math.fsum(value * value for value in centered_x)
    if not math.isfinite(denominator) or denominator <= 0:
        raise CalibrationError("Displacement variation is numerically degenerate.")
    scale = math.fsum(a * (b - mean_y) for a, b in zip(centered_x, y)) / denominator
    intercept = mean_y - scale * mean_x
    if not math.isfinite(scale) or scale <= 1e-12:
        raise CalibrationError("Fitted scale must be finite, positive and nonzero; check movement sign and units.")
    if not math.isfinite(intercept) or intercept <= 0:
        raise CalibrationError("Fitted baseline measured intercept must be finite and positive.")

    residuals = [b - (scale * a + intercept) for a, b in zip(x, y)]
    result = {
        "schema_version": 1,
        "calibration": "lidar-relative-range",
        "status": "relative_scale_fit_only",
        "input_file": str(path.resolve()),
        "samples": len(rows),
        "distinct_displacements": len(grouped),
        "displacement_definition": "Signed radar displacement along wall normal; positive moves away from wall; zero is initial position.",
        "distance_definition": "Distance along the same wall-plane normal, in metres, from an unchanged point-cloud origin.",
        "model": "measured_m = scale * displacement_m + baseline_measured_intercept_m",
        "fit_weighting": "Equal weight per frame observation; groups with more frames have more fit weight.",
        "scale": scale,
        "baseline_measured_intercept_m": intercept,
        "intercept_note": "Contains unknown initial wall distance and sensor offset; this is NOT an absolute range bias.",
        "relative_correction": "corrected_delta_m = (measured_at_position_m - measured_at_zero_m) / scale",
        "calibrated_displacement_interval_m": [min(x), max(x)],
        "group_error_metric_scope": "Equal weight per nonzero displacement group, relative to empirical zero-group mean; zero group excluded from summary metrics.",
        "fit_residual_frame_rmse_m": math.hypot(*residuals) / math.sqrt(len(residuals)),
        "fit_residual_degrees_of_freedom": len(rows) - 2,
        **_summarize_groups(grouped, scale),
        "absolute_range_bias_estimated": False,
        "extrinsics_estimated": False,
        "independent_validation_performed": False,
        "validation_input_evaluated": validation_input is not None,
        "limitations": [
            "Only relative range scale is estimated; no absolute range bias or absolute accuracy is established.",
            "Top-level error metrics use fitting data; optional validation metrics use the separate supplied CSV, whose capture independence cannot be verified by this tool.",
            "The baseline mean is shared by all reported displacement errors, so those errors are correlated.",
            "Frame sample standard deviation describes observed repetition at each position; temporal filtering and frame correlation can reduce it without improving accuracy.",
            "Ruler uncertainty, normal alignment, pose changes, target material, multipath and temperature affect results.",
            "Use only the measured displacement interval with the same target, ROI and sensor settings; extrapolation is unvalidated.",
            "Does not estimate IMU-LiDAR extrinsics or sensor time alignment.",
        ],
    }
    if validation_input is not None:
        validation_rows = _read_csv(validation_input)
        validation_groups = _group_rows(validation_rows, min_groups=2)
        outside = sorted(displacement for displacement in validation_groups
                         if displacement < min(x) or displacement > max(x))
        result["validation"] = {
            "status": "evaluated",
            "input_file": str(validation_input.resolve()),
            "samples": len(validation_rows),
            "distinct_displacements": len(validation_groups),
            "independence_status": "independence_not_verified",
            "independent_capture_declared": independent_capture_declared,
            "independence_note": "A different file and an operator declaration do not establish independently captured samples or truth measurements.",
            "scale_used": scale,
            "scale_refitted": False,
            "baseline_source": "The validation CSV's own zero-displacement group mean; no fitting intercept or fitting baseline is used.",
            "validation_displacement_interval_m": [min(validation_groups), max(validation_groups)],
            "outside_fit_interval_displacements_m": outside,
            "extrapolation_present": bool(outside),
            "extrapolation_note": "Results outside the fitted displacement interval are extrapolation; no accuracy acceptance is implied.",
            "acceptance_threshold_m": None,
            "acceptance_note": "Evaluated only; no default acceptance threshold or pass/fail decision.",
            "group_error_metric_scope": result["group_error_metric_scope"],
            **_summarize_groups(validation_groups, scale),
        }
    return result


def _same_file(left: Path, right: Path) -> bool:
    return left.resolve() == right.resolve() or (
        left.exists() and right.exists() and left.samefile(right)
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--input", type=Path, required=True, help="UTF-8 CSV: displacement_m,measured_m")
    parser.add_argument("--output", type=Path, required=True, help="JSON output; parent directory must exist")
    parser.add_argument("--validation-input", type=Path, help="separate relative-displacement CSV, evaluated without refitting")
    parser.add_argument("--independent-capture-declared", action="store_true",
                        help="record operator declaration of a separate validation capture; independence stays unverified")
    parser.add_argument("--force", action="store_true", help="replace an existing output")
    args = parser.parse_args(argv)
    try:
        if _same_file(args.input, args.output):
            raise CalibrationError("Input and output must be different files, even with --force.")
        if args.validation_input is not None and _same_file(args.validation_input, args.output):
            raise CalibrationError("Validation input and output must be different files, even with --force.")
        if args.output.exists() and not args.force:
            raise CalibrationError("Output already exists; choose another path or use --force.")
        result = calibrate_relative(args.input, args.validation_input, args.independent_capture_declared)
        encoded = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        with args.output.open("w" if args.force else "x", encoding="utf-8", newline="\n") as stream:
            stream.write(encoded)
    except (CalibrationError, OSError, csv.Error, OverflowError, ValueError) as exc:
        print(f"Relative calibration failed: {exc}", file=sys.stderr)
        return 2
    print(f"Relative scale fit saved: {args.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Evaluate held-out plane-normal distances using a saved LiDAR range fit.

No threshold is assumed. A supplied error threshold is an operator criterion,
not a manufacturer specification. Independent acquisition needs separate evidence.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Any


class ValidationError(ValueError):
    """Input cannot support the requested evaluation."""


def _number(value: Any, name: str, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValidationError(f"{name} must be a finite number.")
    number = float(value)
    if not math.isfinite(number) or (positive and number <= 0):
        raise ValidationError(f"{name} must be finite{' and positive' if positive else ''}.")
    return number


def _same_path(first: Path, second: Path) -> bool:
    if first.resolve() == second.resolve():
        return True
    return first.exists() and second.exists() and first.samefile(second)


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ValidationError(f"Duplicate JSON field: {key}.")
        result[key] = value
    return result


def _load_fit(path: Path) -> dict[str, Any]:
    with path.open(encoding="utf-8-sig") as stream:
        fit = json.load(stream, object_pairs_hook=_unique_object)
    if not isinstance(fit, dict):
        raise ValidationError("Fit JSON must be an object.")
    expected = {
        "schema_version": 1,
        "calibration": "lidar-range",
        "status": "offline_fit_passed",
        "distance_definition": "target-plane normal distance",
        "distance_unit": "m",
        "model": "measured_m = scale * target_m + bias_m",
        "correction": "corrected_m = (measured_m - bias_m) / scale",
    }
    for key, value in expected.items():
        if fit.get(key) != value or (key == "schema_version" and type(fit.get(key)) is not int):
            raise ValidationError(f"Unsupported or missing fit {key}; expected {value!r}.")
    fit["scale"] = _number(fit.get("scale"), "Fit scale", positive=True)
    if fit["scale"] <= 1e-12:
        raise ValidationError("Fit scale must exceed 1e-12.")
    fit["bias_m"] = _number(fit.get("bias_m"), "Fit bias_m")
    interval = fit.get("calibrated_target_interval_m")
    if not isinstance(interval, list) or len(interval) != 2:
        raise ValidationError("Fit calibrated_target_interval_m must contain two distances.")
    interval = [_number(v, "Fit target interval", positive=True) for v in interval]
    if interval[0] >= interval[1]:
        raise ValidationError("Fit target interval must strictly increase.")
    fit["calibrated_target_interval_m"] = interval
    if not isinstance(fit.get("input_file"), str) or not fit["input_file"].strip():
        raise ValidationError("Fit input_file must record the fitting CSV path.")
    if not Path(fit["input_file"]).is_absolute():
        raise ValidationError("Fit input_file must be an absolute path, as produced by calibrate.py.")
    observations = fit.get("observations")
    if not isinstance(observations, list) or len(observations) < 2:
        raise ValidationError("Fit observations must include the fitted target distances.")
    targets = []
    for observation in observations:
        if not isinstance(observation, dict):
            raise ValidationError("Fit observation must be an object.")
        targets.append(_number(observation.get("target_m"), "Fit target_m", positive=True))
    if min(targets) != interval[0] or max(targets) != interval[1]:
        raise ValidationError("Fit target interval disagrees with fit observations.")
    return fit


def _read_rows(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        headers = reader.fieldnames or []
        if len(headers) != len(set(headers)):
            raise ValidationError("CSV has duplicate column names.")
        for key in ("target_m", "measured_m"):
            if key not in headers:
                raise ValidationError(f"Missing CSV column: {key}.")
        for record in reader:
            if None in record:
                raise ValidationError(f"CSV line {reader.line_num}: too many fields.")
            row: dict[str, Any] = {"csv_line": reader.line_num}
            for key in ("target_m", "measured_m"):
                value = record.get(key)
                try:
                    number = float(value) if value is not None and value.strip() else None
                except ValueError as exc:
                    raise ValidationError(f"CSV line {reader.line_num}: invalid {key}.") from exc
                row[key] = _number(number, f"CSV line {reader.line_num} {key}", positive=True)
            # Preserve identifiers literally; never coerce frame counters or receive times to floats.
            row["source_metadata"] = {key: value for key, value in record.items()
                                      if key not in ("target_m", "measured_m")}
            rows.append(row)
    if not rows:
        raise ValidationError("Validation CSV contains no data rows.")
    return rows


def _error_summary(errors: list[float]) -> dict[str, float]:
    return {
        "mean_error_m": statistics.mean(errors),
        "rmse_m": math.sqrt(math.fsum(value * value for value in errors) / len(errors)),
        "max_abs_error_m": max(abs(value) for value in errors),
    }


def evaluate(input_path: Path, fit_path: Path, max_abs_error_m: float | None = None,
             independent_capture_declared: bool = False,
             independence_note: str = "") -> dict[str, Any]:
    """Evaluate observations without refitting; acquisition independence is not inferred."""
    if max_abs_error_m is not None:
        max_abs_error_m = _number(max_abs_error_m, "max-abs-error-m", positive=True)
    if type(independent_capture_declared) is not bool:
        raise ValidationError("independent_capture_declared must be a boolean.")
    if not isinstance(independence_note, str):
        raise ValidationError("independence_note must be text.")
    fit = _load_fit(fit_path)
    fitting_input = Path(fit["input_file"])
    if _same_path(input_path, fit_path) or _same_path(input_path, fitting_input):
        raise ValidationError("Validation input must differ from the fitting CSV and fit JSON.")
    rows = _read_rows(input_path)
    low, high = fit["calibrated_target_interval_m"]
    for row in rows:
        row["corrected_m"] = (row["measured_m"] - fit["bias_m"]) / fit["scale"]
        if not math.isfinite(row["corrected_m"]) or row["corrected_m"] <= 0:
            raise ValidationError(f"CSV line {row['csv_line']}: corrected distance is not finite and positive.")
        row["error_before_m"] = row["measured_m"] - row["target_m"]
        row["error_after_m"] = row["corrected_m"] - row["target_m"]
        row["within_calibrated_interval"] = low <= row["target_m"] <= high
    summary_before = _error_summary([row["error_before_m"] for row in rows])
    summary_after = _error_summary([row["error_after_m"] for row in rows])
    groups = []
    targets = sorted({row["target_m"] for row in rows})
    for target in targets:
        group = [row for row in rows if row["target_m"] == target]
        measured = [row["measured_m"] for row in group]
        corrected = [row["corrected_m"] for row in group]
        groups.append({
            "target_m": target, "samples": len(group),
            "measured_mean_m": statistics.mean(measured),
            "corrected_mean_m": statistics.mean(corrected),
            "measured_sample_std_m": statistics.stdev(measured) if len(group) > 1 else None,
            "corrected_sample_std_m": statistics.stdev(corrected) if len(group) > 1 else None,
            "before": _error_summary([row["error_before_m"] for row in group]),
            "after": _error_summary([row["error_after_m"] for row in group]),
        })
    fit_targets = {observation["target_m"] for observation in fit["observations"]}
    overlap = sorted(set(targets).intersection(fit_targets))
    within = all(row["within_calibrated_interval"] for row in rows)
    threshold_met = None if max_abs_error_m is None else summary_after["max_abs_error_m"] <= max_abs_error_m
    warnings = []
    if not independent_capture_declared:
        warnings.append("Independent acquisition has not been declared by the operator.")
    if overlap:
        warnings.append("Some validation target distances also occur in the fit; independent acquisitions at these distances are still possible, but unseen-distance validation is not established there.")
    if not within:
        warnings.append("Validation includes extrapolation beyond the calibrated target interval.")
    return {
        "schema_version": 1,
        "evaluation": "lidar-range-independent-validation",
        "status": ("evaluated" if threshold_met is None else
                   "requested_error_threshold_met" if threshold_met else "requested_error_threshold_exceeded"),
        "input_file": str(input_path.resolve()), "fit_file": str(fit_path.resolve()),
        "input_sha256": hashlib.sha256(input_path.read_bytes()).hexdigest(),
        "fit_sha256": hashlib.sha256(fit_path.read_bytes()).hexdigest(),
        "fitting_input_file": fit["input_file"],
        "distance_definition": "target-plane normal distance", "distance_unit": "m",
        "correction": "corrected_m = (measured_m - bias_m) / scale",
        "scale": fit["scale"], "bias_m": fit["bias_m"],
        "samples": len(rows), "distinct_target_distances": len(targets),
        "validation_target_interval_m": [min(targets), max(targets)],
        "calibrated_target_interval_m": [low, high],
        "all_validation_targets_within_calibrated_interval": within,
        "overlapping_fit_target_distances_m": overlap,
        "independence": {
            "operator_declares_independent_capture": independent_capture_declared,
            "operator_note": independence_note,
            "independently_verified_by_tool": False,
            "note": "A different file path does not prove independent acquisition. Preserve raw files, capture identifiers, and acquisition notes; copied fitting data are not holdout evidence.",
        },
        "before": summary_before, "after": summary_after,
        "criterion": {
            "max_abs_error_after_m": max_abs_error_m,
            "met": threshold_met,
            "source": "operator supplied" if max_abs_error_m is not None else "not specified",
            "note": "This criterion is not a manufacturer specification; meeting it alone does not establish overall sensor accuracy or complete hardware calibration.",
        },
        "groups": groups, "observations": rows, "warnings": warnings,
        "limitations": [
            "Both columns must use the same measured origin and plane-normal distance definition, in metres.",
            "Repeatability is the sample standard deviation of per-row distances at the exact same target value; it is not point-cloud surface roughness or an uncertainty budget.",
            "Correlated frames, target placement error, reference uncertainty, temperature, material, angle and settings require separate assessment.",
            "A fitted normal-distance correction is not a validated correction for every off-axis ray or individual XYZ component.",
            "This evaluation does not estimate IMU-LiDAR extrinsics or time synchronization.",
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="Held-out CSV with target_m,measured_m")
    parser.add_argument("--fit", type=Path, required=True, help="calibrate.py lidar-range JSON")
    parser.add_argument("--output", type=Path, required=True, help="JSON report; parent must exist")
    parser.add_argument("--max-abs-error-m", type=float, default=None, help="Optional positive operator error threshold")
    parser.add_argument("--independent-capture-declared", action="store_true", help="Record operator's declaration; the tool cannot verify it")
    parser.add_argument("--independence-note", default="", help="Capture IDs or independent-acquisition evidence")
    parser.add_argument("--force", action="store_true", help="Replace an existing output report")
    args = parser.parse_args(argv)
    try:
        if _same_path(args.output, args.input) or _same_path(args.output, args.fit):
            raise ValidationError("Output must differ from all input files, even with --force.")
        fit = _load_fit(args.fit)
        if _same_path(args.output, Path(fit["input_file"])):
            raise ValidationError("Output must not overwrite the fitting CSV, even with --force.")
        if args.output.exists() and not args.force:
            raise ValidationError("Output already exists; choose another path or use --force.")
        result = evaluate(args.input, args.fit, args.max_abs_error_m,
                          args.independent_capture_declared, args.independence_note)
        encoded = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        with args.output.open("w" if args.force else "x", encoding="utf-8", newline="\n") as stream:
            stream.write(encoded)
    except (ValidationError, OSError, ValueError, csv.Error, OverflowError) as exc:
        print(f"LiDAR range validation failed: {exc}", file=sys.stderr)
        return 2
    print(f"LiDAR range evaluation saved: {args.output.resolve()} ({result['status']})")
    return 1 if result["criterion"]["met"] is False else 0


if __name__ == "__main__":
    raise SystemExit(main())

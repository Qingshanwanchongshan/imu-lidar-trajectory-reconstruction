"""Audit two receive-time indexes without claiming sensor-clock synchronization.

Input CSV columns: seq,t_host_ns,t_device_ns. Nanosecond values are decimal
integers, never floating-point seconds. Device timestamps may be blank and are
never compared between devices. Run --help for command-line usage.
"""

from __future__ import annotations

import argparse
from bisect import bisect_left
import csv
import json
import math
from pathlib import Path
import re
import statistics
import sys


INTEGER = re.compile(r"[+-]?\d+\Z", flags=re.ASCII)
FIELDS = ("seq", "t_host_ns", "t_device_ns")


def integer(value: str | None, description: str) -> int:
    """Reject decimal, exponential, blank, NaN and infinite representations."""
    if value is None or not INTEGER.fullmatch(value.strip()):
        raise ValueError(f"{description}: expected an integer, got {value!r}")
    return int(value)


def read_index(path: Path) -> list[dict[str, int | None]]:
    with path.open("r", newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or not set(FIELDS).issubset(reader.fieldnames):
            raise ValueError(f"{path}: required CSV columns are {','.join(FIELDS)}")
        if len(set(reader.fieldnames)) != len(reader.fieldnames):
            raise ValueError(f"{path}: duplicate CSV column names are not allowed")
        rows = []
        for number, row in enumerate(reader, start=2):
            if None in row or any(row.get(name) is None for name in FIELDS):
                raise ValueError(f"{path}:{number}: malformed CSV row")
            device_text = row["t_device_ns"].strip()
            rows.append({
                "seq": integer(row["seq"], f"{path}:{number}:seq"),
                "t_host_ns": integer(row["t_host_ns"], f"{path}:{number}:t_host_ns"),
                "t_device_ns": (
                    integer(device_text, f"{path}:{number}:t_device_ns")
                    if device_text else None
                ),
            })
    return rows


def distribution(values: list[float]) -> dict[str, float | int | None]:
    """Use the nearest-rank p95; retain small-sample behavior explicitly."""
    if not values:
        return {"count": 0, "mean": None, "p95": None, "max": None}
    ordered = sorted(values)
    return {
        "count": len(values),
        "mean": statistics.fmean(values),
        "p95": ordered[math.ceil(0.95 * len(ordered)) - 1],
        "max": ordered[-1],
    }


def stream_summary(rows: list[dict[str, int | None]]) -> dict:
    times = [row["t_host_ns"] for row in rows]
    deltas = [right - left for left, right in zip(times, times[1:])]
    sequence_anomalies = [
        {"row_index_zero_based": i, "previous": previous["seq"],
         "current": current["seq"], "increment": current["seq"] - previous["seq"]}
        for i, (previous, current) in enumerate(zip(rows, rows[1:]), start=1)
        if current["seq"] - previous["seq"] != 1
    ]
    return {
        "samples": len(rows),
        "first_host_ns": times[0] if times else None,
        "last_host_ns": times[-1] if times else None,
        "duration_s": (times[-1] - times[0]) / 1e9 if len(times) >= 2 else 0.0,
        "non_increasing_transitions": sum(delta <= 0 for delta in deltas),
        "backward_transitions": sum(delta < 0 for delta in deltas),
        "duplicate_timestamp_count": len(times) - len(set(times)),
        "positive_receive_intervals_ms": distribution([d / 1e6 for d in deltas if d > 0]),
        "device_timestamp_samples": sum(row["t_device_ns"] is not None for row in rows),
        "sequence_increment_anomalies": len(sequence_anomalies),
        "sequence_anomaly_examples": sequence_anomalies[:10],
        "sequence_note": "Increment anomalies may include rollover or reset; they do not prove packet loss.",
    }


def audit(imu: list[dict], lidar: list[dict], clock_id: str,
          max_imu_gap_ms: float | None = None) -> dict:
    if not clock_id.strip():
        raise ValueError("clock-id must identify the explicitly shared host monotonic clock")
    if max_imu_gap_ms is not None and (
        not math.isfinite(max_imu_gap_ms) or max_imu_gap_ms <= 0
    ):
        raise ValueError("max-imu-gap-ms must be a finite positive value")
    report = {
        "status": "pass",
        "synchronization_level": "host_receive_time_only",
        "hardware_sync_verified": False,
        "device_clock_alignment_verified": False,
        "declared_common_host_clock_id": clock_id.strip(),
        "common_host_clock_independently_verified": False,
        "limitations": [
            "The operator must establish the shared monotonic clock origin and units; the CSV alone cannot verify this.",
            "Receive-time differences are not sensor sampling synchronization errors and include transport latency.",
            "Device-clock timestamps are counted only; no cross-device subtraction or first-frame alignment is performed.",
            "Coverage duration does not establish effective motion time or the required motion modes.",
        ],
        "imu": stream_summary(imu),
        "lidar": stream_summary(lidar),
        "common_coverage_s": None,
        "common_coverage_at_least_180_s": False,
        "imu_common_coverage_intervals": None,
        "receive_time_matching": None,
        "failures": [],
    }
    for name in ("imu", "lidar"):
        summary = report[name]
        if summary["samples"] < 2:
            report["failures"].append(f"{name}: at least two samples are required")
        if summary["non_increasing_transitions"]:
            report["failures"].append(f"{name}: t_host_ns must be strictly increasing")
    if report["failures"]:
        report["status"] = "fail"
        return report

    itimes = [row["t_host_ns"] for row in imu]
    ltimes = [row["t_host_ns"] for row in lidar]
    start, end = max(itimes[0], ltimes[0]), min(itimes[-1], ltimes[-1])
    report["common_coverage_s"] = max(0, end - start) / 1e9
    report["common_coverage_at_least_180_s"] = end - start >= 180_000_000_000
    if end <= start:
        report["status"] = "fail"
        report["failures"].append("streams have no positive-duration common coverage")
        return report

    # Audit every IMU interval intersecting the common window, including gaps
    # between lidar frames whose endpoints happen to match IMU samples exactly.
    common_intervals = [
        {"left_host_ns": left, "right_host_ns": right,
         "receive_interval_ms": (right - left) / 1e6}
        for left, right in zip(itimes, itimes[1:])
        if left < end and right > start
    ]
    excessive_common_intervals = [
        interval for interval in common_intervals
        if max_imu_gap_ms is not None
        and interval["receive_interval_ms"] > max_imu_gap_ms
    ]
    report["imu_common_coverage_intervals"] = {
        "window_start_host_ns": start,
        "window_end_host_ns": end,
        "inclusion_definition": "All adjacent IMU receive intervals with positive-duration intersection with the common coverage window; full interval lengths are checked.",
        "receive_intervals_ms": distribution([
            interval["receive_interval_ms"] for interval in common_intervals
        ]),
        "max_imu_gap_ms_requested": max_imu_gap_ms,
        "intervals_above_threshold": (
            len(excessive_common_intervals) if max_imu_gap_ms is not None else None
        ),
        "above_threshold_interval_examples": excessive_common_intervals[:10],
    }
    if excessive_common_intervals:
        report["failures"].append("IMU receive intervals intersecting common coverage exceed the requested threshold")

    nearest_ms, bracket_gaps_ms = [], []
    bracketed, exact, gap_exceedances = 0, 0, 0
    outside_imu = []
    for frame_index, timestamp in enumerate(ltimes):
        index = bisect_left(itimes, timestamp)
        candidates = []
        if index:
            candidates.append(timestamp - itimes[index - 1])
        if index < len(itimes):
            candidates.append(itimes[index] - timestamp)
        nearest_ms.append(min(candidates) / 1e6)
        if index < len(itimes) and itimes[index] == timestamp:
            exact += 1
            bracketed += 1
            bracket_gaps_ms.append(0.0)
        elif 0 < index < len(itimes):
            gap_ms = (itimes[index] - itimes[index - 1]) / 1e6
            bracketed += 1
            bracket_gaps_ms.append(gap_ms)
            if max_imu_gap_ms is not None and gap_ms > max_imu_gap_ms:
                gap_exceedances += 1
        else:
            outside_imu.append(frame_index)
    report["receive_time_matching"] = {
        "bracket_definition": "Inclusive IMU receive-time bounds; an exact receive-time match needs no interpolation.",
        "lidar_frames_with_imu_bounds": bracketed,
        "lidar_frames_with_exact_receive_time_match": exact,
        "lidar_frames_without_imu_bounds": len(outside_imu),
        "unbracketed_frame_index_examples_zero_based": outside_imu[:10],
        "nearest_imu_receive_time_distance_ms": distribution(nearest_ms),
        "imu_receive_bracket_span_ms": distribution(bracket_gaps_ms),
        "max_imu_gap_ms_requested": max_imu_gap_ms,
        "lidar_frames_spanning_imu_gap_above_threshold": (
            gap_exceedances if max_imu_gap_ms is not None else None
        ),
    }
    if outside_imu:
        report["failures"].append("some lidar frames lack IMU receive-time bounds")
    if gap_exceedances:
        report["failures"].append("some lidar frames span an IMU gap above the requested threshold")
    report["status"] = "fail" if report["failures"] else "pass"
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--imu", type=Path, required=True)
    parser.add_argument("--lidar", type=Path, required=True)
    parser.add_argument("--clock-id", required=True,
                        help="Operator-declared common monotonic clock origin/boot or session identifier")
    parser.add_argument("--max-imu-gap-ms", type=float, default=None)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--force", action="store_true", help="Allow replacing an existing output")
    args = parser.parse_args(argv)
    try:
        if args.output.resolve() in {args.imu.resolve(), args.lidar.resolve()}:
            raise ValueError("output must not replace an input CSV")
        if args.output.exists() and not args.force:
            raise ValueError(f"output already exists: {args.output}; use --force to replace it")
        report = audit(read_index(args.imu), read_index(args.lidar), args.clock_id,
                       args.max_imu_gap_ms)
        report["inputs"] = {"imu": str(args.imu.resolve()), "lidar": str(args.lidar.resolve())}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w" if args.force else "x", encoding="utf-8") as stream:
            json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.write("\n")
        print(f"Receive-time audit {report['status']}: {args.output}")
        return 0 if report["status"] == "pass" else 1
    except (OSError, ValueError, csv.Error) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

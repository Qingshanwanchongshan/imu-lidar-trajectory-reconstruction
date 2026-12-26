#!/usr/bin/env python3
"""Analyze an explicitly selected plane ROI in ASCII/little-endian binary PCD.

This reports geometry, not absolute range accuracy or a calibrated sensor.
XYZ units must be declared; no point is automatically treated as an outlier.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct
import sys
from typing import Any


class PlaneAnalysisError(ValueError):
    """The selected data cannot support an unambiguous plane measurement."""


def _positive_ints(values: list[str], key: str) -> list[int]:
    try:
        numbers = [int(value) for value in values]
    except ValueError as exc:
        raise PlaneAnalysisError(f"PCD {key} must contain integers.") from exc
    if not numbers or any(value <= 0 for value in numbers):
        raise PlaneAnalysisError(f"PCD {key} must contain positive integers.")
    return numbers


def read_pcd(path: Path) -> tuple[list[tuple[float, float, float]], dict[str, Any]]:
    """Read PCD XYZ without applying VIEWPOINT; only identity poses accepted.

    Binary input is interpreted explicitly as little endian. All fields are
    validated for layout, with non-XYZ elements skipped using SIZE and COUNT.
    """
    raw = path.read_bytes()
    header: dict[str, list[str]] = {}
    offset = 0
    while "DATA" not in header:
        end = raw.find(b"\n", offset)
        if end < 0 or end > 65536:
            raise PlaneAnalysisError("Missing DATA header or PCD header exceeds 64 KiB.")
        try:
            line = raw[offset:end].decode("ascii").strip()
        except UnicodeDecodeError as exc:
            raise PlaneAnalysisError("PCD header must be ASCII.") from exc
        offset = end + 1
        if not line or line.startswith("#"):
            continue
        words = line.split()
        key = words[0].upper()
        if key not in {"VERSION", "FIELDS", "SIZE", "TYPE", "COUNT", "WIDTH",
                       "HEIGHT", "VIEWPOINT", "POINTS", "DATA"}:
            raise PlaneAnalysisError(f"Unsupported PCD header field {key}.")
        if key in header:
            raise PlaneAnalysisError(f"Duplicate PCD header field {key}.")
        header[key] = words[1:]
    missing = {"FIELDS", "SIZE", "TYPE", "WIDTH", "HEIGHT", "POINTS", "DATA"} - header.keys()
    if missing:
        raise PlaneAnalysisError("Missing PCD headers: " + ", ".join(sorted(missing)))
    if "VERSION" in header and header["VERSION"] not in (["0.7"], [".7"]):
        raise PlaneAnalysisError("Only PCD version 0.7 is supported.")
    names = header["FIELDS"]
    if not names or len(names) != len(set(names)):
        raise PlaneAnalysisError("PCD FIELDS must be nonempty and unique.")
    if not {"x", "y", "z"}.issubset(names):
        raise PlaneAnalysisError("PCD requires x, y, z fields.")
    sizes = _positive_ints(header["SIZE"], "SIZE")
    counts = _positive_ints(header.get("COUNT", ["1"] * len(names)), "COUNT")
    types = header["TYPE"]
    if not len(names) == len(sizes) == len(counts) == len(types):
        raise PlaneAnalysisError("PCD FIELDS/SIZE/TYPE/COUNT lengths differ.")
    for name, size, kind, count in zip(names, sizes, types, counts):
        if kind not in {"F", "I", "U"} or size not in ({4, 8} if kind == "F" else {1, 2, 4, 8}):
            raise PlaneAnalysisError(f"Unsupported SIZE/TYPE for PCD field {name}.")
        if name in {"x", "y", "z"} and (kind != "F" or count != 1):
            raise PlaneAnalysisError("PCD XYZ must be single-element float32 or float64 fields.")
    dimensions = {}
    for key in ("WIDTH", "HEIGHT", "POINTS"):
        numbers = _positive_ints(header[key], key)
        if len(numbers) != 1:
            raise PlaneAnalysisError(f"PCD {key} must be one integer.")
        dimensions[key.lower()] = numbers[0]
    if dimensions["width"] * dimensions["height"] != dimensions["points"]:
        raise PlaneAnalysisError("PCD WIDTH * HEIGHT must equal POINTS.")
    try:
        viewpoint = [float(value) for value in header.get("VIEWPOINT", ["0", "0", "0", "1", "0", "0", "0"])]
    except ValueError as exc:
        raise PlaneAnalysisError("Invalid PCD VIEWPOINT.") from exc
    if (len(viewpoint) != 7 or not all(math.isfinite(value) for value in viewpoint)
            or any(value != 0 for value in viewpoint[:3] + viewpoint[4:])
            or abs(viewpoint[3]) != 1):
        raise PlaneAnalysisError("Nonidentity VIEWPOINT is unsupported; no pose transform is applied.")
    mode = header["DATA"]
    if mode == ["binary_compressed"]:
        raise PlaneAnalysisError("PCD binary_compressed is unsupported; export binary or ASCII PCD.")
    if mode not in (["ascii"], ["binary"]):
        raise PlaneAnalysisError("PCD DATA must be ascii or binary.")
    payload = raw[offset:]
    xyz: list[tuple[float, float, float]] = []
    byte_offsets = []
    token_offsets = []
    byte_cursor = token_cursor = 0
    for size, count in zip(sizes, counts):
        byte_offsets.append(byte_cursor)
        token_offsets.append(token_cursor)
        byte_cursor += size * count
        token_cursor += count
    indices = [names.index(axis) for axis in "xyz"]
    if mode == ["binary"]:
        expected = dimensions["points"] * byte_cursor
        if len(payload) != expected:
            raise PlaneAnalysisError(f"Binary PCD payload length {len(payload)} != expected {expected} bytes.")
        readers = [(byte_offsets[index], struct.Struct("<f" if sizes[index] == 4 else "<d")) for index in indices]
        for start in range(0, len(payload), byte_cursor):
            xyz.append(tuple(reader.unpack_from(payload, start + position)[0] for position, reader in readers))
    else:
        try:
            tokens = payload.decode("ascii").split()
        except UnicodeDecodeError as exc:
            raise PlaneAnalysisError("ASCII PCD payload is not ASCII.") from exc
        expected = dimensions["points"] * token_cursor
        if len(tokens) != expected:
            raise PlaneAnalysisError(f"ASCII PCD payload has {len(tokens)} values; expected {expected}.")
        try:
            for start in range(0, len(tokens), token_cursor):
                xyz.append(tuple(float(tokens[start + token_offsets[index]]) for index in indices))
        except ValueError as exc:
            raise PlaneAnalysisError("ASCII PCD XYZ contains a nonnumeric value.") from exc
    return xyz, {
        "input_file": str(path.resolve()), "input_sha256": hashlib.sha256(raw).hexdigest(),
        **dimensions, "pcd_data": mode[0], "binary_byte_order": "little" if mode == ["binary"] else None,
        "fields": [{"name": name, "size": size, "type": kind, "count": count}
                   for name, size, kind, count in zip(names, sizes, types, counts)],
        "viewpoint": viewpoint, "viewpoint_transform_applied": False,
    }


def _eigen_symmetric(matrix: list[list[float]]) -> tuple[list[float], list[list[float]]]:
    """Jacobi eigendecomposition of a real symmetric 3x3 matrix.

    Scaling first keeps the rotation calculation numerically well behaved.
    Returned eigenvectors correspond to ascending eigenvalues.
    """
    magnitude = max(abs(value) for row in matrix for value in row)
    if not math.isfinite(magnitude) or magnitude <= 0:
        raise PlaneAnalysisError("Degenerate or nonfinite point covariance.")
    a = [[value / magnitude for value in row] for row in matrix]
    vectors = [[float(i == j) for j in range(3)] for i in range(3)]
    for _ in range(64):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda pair: abs(a[pair[0]][pair[1]]))
        if abs(a[p][q]) < 1e-15:
            break
        angle = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
        c, s = math.cos(angle), math.sin(angle)
        app, aqq, apq = a[p][p], a[q][q], a[p][q]
        a[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq
        a[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq
        a[p][q] = a[q][p] = 0.0
        for k in range(3):
            if k != p and k != q:
                akp, akq = a[k][p], a[k][q]
                a[k][p] = a[p][k] = c * akp - s * akq
                a[k][q] = a[q][k] = s * akp + c * akq
            vkp, vkq = vectors[k][p], vectors[k][q]
            vectors[k][p] = c * vkp - s * vkq
            vectors[k][q] = s * vkp + c * vkq
    else:
        raise PlaneAnalysisError("Covariance eigendecomposition did not converge.")
    order = sorted(range(3), key=lambda i: a[i][i])
    values = [a[i][i] * magnitude for i in order]
    if any(value < -magnitude * 1e-12 for value in values):
        raise PlaneAnalysisError("Covariance has invalid negative eigenvalues.")
    return [max(0.0, value) for value in values], [[vectors[k][i] for k in range(3)] for i in order]


def analyze_file(path: Path, xyz_unit: str, roi: tuple[int, int, int, int] | None = None,
                 max_plane_rms_m: float | None = None) -> dict[str, Any]:
    if xyz_unit not in {"m", "mm"}:
        raise PlaneAnalysisError("XYZ unit must be explicitly declared as m or mm.")
    if max_plane_rms_m is not None and (not math.isfinite(max_plane_rms_m) or max_plane_rms_m <= 0):
        raise PlaneAnalysisError("max-plane-rms-m must be finite and positive.")
    xyz, metadata = read_pcd(path)
    width, height = metadata["width"], metadata["height"]
    if roi is not None:
        if height <= 1:
            raise PlaneAnalysisError("Pixel ROI requires an organized PCD with HEIGHT > 1.")
        if (len(roi) != 4 or any(not isinstance(value, int) or isinstance(value, bool) for value in roi)
                or not (0 <= roi[0] < roi[2] <= width and 0 <= roi[1] < roi[3] <= height)):
            raise PlaneAnalysisError("ROI must be half-open u0 v0 u1 v1 inside PCD WIDTH/HEIGHT.")
        selected = [xyz[v * width + u] for v in range(roi[1], roi[3]) for u in range(roi[0], roi[2])]
    else:
        selected = xyz
    factor = 1.0 if xyz_unit == "m" else 0.001
    nonfinite = sum(not all(math.isfinite(value) for value in point) for point in selected)
    zeros = sum(all(value == 0 for value in point) for point in selected)
    points = [tuple(value * factor for value in point) for point in selected
              if all(math.isfinite(value) for value in point) and any(value != 0 for value in point)]
    if len(points) < 3:
        raise PlaneAnalysisError("Need at least three finite, nonzero XYZ points in the selected region.")
    centroid = [math.fsum(point[axis] for point in points) / len(points) for axis in range(3)]
    centered = [tuple(point[i] - centroid[i] for i in range(3)) for point in points]
    covariance = [[math.fsum(point[i] * point[j] for point in centered) / len(points)
                   for j in range(3)] for i in range(3)]
    eigenvalues, eigenvectors = _eigen_symmetric(covariance)
    if eigenvalues[2] <= 0 or eigenvalues[1] <= eigenvalues[2] * 1e-8:
        raise PlaneAnalysisError("Degenerate point geometry: insufficient spread in two independent directions.")
    if eigenvalues[1] - eigenvalues[0] <= eigenvalues[2] * 1e-8:
        raise PlaneAnalysisError("Degenerate plane normal: smallest covariance eigenvalue is not distinct.")
    normal = eigenvectors[0]
    norm = math.hypot(*normal)
    normal = [value / norm for value in normal]
    distance = math.fsum(a * b for a, b in zip(normal, centroid))
    if distance < 0:
        normal = [-value for value in normal]
        distance = -distance
    if distance <= max(1e-12, math.sqrt(eigenvalues[2]) * 1e-10):
        raise PlaneAnalysisError("Plane is too close to the origin to orient its normal toward the plane.")
    residuals = [math.fsum(normal[i] * point[i] for i in range(3)) for point in centered]
    rms = math.sqrt(math.fsum(value * value for value in residuals) / len(residuals))
    passed = rms <= max_plane_rms_m if max_plane_rms_m is not None else None
    return {
        **metadata, "status": "plane_geometry_analyzed", "xyz_unit_declared": xyz_unit,
        "distance_unit": "m", "roi_half_open_uv": list(roi) if roi is not None else None,
        "selected_points": len(selected), "valid_points": len(points), "nonfinite_points_excluded": nonfinite,
        "zero_xyz_points_excluded": zeros, "valid_fraction": len(points) / len(selected),
        "fit_method": "total_least_squares_all_valid_selected_points",
        "outlier_rejection_applied": False, "centroid_m": centroid, "normal": normal,
        "normal_orientation": "from_origin_toward_fitted_plane: dot(normal, centroid) > 0",
        "plane_equation": "dot(normal, point_m) = normal_distance_m",
        "normal_distance_m": distance, "plane_residual_rms_m": rms,
        "max_abs_plane_residual_m": max(abs(value) for value in residuals),
        "covariance_eigenvalues_ascending_m2": eigenvalues,
        "geometry_checks": {"min_second_to_largest_eigenvalue_ratio": 1e-8,
                            "min_smallest_eigenvalue_gap_to_largest_ratio": 1e-8},
        "engineering_plane_rms_screen": {"limit_m": max_plane_rms_m, "passed": passed,
                                         "threshold_source": "operator supplied" if max_plane_rms_m is not None else None},
        "limitations": [
            "Selected points are not independently verified to belong to a physical target plane.",
            "A small plane residual does not establish absolute distance accuracy or a calibrated sensor.",
            "XYZ units are an operator declaration, not inferred or verified from PCD.",
            "Distance is relative to the input XYZ origin; its physical location must be established separately.",
            "No automatic outlier removal, range correction, extrinsic calibration or time synchronization is performed.",
            "Pixel ROI uses stored row-major indices; display flips and undocumented export reordering are not inferred.",
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, nargs="+", required=True, help="one or more PCD files")
    parser.add_argument("--output", type=Path, required=True, help="JSON output; parent must exist")
    parser.add_argument("--xyz-unit", choices=("m", "mm"), required=True, help="explicit declaration of input XYZ units")
    parser.add_argument("--roi", type=int, nargs=4, metavar=("U0", "V0", "U1", "V1"), help="half-open organized-cloud pixel ROI")
    parser.add_argument("--max-plane-rms-m", type=float, help="optional engineering screen; returns 1 on exceedance")
    parser.add_argument("--force", action="store_true", help="replace existing JSON output")
    args = parser.parse_args(argv)
    try:
        resolved = [path.resolve() for path in args.input]
        if len(resolved) != len(set(resolved)):
            raise PlaneAnalysisError("Duplicate input files would bias the frame summary.")
        for path in args.input:
            if args.output.resolve() == path.resolve() or (args.output.exists() and path.exists() and args.output.samefile(path)):
                raise PlaneAnalysisError("Input and output must be different files, even with --force.")
        if args.output.exists() and not args.force:
            raise PlaneAnalysisError("Output already exists; choose another path or use --force.")
        frames = [analyze_file(path, args.xyz_unit, tuple(args.roi) if args.roi is not None else None,
                               args.max_plane_rms_m) for path in args.input]
        distances = [frame["normal_distance_m"] for frame in frames]
        failures = sum(frame["engineering_plane_rms_screen"]["passed"] is False for frame in frames)
        result = {
            "schema_version": 1, "analysis": "lidar-plane-geometry",
            "status": "engineering_plane_rms_screen_failed" if failures else "analysis_completed",
            "frame_count": len(frames), "frames": frames,
            "frame_summary": {"normal_distance_mean_m": statistics.mean(distances),
                              "normal_distance_sample_std_m": statistics.stdev(distances) if len(distances) > 1 else None,
                              "rms_screen_failed_frames": failures,
                              "note": "Frame spread is descriptive; identical scene, fixed pose and temporal independence are not verified."},
        }
        encoded = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        with args.output.open("w" if args.force else "x", encoding="utf-8", newline="\n") as stream:
            stream.write(encoded)
    except (PlaneAnalysisError, OSError, ValueError, OverflowError, struct.error) as exc:
        print(f"Plane analysis failed: {exc}", file=sys.stderr)
        return 2
    print(f"Plane geometry report saved: {args.output.resolve()}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())

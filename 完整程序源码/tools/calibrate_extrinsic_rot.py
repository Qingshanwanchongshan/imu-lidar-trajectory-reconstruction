#!/usr/bin/env python3
"""Fit XT-M60 / H30 rotation and clock offset from a three-axis calibration capture.

Requires NumPy and SciPy. The 2026-12-06 motion schedule defines the stationary
window and validation folds. All input recordings are read-only.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from collections import Counter
from dataclasses import asdict, dataclass
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import sys

if __name__ == "__main__":
    for variable in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
        os.environ.setdefault(variable, "1")
    if not __package__:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from tools.apply_imu_calibration import read_calibration
from tools.live import sender

REPO = Path(__file__).resolve().parents[1]
DEFAULT_IMU_CALIBRATION = REPO / "config/calibration/h30_six_face_20261206.json"
AXES = ("roll", "pitch", "yaw")
IMU_COLUMNS = ("ax_m_s2", "ay_m_s2", "az_m_s2", "gx_rad_s", "gy_rad_s", "gz_rad_s")
ROTATION_HUBER = np.deg2rad(0.6)
PRIMARY_BOUNDS = (-150., 150.)
REQUESTED_BOUNDS = (40., 150.)
SENDER_BOUNDS = (-150., -40.)
GLIM_ROOTFS = "/var/tmp/iire-glim-rootfs-c94b84fe0eb2"
GLIM_REVISION = "2262aafa2369acff6afab2268a7743aec7a7fa49"
GLIM_ROS_REVISION = "4d4ec524ccf1b02aa09b0af2af767ecc54343798"
GLIM_ODOM_FILE = "src/glim/odometry/odometry_estimation_imu.cpp"
GLIM_ODOM = f"https://github.com/koide3/glim/blob/{GLIM_REVISION}/{GLIM_ODOM_FILE}"
GLIM_CONFIG = f"https://github.com/koide3/glim/blob/{GLIM_REVISION}/config/config_sensors.json"
GLIM_ROS = f"https://github.com/koide3/glim_ros2/blob/{GLIM_ROS_REVISION}/src/glim_ros/glim_ros.cpp"


def read_pcd(path: Path) -> tuple[np.ndarray, str]:
    """Read ASCII or little-endian binary PCD and return XYZI in sender's float32 format."""
    header = {}
    with path.open("rb") as stream:
        for line in stream:
            tokens = line.decode("ascii").split()
            if tokens and not tokens[0].startswith("#"):
                header[tokens[0].upper()] = tokens[1:]
                if tokens[0].upper() == "DATA":
                    break
        payload = stream.read()
    fields = header["FIELDS"]
    counts = [int(v) for v in header.get("COUNT", ["1"] * len(fields))]
    point_count = int(header["POINTS"][0])
    types = dict(F="f", I="i", U="u")
    dtype = []
    for name, kind, size, count in zip(fields, header["TYPE"], header["SIZE"], counts, strict=True):
        scalar = "<" + types[kind] + size
        dtype.append((name, scalar) if count == 1 else (name, scalar, (count,)))
    xyz_i = ("x", "y", "z", "intensity")
    if any(name not in fields or counts[fields.index(name)] != 1 for name in xyz_i):
        raise ValueError(f"{path}: expected scalar x, y, z, intensity fields")
    mode = header["DATA"][0].lower()
    if mode == "binary":
        records = np.frombuffer(payload, dtype=dtype)
        if len(records) != point_count:
            raise ValueError(f"{path}: binary payload does not match POINTS")
        points = np.column_stack([records[name] for name in xyz_i])
    elif mode == "ascii":
        columns = np.cumsum([0, *counts])
        records = np.loadtxt(BytesIO(payload), ndmin=2) if point_count else np.empty((0, columns[-1]))
        if records.shape != (point_count, columns[-1]):
            raise ValueError(f"{path}: ASCII payload does not match the declared shape")
        points = records[:, [columns[fields.index(name)] for name in xyz_i]]
    else:
        raise ValueError(f"{path}: unsupported PCD DATA mode {mode}")
    return points.astype("<f4", copy=False), mode


def voxel_centroids(points: np.ndarray, size: float) -> np.ndarray:
    cells = np.floor(points.astype(np.float64) / size).astype(np.int64)
    _, members, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(members, weights=coordinate) / counts for coordinate in points.T])


@dataclass
class Cloud:
    planar_xyz: np.ndarray
    normals: np.ndarray
    tree: cKDTree

    @classmethod
    def prepare(cls, xyz: np.ndarray, voxel: float) -> Cloud:
        xyz = voxel_centroids(xyz, voxel)
        if len(xyz) < 16:
            return cls(xyz[:0], xyz[:0], cKDTree(xyz[:0]))
        _, indices = cKDTree(xyz).query(xyz, k=16)
        neighbors = xyz[indices]
        centered = neighbors - neighbors.mean(axis=1, keepdims=True)
        covariance = centered.transpose(0, 2, 1) @ centered / neighbors.shape[1]
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        small, middle, large = eigenvalues.T
        planar = (small <= 0.12 * middle) & (middle >= 0.12 * large) & (middle > 1e-8)
        planar_xyz = xyz[planar]
        return cls(planar_xyz, eigenvectors[planar, :, 0], cKDTree(planar_xyz))


@dataclass
class Registration:
    rotvec: np.ndarray
    translation: np.ndarray
    inlier_fraction: float
    rmse_m: float
    normal_condition: float
    jacobian_condition: float
    inliers: int
    converged: bool
    status: str


def p2plane_icp(target: Cloud, source: Cloud) -> Registration:
    """Estimate p_target = R @ p_source + t from LiDAR alone, initialized at identity."""
    rotation, translation = Rotation.identity(), np.zeros(3)
    if len(source.planar_xyz) < 60 or len(target.planar_xyz) < 60:
        return Registration(np.zeros(3), translation, 0., np.inf, np.inf, np.inf, 0, False, "few_points")

    def correspond(max_distance: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        xyz = rotation.apply(source.planar_xyz) + translation
        source_normals = rotation.apply(source.normals)
        distance, index = target.tree.query(xyz, k=3, distance_upper_bound=max_distance)
        candidate = target.normals[np.minimum(index, len(target.normals) - 1)]
        cosine = np.einsum("ik,ijk->ij", source_normals, candidate)
        compatible = np.isfinite(distance) & (abs(cosine) >= 0.85)
        matched = np.any(compatible, axis=1)
        xyz = xyz[matched]
        index = index[matched, np.argmax(compatible[matched], axis=1)]
        normal = target.normals[index]
        residual = np.einsum("ij,ij->i", normal, xyz - target.planar_xyz[index])
        return xyz, normal, residual

    converged = False
    for max_distance, huber, iterations in ((0.34, 0.04, 14), (0.15, 0.018, 20)):
        converged = False
        for _ in range(iterations):
            xyz, normal, residual = correspond(max_distance)
            if len(xyz) < 60:
                break
            jacobian = np.column_stack([np.cross(xyz, normal), normal])
            sqrt_weight = np.sqrt(np.minimum(1., huber / np.maximum(abs(residual), 1e-12)))
            step, _, rank, _ = np.linalg.lstsq(jacobian * sqrt_weight[:, None], -residual * sqrt_weight, rcond=None)
            if rank < 6:
                break
            increment = Rotation.from_rotvec(step[:3])
            rotation = increment * rotation
            translation = increment.apply(translation) + step[3:]
            if np.linalg.norm(step[:3]) < 6e-5 and np.linalg.norm(step[3:]) < 6e-5:
                converged = True
                break

    xyz, normal, residual = correspond(0.15)
    inlier = np.abs(residual) <= 0.045
    xyz, normal, residual = xyz[inlier], normal[inlier], residual[inlier]
    fraction = len(residual) / len(source.planar_xyz)
    rmse = np.sqrt(np.mean(residual ** 2)) if len(residual) else np.inf
    radius = np.sqrt(np.mean(np.sum(xyz ** 2, axis=1))) if len(xyz) else 1.
    normal_condition = np.linalg.cond(normal) if len(normal) >= 6 else np.inf
    jacobian = np.column_stack([np.cross(xyz, normal) / radius, normal])
    jacobian_condition = np.linalg.cond(jacobian) if len(jacobian) >= 6 else np.inf
    status = "ok"
    if len(residual) < 60 or fraction < 0.30:
        status = "low_overlap"
    elif normal_condition > 15 or jacobian_condition > 35:
        status = "degenerate"
    elif rmse > 0.028:
        status = "high_rmse"
    elif not converged:
        status = "nonconverged"
    return Registration(rotation.as_rotvec(), translation, fraction, rmse, normal_condition,
                        jacobian_condition, len(residual), converged, status)


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def register_recording(capture: Path, lidar_rows: list[dict], voxel: float, jobs: int):
    def prepare(row: dict):
        raw, mode = read_pcd(capture / row["pointcloud_path"])
        with np.load(capture / row["range_path"]) as archive:
            valid = archive["valid_range"].reshape(-1)
        # Match sender's valid-range mask, then add WT-3's explicit far range before gating.
        with np.errstate(over="ignore", invalid="ignore"):
            valid = valid & (np.linalg.norm(raw[:, :3], axis=1) <= 10.)
            try:
                filtered, fallback = sender.filter_lidar_points(raw, valid, min_intensity=5.)
            except ValueError as error:
                if str(error) != "M60 frame has no valid points":
                    raise
                filtered, fallback = np.empty((0, 4), dtype=np.float32), False
        return Cloud.prepare(filtered[:, :3], voxel), mode, fallback

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        prepared = list(pool.map(prepare, lidar_rows))
        clouds, modes, fallback = zip(*prepared, strict=True)
        print(f"Prepared {len(clouds)} clouds ({sum(fallback)} intensity fallbacks)", flush=True)
        results = {}
        for span in (1, 2):
            def register(index: int) -> Registration:
                return p2plane_icp(clouds[index], clouds[index + span])

            results[span] = list(pool.map(register, range(len(clouds) - span)))
            accepted = sum(pair.status == "ok" for pair in results[span])
            print(f"ICP span {span}: {accepted}/{len(results[span])} accepted", flush=True)
    return results, dict(pcd_modes=sorted(set(modes)), intensity_fallback_frames=sum(fallback))


def write_registrations(path: Path, results: dict[int, list[Registration]]) -> None:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["span", "index_start", "index_end", *Registration.__dataclass_fields__])
        for span, pairs in results.items():
            for index, pair in enumerate(pairs):
                fields = asdict(pair)
                fields["rotvec"] = json.dumps(pair.rotvec.tolist())
                fields["translation"] = json.dumps(pair.translation.tolist())
                writer.writerow([span, index, index + span, *fields.values()])


def read_registrations(path: Path, frame_count: int) -> dict[int, list[Registration]]:
    results = {1: [], 2: []}
    for row in read_csv(path):
        span = int(row["span"])
        if int(row["index_start"]) != len(results[span]) or int(row["index_end"]) - span != len(results[span]):
            raise ValueError(f"{path}: inconsistent pair ordering")
        results[span].append(Registration(
            np.array(json.loads(row["rotvec"])), np.array(json.loads(row["translation"])),
            float(row["inlier_fraction"]), float(row["rmse_m"]), float(row["normal_condition"]),
            float(row["jacobian_condition"]), int(row["inliers"]), row["converged"] == "True", row["status"],
        ))
    if any(len(pairs) != frame_count - span for span, pairs in results.items()):
        raise ValueError(f"{path}: pair count disagrees with LiDAR index")
    return results


class GyroIntegral:
    """Piecewise-linear gyro with exact interval clipping and SO(3) midpoint steps."""

    def __init__(self, time: np.ndarray, gyro: np.ndarray):
        if len(time) < 2 or np.any(np.diff(time) <= 0):
            raise ValueError("Gyro requires a strictly increasing clock and at least two samples")
        self.time = time
        self.gyro = gyro
        self.width = np.diff(time)
        steps = Rotation.from_rotvec((gyro[:-1] + gyro[1:]) * (self.width[:, None] / 2))
        accumulator = Rotation.identity()
        quaternions = np.empty((len(time), 4))
        quaternions[0] = accumulator.as_quat()
        for index, step in enumerate(steps, start=1):
            accumulator = accumulator * step
            quaternions[index] = accumulator.as_quat()
        self.prefix = Rotation.from_quat(quaternions)

    def interval(self, start: np.ndarray, end: np.ndarray) -> Rotation:
        start, end = np.atleast_1d(start), np.atleast_1d(end)
        if start.shape != end.shape or np.any((start < self.time[0]) | (end > self.time[-1]) | (end <= start)):
            raise ValueError("Integration interval lies outside IMU coverage or has nonpositive length")
        first = np.minimum(np.searchsorted(self.time, start, side="right") - 1, len(self.time) - 2)
        last = np.minimum(np.searchsorted(self.time, end, side="right") - 1, len(self.time) - 2)
        left_width = start - self.time[first]
        right_width = end - self.time[last]
        w_start = self.gyro[first] + (self.gyro[first + 1] - self.gyro[first]) * (
            left_width / self.width[first])[:, None]
        w_end = self.gyro[last] + (self.gyro[last + 1] - self.gyro[last]) * (
            right_width / self.width[last])[:, None]
        same = first == last
        quaternions = np.empty((len(start), 4))
        if np.any(same):
            quaternions[same] = Rotation.from_rotvec(
                (w_start[same] + w_end[same]) * ((end[same] - start[same]) / 2)[:, None]).as_quat()
        across = ~same
        if np.any(across):
            next_knot, end_knot = first[across] + 1, last[across]
            left = Rotation.from_rotvec((w_start[across] + self.gyro[next_knot]) * (
                (self.time[next_knot] - start[across]) / 2)[:, None])
            inside = self.prefix[next_knot].inv() * self.prefix[end_knot]
            right = Rotation.from_rotvec((self.gyro[end_knot] + w_end[across]) * (right_width[across] / 2)[:, None])
            quaternions[across] = (left * inside * right).as_quat()
        return Rotation.from_quat(quaternions)


def mean_duplicate_timestamps(time: np.ndarray, gyro: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    unique, group, count = np.unique(time, return_inverse=True, return_counts=True)
    merged = np.column_stack([np.bincount(group, weights=axis) / count for axis in gyro.T])
    return unique, merged


def kabsch_irls(imu_log: np.ndarray, lidar_log: np.ndarray, huber: float) -> Rotation:
    """Solve the uncentered vector relation phi_lidar = R_LI @ phi_imu."""
    weights = np.ones(len(imu_log))
    for _ in range(12):
        u, _, vt = np.linalg.svd(lidar_log.T @ (imu_log * weights[:, None]))
        u[:, -1] *= np.linalg.det(u @ vt)
        rotation = Rotation.from_matrix(u @ vt)
        magnitude = np.linalg.norm(lidar_log - rotation.apply(imu_log), axis=1)
        new_weights = np.minimum(1., huber / np.maximum(magnitude, 1e-12))
        if np.max(np.abs(new_weights - weights)) < 1e-5:
            break
        weights = new_weights
    return rotation


def so3_error(lidar_inverse: Rotation, imu_log: np.ndarray, rotation: Rotation) -> np.ndarray:
    return (lidar_inverse * Rotation.from_rotvec(rotation.apply(imu_log))).as_rotvec()


def huber_residual(residual: np.ndarray, huber: float) -> np.ndarray:
    """Scale each vector so its squared norm is twice the radial Huber loss."""
    magnitude = np.linalg.norm(residual, axis=1)
    tail = magnitude > huber
    scaled = residual.copy()
    scaled[tail] *= (np.sqrt(huber * (2 * magnitude[tail] - huber)) / magnitude[tail])[:, None]
    return scaled


def refine_rotation(estimate: Rotation, lidar_inverse: Rotation,
                    imu_log: np.ndarray, huber: float) -> Rotation:
    def residual(delta: np.ndarray) -> np.ndarray:
        rotation = Rotation.from_rotvec(delta) * estimate
        return huber_residual(so3_error(lidar_inverse, imu_log, rotation), huber).ravel()

    solution = least_squares(residual, np.zeros(3), diff_step=1e-5,
                             ftol=1e-10, xtol=1e-10, gtol=1e-10, max_nfev=25)
    return Rotation.from_rotvec(solution.x) * estimate


@dataclass
class Fit:
    dt_ms: float
    rotation: Rotation
    robust_cost_deg2: float
    at_grid_boundary: bool
    time_profile_deg2: dict[float, float]


class CalibrationProblem:
    def __init__(self, start: np.ndarray, end: np.ndarray, lidar_log: np.ndarray,
                 gyro: GyroIntegral, huber: float = ROTATION_HUBER):
        self.start, self.end, self.lidar_log = start, end, lidar_log
        self.lidar_inverse = Rotation.from_rotvec(lidar_log).inv()
        self.gyro, self.huber = gyro, huber
        self.cache: dict[float, np.ndarray] = {}

    def imu_log(self, dt_ms: float) -> np.ndarray:
        if dt_ms not in self.cache:
            shift = dt_ms * 1e-3
            self.cache[dt_ms] = self.gyro.interval(self.start + shift, self.end + shift).as_rotvec()
        return self.cache[dt_ms]

    def evaluate(self, dt_ms: float, indices: np.ndarray, exact: bool) -> tuple[float, Rotation]:
        imu = self.imu_log(dt_ms)[indices]
        lidar_inverse = self.lidar_inverse[indices]
        rotation = kabsch_irls(imu, self.lidar_log[indices], self.huber)
        if exact:
            rotation = refine_rotation(rotation, lidar_inverse, imu, self.huber)
        residual = huber_residual(so3_error(lidar_inverse, imu, rotation), self.huber)
        return np.mean(np.sum(np.rad2deg(residual) ** 2, axis=1)), rotation

    def fit(self, indices: np.ndarray, bounds: tuple[float, float],
            fixed: float | None = None, exact_search: bool = True) -> Fit:
        if len(indices) < 3:
            raise ValueError("Fewer than three excited pairs in the fitting set")
        low, high = bounds
        if fixed is not None:
            cost, rotation = self.evaluate(fixed, indices, exact=True)
            return Fit(fixed, rotation, cost, False, {fixed: cost})
        coarse_grid = np.unique(np.append(np.arange(low, high, 2.), high))
        profile = {float(dt): self.evaluate(dt, indices, exact=False)[0] for dt in coarse_grid}
        best_coarse = min(profile, key=profile.get)
        fine_grid = np.arange(max(low, best_coarse - 2.), min(high, best_coarse + 2.) + 0.01, .5)
        refined = {float(dt): self.evaluate(dt, indices, exact=exact_search) for dt in fine_grid}
        best_dt = min(refined, key=lambda dt: refined[dt][0])
        profile.update({dt: value[0] for dt, value in refined.items()})
        if exact_search:
            cost, rotation = refined[best_dt]
        else:
            cost, rotation = self.evaluate(best_dt, indices, exact=True)
        return Fit(best_dt, rotation, cost, best_dt in bounds, dict(sorted(profile.items())))

    def compare(self, indices: np.ndarray, fit: Fit) -> dict:
        inverse = self.lidar_inverse[indices]
        imu = self.imu_log(fit.dt_ms)[indices]
        before = error_metrics(so3_error(inverse, imu, Rotation.identity()))
        after = error_metrics(so3_error(inverse, imu, fit.rotation))
        axis_delta = {axis: {metric: before[axis][metric] - after[axis][metric]
                             for metric in ("mean", "median", "p95")} for axis in AXES}
        return dict(pairs=len(indices), identity=before, calibrated=after,
                    axis_improvement_deg=axis_delta)

    def solution(self, indices: np.ndarray, fit: Fit) -> dict:
        rotation, dt_ms = fit.rotation, fit.dt_ms
        return dict(
            **rotation_metrics(rotation),
            dt_ms=dt_ms, sender_imu_time_offset_ms=-dt_ms,
            at_grid_boundary=fit.at_grid_boundary, objective_deg2=fit.robust_cost_deg2,
            time_profile_deg2=fit.time_profile_deg2,
            fit_residual=self.compare(indices, fit),
            observability=dict(imu=excitation(self.imu_log(dt_ms)[indices]),
                               lidar=excitation(self.lidar_log[indices])),
        )


def summary(values: np.ndarray) -> dict:
    return dict(mean=float(np.mean(values)), median=float(np.median(values)),
                p95=float(np.percentile(values, 95)))


def error_metrics(errors: np.ndarray) -> dict:
    errors_deg = np.rad2deg(errors)
    result = {"geodesic": summary(np.linalg.norm(errors_deg, axis=1))}
    return result | {axis: summary(abs(errors_deg[:, i])) for i, axis in enumerate(AXES)}


def rotation_metrics(rotation: Rotation) -> dict:
    return dict(roll_pitch_yaw_deg=rotation.as_euler("xyz", degrees=True).tolist(),
                quaternion_xyzw=rotation.as_quat(canonical=True).tolist(),
                matrix=rotation.as_matrix().tolist())


def excitation(log: np.ndarray) -> dict:
    singular = np.linalg.svd(log, compute_uv=False)
    return dict(singular_values_rad=singular.tolist(),
                condition_number=float(singular[0] / singular[-1]) if singular[-1] > 0 else None)


def bootstrap(problem: CalibrationProblem, indices: np.ndarray, fit: Fit,
              bounds: tuple[float, float], samples: int, block_seconds: float = 1.) -> dict:
    """Resample one-second time blocks so shared and nearby LiDAR frames travel together."""
    consecutive_blocks = np.floor((problem.start[indices] - problem.start[indices][0]) / block_seconds)
    blocks = [indices[consecutive_blocks == group] for group in np.unique(consecutive_blocks)]
    rng = np.random.default_rng(20261206)
    draws = []
    for _ in range(samples):
        resampled = np.concatenate([blocks[i] for i in rng.integers(0, len(blocks), len(blocks))])
        resampled_fit = problem.fit(resampled, bounds, exact_search=False)
        draws.append([resampled_fit.dt_ms, *resampled_fit.rotation.as_euler("xyz", degrees=True)])
    values = np.asarray(draws)
    reference_angles = fit.rotation.as_euler("xyz", degrees=True)
    values[:, 1:] = reference_angles + (values[:, 1:] - reference_angles + 180.) % 360. - 180.
    deviations = values.std(axis=0, ddof=1)
    return dict(samples=samples, block_seconds=block_seconds, nonempty_blocks=len(blocks),
                sigma_dt_ms=float(deviations[0]), sigma_roll_pitch_yaw_deg=deviations[1:].tolist(),
                percentile_2_5_97_5=np.percentile(values, [2.5, 97.5], axis=0).T.tolist(),
                boundary_count=int(np.count_nonzero(np.isin(values[:, 0], bounds))))


def capture_clocks(lidar_rows: list[dict], imu_rows: list[dict], origin_ns: int) -> tuple:
    ref_host_ns = int(lidar_rows[0]["t_host_ns"])
    modes = {"device_rebuilt": {}, "host": {}}
    diagnostics = {"reference_host_ns": ref_host_ns, "schedule_origin_host_ns": origin_ns}
    for name, rows in (("lidar", lidar_rows), ("imu", imu_rows)):
        rebuilt, diagnostics[name] = sender.reconstruct_device_timestamps(rows, ref_host_ns)
        raw = np.array([int(row["t_host_ns"]) for row in rows], dtype=np.int64)
        modes["device_rebuilt"][name] = (np.array(rebuilt) - origin_ns) * 1e-9
        modes["host"][name] = (raw - origin_ns) * 1e-9
        diagnostics[name]["host_minus_rebuilt_ms"] = summary((raw - rebuilt) / 1e6)
        diagnostics[name]["host_duplicate_count"] = len(raw) - len(np.unique(raw))
        diagnostics[name]["rebuilt_duplicate_count"] = len(rebuilt) - len(set(rebuilt))
        diagnostics[name]["host_max_gap_ms"] = float(np.max(np.diff(raw)) / 1e6)
        diagnostics[name]["rebuilt_max_gap_ms"] = float(np.max(np.diff(rebuilt)) / 1e6)
    return modes, diagnostics


def registration_stats(pairs: list[Registration], starts: np.ndarray) -> dict:
    accepted = [p for p in pairs if p.status == "ok"]
    stationary = [p for p, time in zip(pairs, starts, strict=True)
                  if p.status == "ok" and 0 <= time < 5]
    messages = Counter(p.status for p in pairs)
    return dict(
        counts=dict(messages), total=len(pairs),
        inlier_fraction=summary(np.array([p.inlier_fraction for p in accepted])),
        rmse_m=summary(np.array([p.rmse_m for p in accepted])),
        normal_condition=summary(np.array([p.normal_condition for p in accepted])),
        jacobian_condition=summary(np.array([p.jacobian_condition for p in accepted])),
        stationary_pair_rotation_deg=summary(np.rad2deg([np.linalg.norm(p.rotvec) for p in stationary])),
    )


def span_comparison(registrations: dict[int, list[Registration]]) -> dict:
    differences = []
    for index, direct in enumerate(registrations[2]):
        first, second = registrations[1][index:index + 2]
        if {direct.status, first.status, second.status} == {"ok"}:
            composed = Rotation.from_rotvec(first.rotvec) * Rotation.from_rotvec(second.rotvec)
            differences.append((Rotation.from_rotvec(direct.rotvec).inv() * composed).magnitude())
    return dict(pairs=len(differences), direct_vs_composed_deg=summary(np.rad2deg(differences)))


def make_problem(clock: dict, samples: np.ndarray, pairs: list[Registration], span: int,
                 residual_gyro_bias: np.ndarray) -> tuple[CalibrationProblem, np.ndarray, np.ndarray]:
    time, gyro = mean_duplicate_timestamps(clock["imu"], samples[:, 3:] - residual_gyro_bias)
    integral = GyroIntegral(time, gyro)
    start, end = clock["lidar"][:-span], clock["lidar"][span:]
    good = np.array([pair.status == "ok" for pair in pairs])
    good &= (start + PRIMARY_BOUNDS[0] * 1e-3 >= time[0]) & (end + PRIMARY_BOUNDS[1] * 1e-3 <= time[-1])
    good &= end > start
    problem = CalibrationProblem(start[good], end[good], np.array([p.rotvec for p in pairs])[good], integral)
    excited = np.flatnonzero(np.linalg.norm(problem.imu_log(0.), axis=1) > np.deg2rad(1.))
    return problem, excited, np.flatnonzero(good)[excited]


def cross_validate(problem: CalibrationProblem, indices: np.ndarray, bounds: tuple[float, float]) -> dict:
    start, end = problem.start[indices], problem.end[indices]
    splits = {
        "first_60pct_to_last_40pct": ((0., 36.), (36., 60.)),
        "single_axis_to_figure_eight": ((6., 42.), (42., 54.)),
    }
    guard = max(abs(dt) for dt in PRIMARY_BOUNDS) * 1e-3
    results = {}
    for name, (fit_window, val_window) in splits.items():
        train = indices[(start >= fit_window[0] + guard) & (end < fit_window[1] - guard)]
        validation = indices[(start >= val_window[0] + guard) & (end < val_window[1] - guard)]
        if len(validation) == 0:
            raise ValueError(f"No qualified pairs in validation fold {name}")
        fit = problem.fit(train, bounds)
        historical = problem.fit(train, SENDER_BOUNDS, fixed=-95.)
        results[name] = dict(
            fit_window_s=list(fit_window), validation_window_s=list(val_window),
            guard_s_at_each_fold_edge=guard,
            solution=problem.solution(train, fit),
            validation=problem.compare(validation, fit),
            fixed_sender_95ms_solution=problem.solution(train, historical),
            fixed_sender_95ms_validation=problem.compare(validation, historical),
        )
    return results


def fit_variants(problem: CalibrationProblem, indices: np.ndarray, compare_signs: bool = True) -> tuple[dict, Fit]:
    free = problem.fit(indices, PRIMARY_BOUNDS)
    fixed_sender = problem.fit(indices, SENDER_BOUNDS, fixed=-95.)
    fits = {"free_signed": free, "fixed_sender_plus_95ms": fixed_sender}
    if compare_signs:
        fits |= {
            "requested_plus_40_to_150ms": problem.fit(indices, REQUESTED_BOUNDS),
            "fixed_integration_plus_95ms": problem.fit(indices, REQUESTED_BOUNDS, fixed=95.),
            "sender_plus_40_to_150ms": problem.fit(indices, SENDER_BOUNDS),
        }
    return {name: problem.solution(indices, fit) for name, fit in fits.items()}, free


def glim_direction_evidence() -> dict:
    """Return the upstream source locations verified for the archived calibration."""
    return dict(
        direction="T_L_from_I", point_equation="p_L = R_LI @ p_I + t_LI",
        angular_rate_equation="omega_L = R_LI @ omega_I",
        tuple_order=["tx", "ty", "tz", "qx", "qy", "qz", "qw"],
        verified_rootfs=GLIM_ROOTFS, rootfs_source_relative="root/ros2_ws/src",
        core_revision=GLIM_REVISION, ros_revision=GLIM_ROS_REVISION,
        evidence=[
            dict(file="glim/config/config_sensors.json", lines=[32, 34], url=f"{GLIM_CONFIG}#L32-L34",
                 text="SE3 poses are written in the TUM format; p_lidar = T_lidar_imu * p_imu"),
            dict(file=f"glim/{GLIM_ODOM_FILE}", lines=[39, 39], url=f"{GLIM_ODOM}#L39",
                 text='sensor_config.param<Eigen::Isometry3d>("sensors", "T_lidar_imu", ...)'),
            dict(file=f"glim/{GLIM_ODOM_FILE}", lines=[186, 187], url=f"{GLIM_ODOM}#L186-L187",
                 text="T_lidar_imu = init_state->T_lidar_imu; T_imu_lidar = T_lidar_imu.inverse();"),
            dict(file=f"glim/{GLIM_ODOM_FILE}", lines=[316, 318], url=f"{GLIM_ODOM}#L316-L318",
                 text="T_world_lidar = T_world_imu * T_imu_lidar"),
            dict(file="glim_ros2/src/glim_ros/glim_ros.cpp", lines=[243, 243], url=f"{GLIM_ROS}#L243",
                 text="imu_stamp = msg->header.stamp.sec + msg->header.stamp.nanosec / 1e9 + imu_time_offset;"),
        ],
    )


def solve_capture(capture: Path, calibration: Path, bootstrap_samples: int, jobs: int,
                  icp_cache_dir: Path | None = None, reuse_icp: bool = False) -> dict:
    lidar_rows = read_csv(capture / "lidar_index.csv")
    imu_rows = read_csv(capture / "imu/decoded.csv")
    if any(row["tlv_valid"] != "True" for row in imu_rows):
        raise ValueError("Invalid source IMU frame; sender replay refuses this input")
    session = json.loads((capture / "session.json").read_text(encoding="utf-8-sig"))
    lidar_info = session["lidar"]
    if (lidar_info["coordinate_mode"], lidar_info["mount_pose"], lidar_info["axis_transform_applied_on_disk"]) != (
            "car", "connector_down", False):
        raise ValueError("Calibration requires XT-M60 raw Car data with connector down")

    clock, clock_info = capture_clocks(lidar_rows, imu_rows, session["requested_window_start_host_ns"])
    params, calibration_digest = read_calibration(calibration)
    imu_samples = np.array([sender.apply_imu_calibration_sample([row[c] for c in IMU_COLUMNS], params)
                            for row in imu_rows])
    rebuilt = clock["device_rebuilt"]
    quiet = (rebuilt["imu"] >= 0.) & (rebuilt["imu"] < 5.)
    static_samples = imu_samples[quiet]
    if len(static_samples) < 2:
        raise ValueError("Calibration requires at least two IMU samples in the first five stationary seconds")
    additional_bias = static_samples[:, 3:].mean(axis=0)
    session_bias = dict(
        stationary_window_s=[0., 5.], samples=len(static_samples),
        six_face_bias_rad_s=list(params["gyroscope_bias_rad_s"]),
        bg_session_residual_rad_s=additional_bias.tolist(),
        bg_session_residual_deg_s=np.rad2deg(additional_bias).tolist(),
        combined_bias_rad_s=(params["gyroscope_bias_rad_s"] + additional_bias).tolist(),
        corrected_static_accel_mean_m_s2=static_samples[:, :3].mean(axis=0).tolist(),
        corrected_static_accel_std_m_s2=static_samples[:, :3].std(axis=0, ddof=1).tolist(),
        corrected_static_gyro_std_rad_s=static_samples[:, 3:].std(axis=0, ddof=1).tolist(),
    )

    fingerprint = dict(lidar_index_sha256=sha256((capture / "lidar_index.csv").read_bytes()).hexdigest(),
                       capture_id=session["session_id"], icp_revision=2, voxel_m=0.08)
    if reuse_icp:
        if icp_cache_dir is None:
            raise ValueError("ICP cache directory required to reuse pairs")
        registration_file = icp_cache_dir / "icp_pairs.csv"
        registration_meta = icp_cache_dir / "icp_metadata.json"
        icp_info = json.loads(registration_meta.read_text(encoding="utf-8"))
        if icp_info.get("fingerprint") != fingerprint:
            raise ValueError("ICP cache does not match this capture and algorithm revision; rerun without --reuse-icp")
        registrations = read_registrations(registration_file, len(lidar_rows))
    else:
        registrations, icp_info = register_recording(capture, lidar_rows, fingerprint["voxel_m"], jobs)
        icp_info["fingerprint"] = fingerprint
        if icp_cache_dir is not None:
            icp_cache_dir.mkdir(parents=True, exist_ok=True)
            write_registrations(icp_cache_dir / "icp_pairs.csv", registrations)
            (icp_cache_dir / "icp_metadata.json").write_text(
                json.dumps(icp_info, indent=2, allow_nan=False) + "\n", encoding="utf-8",
            )
    if icp_cache_dir is not None:
        icp_info["pair_csv"] = str(icp_cache_dir / "icp_pairs.csv")
    icp_info |= dict(
        voxel_m=fingerprint["voxel_m"], minimum_intensity=5., depth_limits_m=[0.15, 10.],
        per_span={str(span): registration_stats(pairs, rebuilt["lidar"][:-span])
                  for span, pairs in registrations.items()},
        comparison=span_comparison(registrations),
    )

    analyses = {}
    for span in (2, 1):
        pairs = registrations[span]
        problem, excited, frame_indices = make_problem(rebuilt, imu_samples, pairs, span, np.zeros(3))
        variants, primary = fit_variants(problem, excited)
        print(f"Span {span}: {len(excited)} excited pairs, signed dt {primary.dt_ms:g} ms", flush=True)
        session_problem, session_excited, _ = make_problem(rebuilt, imu_samples, pairs, span, additional_bias)
        host_problem, host_excited, host_indices = make_problem(clock["host"], imu_samples, pairs, span, np.zeros(3))
        # Fit nuisance comparisons on identical frame pairs despite host batching and threshold crossings.
        common = np.intersect1d(frame_indices, host_indices, assume_unique=True)
        rebuilt_common = excited[np.searchsorted(frame_indices, common)]
        host_common = host_excited[np.searchsorted(host_indices, common)]
        session_fit, _ = fit_variants(session_problem, excited)
        host_fit, _ = fit_variants(host_problem, host_common)
        rebuilt_fit, _ = fit_variants(problem, rebuilt_common)
        boot = bootstrap(problem, excited, primary, PRIMARY_BOUNDS, bootstrap_samples)
        analyses[str(span)] = dict(
            device_rebuilt_six_face=variants,
            device_rebuilt_six_face_plus_session_bias=session_fit,
            session_bias_comparison_pairs=len(excited),
            session_bias_excitation_count=len(session_excited),
            host_six_face_common_pairs=host_fit,
            device_rebuilt_six_face_common_pairs=rebuilt_fit,
            bootstrap=boot,
            cross_validation=cross_validate(problem, excited, PRIMARY_BOUNDS),
            cross_validation_requested_positive=cross_validate(problem, excited, REQUESTED_BOUNDS),
        )
    primary = analyses["2"]["device_rebuilt_six_face"]["free_signed"]
    config = json.loads((REPO / "config/glim_cpu/config_sensors.json").read_text(encoding="utf-8"))
    translation = config["sensors"]["T_lidar_imu"][:3]
    return dict(
        schema_version=1, capture=str(capture), lidar_frames=len(lidar_rows), imu_frames=len(imu_rows),
        imu_calibration_path=str(calibration), imu_calibration_sha256=calibration_digest,
        imu_calibration_parameters=params, clock_reconstruction=clock_info, session_bias=session_bias,
        lidar_icp=icp_info, glim_direction_verification=glim_direction_evidence(),
        method=dict(
            lidar_increment="p_L,k = Delta_R_L,k @ p_L,k+span + Delta_t_L,k",
            extrinsic="Delta_R_L = R_LI @ Delta_R_I @ R_LI.T",
            euler="extrinsic xyz (roll, pitch, yaw), R = Rz(yaw) @ Ry(pitch) @ Rx(roll)",
            dt_ms="added to both LiDAR endpoints when interpolating the unshifted IMU timeline",
            sender_imu_time_offset_ms="added to IMU stamps before replay; equals -dt_ms",
            offset_search_ms=[list(REQUESTED_BOUNDS), list(SENDER_BOUNDS), list(PRIMARY_BOUNDS)],
            coarse_ms=2., fine_ms=.5, huber_deg=float(np.rad2deg(ROTATION_HUBER)),
            motion_threshold_deg=1., motion_threshold_reference_dt_ms=0.,
            validation_pair_boundary_rule="both LiDAR endpoints must lie inside the fold with 150 ms guards",
        ),
        primary_span_frames=2, analyses_by_span_frames=analyses,
        T_lidar_imu=translation + primary["quaternion_xyzw"],
        translation_source="config/glim_cpu/config_sensors.json, existing bracket CAD value",
        dt_ms=primary["dt_ms"], sender_imu_time_offset_ms=primary["sender_imu_time_offset_ms"],
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, required=True, help="raw three-axis capture directory")
    parser.add_argument("--imu-calibration", type=Path, default=DEFAULT_IMU_CALIBRATION,
                        help="six-face IMU calibration JSON (default: repository H30 fit)")
    parser.add_argument("--output-json", type=Path, required=True, help="detailed calibration result JSON")
    parser.add_argument("--output-report", type=Path, required=True, help="calibration report in Markdown")
    parser.add_argument("--bootstrap", type=int, default=200)
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--icp-cache-dir", type=Path, help="optional directory for ICP pairs CSV and metadata")
    parser.add_argument("--reuse-icp", action="store_true", help="read the existing cache without rewriting it")
    args = parser.parse_args()
    if args.bootstrap < 2 or args.jobs < 1:
        parser.error("--bootstrap must be at least 2 and --jobs must be positive")
    capture = args.capture.resolve()
    calibration = args.imu_calibration.resolve()
    result_path = args.output_json.resolve()
    report_path = args.output_report.resolve()
    cache_dir = args.icp_cache_dir.resolve() if args.icp_cache_dir is not None else None
    if args.reuse_icp and cache_dir is None:
        parser.error("--reuse-icp requires --icp-cache-dir")
    outputs = [result_path, report_path]
    if cache_dir is not None:
        outputs.extend((cache_dir / "icp_pairs.csv", cache_dir / "icp_metadata.json"))
    outputs = [path.resolve() for path in outputs]
    if len(set(outputs)) != len(outputs):
        parser.error("result and cache paths must be distinct")
    if any(path == calibration or path.is_relative_to(capture) for path in outputs):
        parser.error("output paths must be outside --capture and separate from --imu-calibration")
    result = solve_capture(capture, calibration, args.bootstrap, args.jobs, cache_dir, args.reuse_icp)
    payloads = (
        (result_path, json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n"),
        (report_path, report_text(result)),
    )
    for path, payload in payloads:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(payload, encoding="utf-8", newline="\n")
    print(f"Wrote {result_path} and {report_path}", flush=True)


def triplet(values) -> str:
    return " / ".join(f"{value:.3f}" for value in values)


def report_text(result: dict) -> str:
    analyses = result["analyses_by_span_frames"]
    main = analyses["2"]
    solutions = main["device_rebuilt_six_face"]
    free = solutions["free_signed"]
    boot = main["bootstrap"]
    tuple_string = "[" + ", ".join(f"{v:.10g}" for v in result["T_lidar_imu"]) + "]"
    direction = result["glim_direction_verification"]
    lines = [
        "# XT-M60 / H30 旋转外参与时间偏移标定",
        "",
        f"实采 {result['lidar_frames']} 帧 LiDAR 和 {result['imu_frames']:,} 条有效 IMU。"
        f"跨两帧点到面 ICP 与六面标定主解的 Roll / Pitch / Yaw 为 **{triplet(free['roll_pitch_yaw_deg'])}°**。"
        f"{boot['samples']} 次时间块 Bootstrap 的 1σ 为 **{triplet(boot['sigma_roll_pitch_yaw_deg'])}°**。",
        f"积分窗口最优偏移为 **{free['dt_ms']:+g} ms**，对应 sender **{free['sender_imu_time_offset_ms']:+g} ms**"
        f"（Bootstrap 1σ {boot['sigma_dt_ms']:.2f} ms）。",
        "",
        "~~~json",
        f'"T_lidar_imu": {tuple_string}',
        "~~~",
        "",
        "平移使用现有支架 CAD 初值，单位为米。旋转采用 SciPy 外旋 xyz，"
        "即 Rz(yaw) × Ry(pitch) × Rx(roll)。",
        "",
        "## GLIM 方向与时间符号",
        "",
        f"2026-12-06 标定核验的 WSL 镜像 {direction['verified_rootfs']} 下的 root/ros2_ws/src/glim"
        f" 为提交 {GLIM_REVISION[:12]}。config/config_sensors.json 第 32–34 行明确给出"
        " [x, y, z, qx, qy, qz, qw] 以及 p_lidar = T_lidar_imu × p_imu。"
        "因此 T_lidar_imu = T_{L←I}，p_L = R_LI p_I + t_LI，ω_L = R_LI ω_I。"
        f" [配置源码]({GLIM_CONFIG}#L32-L34)",
        "",
        "odometry_estimation_imu.cpp 第 39 行读取配置外参，第 186–187 行取逆生成 T_imu_lidar，"
        "第 316–318 行使用 T_world_imu × T_imu_lidar 生成 LiDAR 世界位姿。"
        f" [读取配置]({GLIM_ODOM}#L39) · [构造逆变换]({GLIM_ODOM}#L186-L187) ·"
        f" [组合世界位姿]({GLIM_ODOM}#L316-L318)",
        "",
        "dt_ms 加在 LiDAR 两个积分端点。tools/live/sender.py 的 replay_events 将"
        "回放参数加在 IMU 时间戳上，故 imu_time_offset_ms = −dt_ms。"
        "GLIM ROS 的 imu_time_offset 也加在收到的 IMU 时间戳上。"
        f"回放若由 sender 补偿，GLIM ROS 参数取 0.0。 [GLIM ROS 源码]({GLIM_ROS}#L243)",
        "",
        "## 偏移与外参对照",
        "",
        "| 跨两帧解 | 积分 dt（ms） | sender 偏移（ms） | Roll / Pitch / Yaw（°） | 鲁棒代价（°²） |",
        "| --- | ---: | ---: | --- | ---: |",
    ]
    variants = [
        ("六面零偏，自由搜索", free),
        ("六面零偏，固定 sender +95 ms", solutions["fixed_sender_plus_95ms"]),
        ("积分窗口限定 +40 至 +150 ms", solutions["requested_plus_40_to_150ms"]),
        ("固定积分窗口 +95 ms", solutions["fixed_integration_plus_95ms"]),
        ("六面零偏加本次静置残差", main["device_rebuilt_six_face_plus_session_bias"]["free_signed"]),
        ("设备下包络，共同帧对", main["device_rebuilt_six_face_common_pairs"]["free_signed"]),
        ("主机接收时钟，共同帧对", main["host_six_face_common_pairs"]["free_signed"]),
    ]
    for name, item in variants:
        lines.append(f"| {name} | {item['dt_ms']:+g} | {item['sender_imu_time_offset_ms']:+g} | "
                     f"{triplet(item['roll_pitch_yaw_deg'])} | {item['objective_deg2']:.5f} |")
    bias = result["session_bias"]
    clock = result["clock_reconstruction"]
    singular = free["observability"]["imu"]
    span1 = analyses["1"]["device_rebuilt_six_face"]["free_signed"]
    discrepancy = Rotation.from_quat(free["quaternion_xyzw"]).inv() * Rotation.from_quat(span1["quaternion_xyzw"])
    icp = result["lidar_icp"]
    cross_span = icp["comparison"]
    positive_dt = solutions["requested_plus_40_to_150ms"]["dt_ms"]
    positive_sender = solutions["sender_plus_40_to_150ms"]["sender_imu_time_offset_ms"]
    fixed_cost = solutions["fixed_sender_plus_95ms"]["objective_deg2"]
    lines += [
        "",
        f"积分窗口正向搜索得到 {positive_dt:+g} ms。"
        f"sender 正向搜索得到 {positive_sender:+g} ms。"
        f"固定 sender +95 ms 时，代价相对主解变化 {fixed_cost - free['objective_deg2']:+.5f} °²。",
        "",
        f"0–5 s 静置样本 {bias['samples']} 条，六面校正后的陀螺残余偏差为 "
        f"{triplet(bias['bg_session_residual_deg_s'])} °/s。"
        f"主机轴 {clock['imu']['host_duplicate_count']:,} 个重复 IMU 时间戳以同批角速度均值归并。"
        "设备重建使用 sender 的 12 段、10% 分位下包络回归。",
        "",
        f"主解用 {free['fit_residual']['pairs']} 个激励帧对。IMU 旋转向量的奇异值"
        f"为 {triplet(singular['singular_values_rad'])} rad，条件数为 {singular['condition_number']:.2f}。"
        f"相邻帧独立解的积分偏移 {span1['dt_ms']:+g} ms，RPY 为"
        f" {triplet(span1['roll_pitch_yaw_deg'])}°，与主解的外参旋转距离"
        f"为 {np.rad2deg(discrepancy.magnitude()):.3f}°。"
        f"{cross_span['pairs']} 对重合端点的跨两帧直接配准与相邻帧组合差的中位数 / P95"
        f" 为 {cross_span['direct_vs_composed_deg']['median']:.3f}° / "
        f"{cross_span['direct_vs_composed_deg']['p95']:.3f}°。",
        "",
        "## 独立验证",
        "",
        "每折只用训练帧重估时间和外参。边界两侧各留 150 ms，"
        "隔离时间搜索所需的 IMU 区间。同一折内两种旋转均使用训练估计的同一时间偏移。"
        "以下为跨两帧测地角，单位为度。",
        "",
        "| 切分与用途 | 帧对 | 单位阵 均值 / 中位 / P95 | 标定后 均值 / 中位 / P95 |",
        "| --- | ---: | --- | --- |",
    ]
    folds = (("时间前后折", "first_60pct_to_last_40pct"),
             ("单轴到画 8 字", "single_axis_to_figure_eight"))
    metrics = ("mean", "median", "p95")
    for title, key in folds:
        fold = main["cross_validation"][key]
        for purpose, stats in (("训练", fold["solution"]["fit_residual"]), ("留出", fold["validation"])):
            columns = [triplet([stats[variant]["geodesic"][metric] for metric in metrics])
                       for variant in ("identity", "calibrated")]
            lines.append(f"| {title} · {purpose} | {stats['pairs']} | {columns[0]} | {columns[1]} |")
    lines += [
        "",
        "旋转误差对数向量各分量的平均绝对值如下，单位为度。JSON 另含每轴中位数、P95、"
        "固定 sender +95 ms 和正积分偏移限定搜索的留出结果。",
        "",
        "| 切分与用途 | Roll（单位阵 → 标定） | Pitch（单位阵 → 标定） | Yaw（单位阵 → 标定） |",
        "| --- | --- | --- | --- |",
    ]
    for title, key in folds:
        fold = main["cross_validation"][key]
        for purpose, stats in (("训练", fold["solution"]["fit_residual"]), ("留出", fold["validation"])):
            columns = [f"{stats['identity'][axis]['mean']:.3f} → {stats['calibrated'][axis]['mean']:.3f}"
                       for axis in AXES]
            lines.append(f"| {title} · {purpose} | " + " | ".join(columns) + " |")
    lines += [
        "",
        "Bootstrap 描述该次采集的统计波动，ICP 静置帧误差和两种帧间隔的差值可用于判断配准误差。",
        "",
        "## 方法与复算",
        "",
        f"本次 PCD 编码为 {', '.join(icp['pcd_modes'])}。"
        "复用 sender 的有效点掩码、有限值、r > 0.15 m、"
        "intensity ≥ 5 及空云强度回退，对读取点增加 r ≤ 10 m。"
        f"本次回退 {icp['intensity_fallback_frames']} 帧。"
        "(x, y, −z) 由 sender 调用 car_connector_down_to_rig() 一次完成。",
        "",
        "ICP 用 0.08 m 体素质心、16 邻点 PCA、法向夹角门限和两级 Huber 点到面 Gauss–Newton。"
        "求得后一帧到前一帧的变换 p_L,k = ΔR_L p_L,k+d + Δt_L。"
        "内点率分母为后一帧通过平面筛选的体素点数。剔除内点不足、法向或雅可比退化、"
        "RMSE 过大或优化未收敛的配准。",
        "",
        "| 帧间隔 | 接受 / 总数 | 中位内点率 | 中位 RMSE（mm） | 中位法向条件数 | 静置旋转中位 / P95（°） |",
        "| --- | ---: | ---: | ---: | ---: | --- |",
    ]
    for span, stats in sorted(icp["per_span"].items()):
        stationary = stats["stationary_pair_rotation_deg"]
        lines.append(f"| {span} | {stats['counts']['ok']} / {stats['total']} |"
                     f" {stats['inlier_fraction']['median']:.1%} | {stats['rmse_m']['median'] * 1000:.2f} |"
                     f" {stats['normal_condition']['median']:.2f} | {stationary['median']:.3f} / {stationary['p95']:.3f} |")
    lines += [
        "",
        "IMU 复用 (a − b) / s 和 g − bg 校正，配准旋转只与陀螺积分比较。"
        "逐段使用端点线性插值及 SO(3) 中点积分。候选偏移共用零偏移下累计转角大于 1° 的帧对。"
        "2 ms 粗搜后以 0.5 ms 精搜，旋转向量 Kabsch / Huber IRLS 初始化，再最小化 SO(3) 测地残差，"
        "Huber 阈值为 0.6°。1 s 时间块 Bootstrap 每次重估偏移与外参。",
        "",
        "在仓库根目录运行。可指定 --icp-cache-dir 保存帧对缓存，复用时须另加 --reuse-icp。",
        "",
        "~~~text",
        "python tools/calibrate_extrinsic_rot.py --capture data/20261206_1641_extrinsic_3axis_rot "
        "--imu-calibration config/calibration/h30_six_face_20261206.json "
        "--output-json results/extrinsic_rotation/result.json --output-report results/extrinsic_rotation/report.md",
        'python -m unittest discover -s tools/tests -p "test_calibrate_extrinsic_rot.py" -v',
        "~~~",
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    main()

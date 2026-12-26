#!/usr/bin/env python3
"""Inspect raw H-30 static captures and prepare a reproducible six-face split.

No serial access, interpolation, quiet-window search, or edits to raw evidence.
Times are actual host Read completion times and may repeat within a batch.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import sys

try:
    import decode_h30
except ModuleNotFoundError:
    from tools import decode_h30

FACES = ('+x', '-x', '+y', '-y', '+z', '-z')
ACCEL = ('ax_m_s2', 'ay_m_s2', 'az_m_s2')
GYRO = ('gx_rad_s', 'gy_rad_s', 'gz_rad_s')
COLUMNS = ('face', 't_s') + ACCEL + GYRO
GRAVITY = 9.80665


class PreparationError(ValueError):
    """Evidence or requested selection cannot support calibration."""


def trim_values(start, end):
    if any(not math.isfinite(value) or value < 0 for value in (start, end)):
        raise PreparationError('Trim durations must be finite nonnegative seconds')
    return round(start * 1e9), round(end * 1e9)


def axis_stats(frames, fields):
    if not frames:
        return {'mean': None, 'sample_std': None, 'vector_sample_std': None}
    means = [statistics.fmean(frame[key] for frame in frames) for key in fields]
    stds = ([statistics.stdev(frame[key] for frame in frames) for key in fields]
            if len(frames) >= 2 else None)
    return {'mean': means, 'sample_std': stds,
            'vector_sample_std': math.hypot(*stds) if stds is not None else None}


def inspect_capture(capture_dir, face, trim_start_s=2.0, trim_end_s=2.0):
    """Return a report and the fixed-window original frames, including failures."""
    if face not in FACES:
        raise PreparationError('Face must be one of ' + ', '.join(FACES))
    start_ns, end_ns = trim_values(trim_start_s, trim_end_s)
    directory = Path(capture_dir)
    raw, chunks, metadata, digest = decode_h30.read_capture(directory)
    frames, parsing = decode_h30.parse_frames(raw, chunks)
    integrity = decode_h30.summarize(frames, parsing, metadata, digest)
    failures = list(integrity['failures'])
    if metadata.get('operator_reported_condition') != 'stationary_user_confirmed':
        failures.append('Capture lacks operator confirmation of stillness')
    if any(any(frame[key] is None for key in ACCEL + GYRO) for frame in frames):
        failures.append('Every original frame must contain acceleration and angular velocity')
    selected = []
    if frames:
        lower = frames[0]['t_host_ns'] + start_ns
        upper = frames[-1]['t_host_ns'] - end_ns
        selected = [frame for frame in frames if lower <= frame['t_host_ns'] <= upper]
    # Missing core fields must never be carried forward or silently dropped.
    complete = all(all(frame[key] is not None for key in ACCEL + GYRO) for frame in selected)
    accel = axis_stats(selected, ACCEL) if complete else axis_stats([], ACCEL)
    gyro = axis_stats(selected, GYRO) if complete else axis_stats([], GYRO)
    times = [frame['t_host_ns'] for frame in selected]
    duration = (times[-1] - times[0]) / 1e9 if len(times) >= 2 else 0.0
    tilt = None
    norms = []
    if selected and complete:
        axis = 'xyz'.index(face[1])
        mean = accel['mean']
        aligned = mean[axis] * (1 if face[0] == '+' else -1)
        tangent = math.hypot(*(value for index, value in enumerate(mean) if index != axis))
        tilt = math.degrees(math.atan2(tangent, aligned))
        norms = [math.hypot(*(frame[key] for key in ACCEL)) for frame in selected]
        if tilt > 5:
            failures.append(f'Raw pose tilt {tilt:.6g} deg exceeds engineering limit 5 deg')
        if not .8 * GRAVITY <= math.hypot(*mean) <= 1.2 * GRAVITY:
            failures.append('Mean acceleration magnitude is outside the engineering 0.8g..1.2g plausibility range')
    if duration < 5:
        failures.append('Fixed trimmed window must span at least 5 seconds')
    if len(selected) < 2:
        failures.append('Fixed trimmed window needs at least two complete frames')
    if accel['vector_sample_std'] is not None and accel['vector_sample_std'] > .15:
        failures.append('Acceleration vector sample standard deviation exceeds 0.15 m/s^2')
    if gyro['vector_sample_std'] is not None and gyro['vector_sample_std'] > .01:
        failures.append('Angular velocity vector sample standard deviation exceeds 0.01 rad/s')
    report = {
        'schema_version': 1, 'status': 'fail' if failures else 'pass', 'failures': failures,
        'capture_dir': str(directory.resolve()), 'face': face, 'raw_sha256': digest,
        'operator_reported_condition': metadata.get('operator_reported_condition'),
        'raw_frame_count': len(frames), 'parsing': parsing, 'sequence': integrity['sequence'],
        'selection': {'method': 'fixed trim by original host receive time; no adaptive window search',
                      'trim_start_s': trim_start_s, 'trim_end_s': trim_end_s,
                      'selected_frames': len(selected), 'duration_s': duration,
                      'first_host_ns': times[0] if times else None,
                      'last_host_ns': times[-1] if times else None,
                      'distinct_timestamp_count': len(set(times)),
                      'duplicate_timestamp_count': len(times) - len(set(times))},
        'acceleration_m_s2': accel, 'angular_velocity_rad_s': gyro,
        'raw_pose_tilt_deg': tilt,
        'acceleration_norm_m_s2': decode_h30.numeric_summary(norms),
        'thresholds': {'min_trimmed_duration_s': 5, 'max_raw_pose_tilt_deg': 5,
                       'max_acceleration_vector_sample_std_m_s2': .15,
                       'max_angular_velocity_vector_sample_std_rad_s': .01,
                       'mean_acceleration_magnitude_range_g': [.8, 1.2],
                       'note': 'Engineering screening choices, not manufacturer accuracy specifications'},
        'time_basis': 'serial read chunk receive time; not sensor sampling time',
        'hardware_sync_verified': False,
        'note': 'Pose and stillness checks use IMU output and operator confirmation, not independent tracking.',
    }
    return report, selected


def load_manifest(path):
    manifest = json.loads(Path(path).read_text(encoding='utf-8-sig'),
                          parse_constant=decode_h30._reject_constant)
    if not isinstance(manifest, dict) or type(manifest.get('schema_version')) is not int or manifest['schema_version'] != 1:
        raise PreparationError('Manifest must be an object with schema_version: 1')
    faces = manifest.get('faces')
    if not isinstance(faces, dict) or set(faces) != set(FACES):
        raise PreparationError('Manifest must contain exactly the six faces: ' + ', '.join(FACES))
    for face, entry in faces.items():
        if not isinstance(entry, dict) or not isinstance(entry.get('capture_dir'), str):
            raise PreparationError(f'Face {face}: capture_dir must be a path string')
        if not Path(entry['capture_dir']).is_absolute():
            raise PreparationError(f'Face {face}: capture_dir must be absolute')
    if len({str(Path(entry['capture_dir']).resolve()).casefold() for entry in faces.values()}) != 6:
        raise PreparationError('Each face must identify a distinct raw capture directory')
    return manifest


def write_json_new(path, value):
    path = Path(path)
    if path.exists():
        raise PreparationError(f'Output already exists: {path}')
    encoded = json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        stream.write(encoded)


def prepare(manifest_path, output_dir, trim_start_s=2.0, trim_end_s=2.0):
    output_dir = Path(output_dir)
    if output_dir.exists():
        raise PreparationError('Output directory already exists; choose a new directory')
    trim_values(trim_start_s, trim_end_s)
    manifest = load_manifest(manifest_path)
    reports, data = {}, {}
    for face in FACES:
        directory = manifest['faces'][face]['capture_dir']
        try:
            reports[face], data[face] = inspect_capture(directory, face, trim_start_s, trim_end_s)
        except (OSError, ValueError, csv.Error) as error:
            reports[face] = {'status': 'fail', 'capture_dir': directory, 'failures': [str(error)]}
    failed = [face for face in FACES if reports[face]['status'] != 'pass']
    result = {'schema_version': 1, 'status': 'fail' if failed else 'pass',
              'manifest_path': str(Path(manifest_path).resolve()), 'faces': reports,
              'failed_faces': failed,
              'split_rule': 'After fixed trims, t < start + 75% duration is fit; t >= cutoff is holdout',
              'time_basis': 'Original integer host receive time, subtract face origin before conversion to seconds',
              'all_original_selected_samples_retained': True,
              'duplicate_times_retained': True, 'hardware_sync_verified': False,
              'holdout_limitation': 'Last 25% of the same capture is correlated with the fit portion; it is not an independent pose or experiment.'}
    output_dir.mkdir(parents=True, exist_ok=False)
    if failed:
        write_json_new(output_dir / 'preparation.json', result)
        return result
    fit_rows, holdout_rows = [], []
    for face in FACES:
        selected = data[face]
        origin, end = selected[0]['t_host_ns'], selected[-1]['t_host_ns']
        cutoff = origin + (end - origin) * 3 // 4
        counts = {'fit': 0, 'holdout': 0}
        for frame in selected:
            row = {'face': face, 't_s': (frame['t_host_ns'] - origin) / 1e9}
            row.update({key: frame[key] for key in ACCEL + GYRO})
            kind = 'fit' if frame['t_host_ns'] < cutoff else 'holdout'
            (fit_rows if kind == 'fit' else holdout_rows).append(row)
            counts[kind] += 1
        reports[face]['split'] = {**counts, 'origin_host_ns': origin, 'cutoff_host_ns': cutoff,
                                 'end_host_ns': end}
    for name, rows in (('fit.csv', fit_rows), ('holdout.csv', holdout_rows)):
        with (output_dir / name).open('x', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
    result['fit_samples'], result['holdout_samples'] = len(fit_rows), len(holdout_rows)
    write_json_new(output_dir / 'preparation.json', result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest='command', required=True)
    inspect = subs.add_parser('inspect', help='Inspect one raw static face')
    inspect.add_argument('--capture-dir', type=Path, required=True)
    inspect.add_argument('--face', choices=FACES, required=True, help='Use --face=-z for a negative face')
    inspect.add_argument('--output', type=Path, required=True)
    prep = subs.add_parser('prepare', help='Prepare all six raw captures')
    prep.add_argument('--manifest', type=Path, required=True)
    prep.add_argument('--output-dir', type=Path, required=True)
    for sub in (inspect, prep):
        sub.add_argument('--trim-start-s', type=float, default=2.0)
        sub.add_argument('--trim-end-s', type=float, default=2.0)
    args = parser.parse_args(argv)
    try:
        if args.command == 'inspect':
            if args.output.exists():
                raise PreparationError('Output already exists; choose a new path')
            report, _ = inspect_capture(args.capture_dir, args.face, args.trim_start_s, args.trim_end_s)
            write_json_new(args.output, report)
        else:
            report = prepare(args.manifest, args.output_dir, args.trim_start_s, args.trim_end_s)
        print(f"IMU calibration preparation {report['status']}")
        return 0 if report['status'] == 'pass' else 1
    except (OSError, ValueError, csv.Error) as error:
        print(f'IMU calibration preparation error: {error}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())

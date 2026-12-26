#!/usr/bin/env python3
"""Associate H-30 samples and lidar frames on one host receive-time axis.

Receive timestamps may repeat. They are never perturbed, interpolated or
replaced by a nominal sampling period. This tool does not align device clocks.
"""
from __future__ import annotations

import argparse
from bisect import bisect_left, bisect_right
import csv
import json
import math
from pathlib import Path
import re
import statistics
import sys


AXES = ('ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s')
INTEGER = re.compile(r'[+-]?\d+\Z', re.ASCII)
BASE = ('seq', 'frame_index', 't_host_ns')
LIDAR_FIELDS = BASE + ('t_device_ns', 'pointcloud_path', 'range_path')
FIELDS = (
    'lidar_frame_index', 'lidar_seq', 'lidar_t_host_ns', 'lidar_t_device_ns',
    'pointcloud_path', 'range_path', 'status', 'usable_for_receive_time_alignment',
    'nearest_imu_t_host_ns', 'nearest_imu_minus_lidar_ns',
    'nearest_imu_frame_index_first', 'nearest_imu_frame_index_last',
    'nearest_imu_group_count', 'before_imu_t_host_ns',
    'before_imu_frame_index_first', 'before_imu_frame_index_last',
    'after_imu_t_host_ns', 'after_imu_frame_index_first', 'after_imu_frame_index_last',
    'imu_bracket_span_ns', 'previous_lidar_t_host_ns', 'imu_interval_start_exclusive_ns',
    'imu_interval_end_inclusive_ns', 'imu_interval_frame_index_first',
    'imu_interval_frame_index_last', 'imu_interval_sample_count',
    'imu_interval_max_positive_gap_ns',
)


def _integer(value, field, minimum=None):
    if not isinstance(value, str) or not INTEGER.fullmatch(value.strip()):
        raise ValueError(f'{field}: expected an integer')
    result = int(value)
    if minimum is not None and result < minimum:
        raise ValueError(f'{field}: must be at least {minimum}')
    return result


def read_stream(path, kind):
    """Validate recorded order; never sort or silently remove bad timestamps."""
    required = BASE + ('tlv_valid',) + AXES if kind == 'imu' else LIDAR_FIELDS
    result = []
    with Path(path).open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        names = reader.fieldnames
        if names is None or len(set(names)) != len(names):
            raise ValueError(f'{kind}: missing or duplicate CSV headers')
        if not set(required).issubset(names):
            raise ValueError(f'{kind}: required columns: {",".join(required)}')
        for number, raw in enumerate(reader, 2):
            if None in raw or any(raw.get(key) is None for key in names):
                raise ValueError(f'{kind}:{number}: malformed CSV row')
            row = dict(raw)
            for key in BASE:
                row[key] = _integer(raw[key], f'{kind}:{number}:{key}', 0)
            if raw.get('t_device_ns', '').strip():
                row['t_device_ns'] = _integer(raw['t_device_ns'], f'{kind}:{number}:t_device_ns', 0)
            else:
                row['t_device_ns'] = None
            if result and row['t_host_ns'] < result[-1]['t_host_ns']:
                raise ValueError(f'{kind}:{number}: host receive time moves backwards')
            if result and row['frame_index'] <= result[-1]['frame_index']:
                raise ValueError(f'{kind}:{number}: frame_index must strictly increase')
            if kind == 'imu':
                text = raw['tlv_valid'].strip().lower()
                if text not in ('true', 'false', '1', '0'):
                    raise ValueError(f'imu:{number}: invalid tlv_valid boolean')
                row['valid_for_alignment'] = text in ('true', '1')
                for key in AXES:
                    try:
                        value = float(raw[key])
                    except ValueError:
                        value = math.nan
                    if not math.isfinite(value):
                        row['valid_for_alignment'] = False
                    row[key] = value if math.isfinite(value) else None
            result.append(row)
    return result


def _distribution(values):
    if not values:
        return {'count': 0, 'mean': None, 'p95': None, 'max': None}
    ordered = sorted(values)
    return {'count': len(values), 'mean': statistics.fmean(values),
            'p95': ordered[math.ceil(0.95 * len(ordered)) - 1], 'max': ordered[-1]}


def stream_summary(rows, kind):
    times = [row['t_host_ns'] for row in rows]
    duration = (times[-1] - times[0]) / 1e9 if len(times) >= 2 else 0.0
    anomalies = []
    for previous, current in zip(rows, rows[1:]):
        expected = previous['seq'] % 60000 + 1 if kind == 'imu' else (previous['seq'] + 1) % 65536
        if current['seq'] != expected:
            anomalies.append({'frame_index': current['frame_index'], 'previous': previous['seq'],
                              'current': current['seq'], 'expected': expected})
    return {
        'samples': len(rows), 'first_host_ns': times[0] if times else None,
        'last_host_ns': times[-1] if times else None, 'receive_coverage_s': duration,
        'frame_count_rate_hz_over_receive_coverage': (len(rows) - 1) / duration if duration else None,
        'distinct_receive_times': len(set(times)),
        'equal_receive_time_transitions': sum(a == b for a, b in zip(times, times[1:])),
        'positive_receive_intervals_ms': _distribution([(b - a) / 1e6 for a, b in zip(times, times[1:]) if b > a]),
        'device_timestamp_samples': sum(row.get('t_device_ns') is not None for row in rows),
        'sequence_increment_anomalies': len(anomalies), 'sequence_anomaly_examples': anomalies[:10],
        'sequence_note': 'H-30 uses 60000 to 1 rollover; XT-M60 uint16 frame ID uses 65535 to 0 rollover. Unexpected transitions may include resets and do not alone prove packet loss.',
    }


def _group(rows, times, timestamp):
    first, end = bisect_left(times, timestamp), bisect_right(times, timestamp)
    return rows[first]['frame_index'], rows[end - 1]['frame_index'], end - first


def associate(imu, lidar, max_imu_gap_ms=20.0, clock_id=''):
    """Return associations and quality; intervals contain all valid IMU rows.

    An interval is (previous lidar receive time, current lidar receive time].
    A first lidar frame has no preceding interval. Nearest groups are evidence,
    and must only be consumed when usable_for_receive_time_alignment is true.
    """
    if not math.isfinite(max_imu_gap_ms) or max_imu_gap_ms <= 0:
        raise ValueError('max_imu_gap_ms must be finite and positive')
    limit_ns = max_imu_gap_ms * 1e6
    valid = [row for row in imu if row.get('valid_for_alignment', True)]
    times = [row['t_host_ns'] for row in valid]
    unique = sorted(set(times))
    failures = []
    if not clock_id.strip():
        failures.append('A shared host monotonic clock identifier is required')
    if len(imu) < 2 or len(lidar) < 2:
        failures.append('At least two IMU samples and two lidar frames are required')
    if len(imu) != len(valid):
        failures.append('IMU rows with invalid TLV or missing/nonfinite six-axis data are excluded')
    coverage_start = max(times[0], lidar[0]['t_host_ns']) if times and lidar else None
    coverage_end = min(times[-1], lidar[-1]['t_host_ns']) if times and lidar else None
    coverage_s = max(0, coverage_end - coverage_start) / 1e9 if coverage_start is not None else 0.0
    if coverage_s <= 0:
        failures.append('Streams have no positive-duration common receive-time coverage')
    common_gaps = [b - a for a, b in zip(unique, unique[1:])
                   if coverage_s > 0 and a < coverage_end and b > coverage_start]
    if any(gap > limit_ns for gap in common_gaps):
        failures.append('An IMU receive gap intersecting common coverage exceeds the engineering threshold')
    associations = []
    for ordinal, frame in enumerate(lidar):
        timestamp = frame['t_host_ns']
        row = {key: None for key in FIELDS}
        row.update(lidar_frame_index=frame['frame_index'], lidar_seq=frame['seq'],
                   lidar_t_host_ns=timestamp, lidar_t_device_ns=frame.get('t_device_ns'),
                   pointcloud_path=frame.get('pointcloud_path', ''), range_path=frame.get('range_path', ''),
                   status='unbracketed', usable_for_receive_time_alignment=False)
        if times:
            left = bisect_right(times, timestamp) - 1
            right = bisect_left(times, timestamp)
            candidates = ([times[left]] if left >= 0 else []) + ([times[right]] if right < len(times) else [])
            nearest = min(candidates, key=lambda value: (abs(value - timestamp), value))
            first, last, count = _group(valid, times, nearest)
            row.update(nearest_imu_t_host_ns=nearest, nearest_imu_minus_lidar_ns=nearest - timestamp,
                       nearest_imu_frame_index_first=first, nearest_imu_frame_index_last=last,
                       nearest_imu_group_count=count)
            for label, index in (('before', left), ('after', right)):
                if 0 <= index < len(times):
                    first, last, _ = _group(valid, times, times[index])
                    row[f'{label}_imu_t_host_ns'] = times[index]
                    row[f'{label}_imu_frame_index_first'] = first
                    row[f'{label}_imu_frame_index_last'] = last
            if left >= 0 and right < len(times):
                span = times[right] - times[left]
                row['imu_bracket_span_ns'] = span
                row['status'] = 'matched' if span <= limit_ns else 'imu_gap'
            if ordinal:
                previous = lidar[ordinal - 1]['t_host_ns']
                start, end = bisect_right(times, previous), bisect_right(times, timestamp)
                row.update(previous_lidar_t_host_ns=previous,
                           imu_interval_start_exclusive_ns=previous,
                           imu_interval_end_inclusive_ns=timestamp,
                           imu_interval_sample_count=end - start)
                if start < end:
                    row['imu_interval_frame_index_first'] = valid[start]['frame_index']
                    row['imu_interval_frame_index_last'] = valid[end - 1]['frame_index']
                begin_gap = max(0, bisect_right(unique, previous) - 1)
                end_gap = min(bisect_left(unique, timestamp), len(unique) - 1)
                gaps = [unique[i + 1] - unique[i] for i in range(begin_gap, end_gap)
                        if previous < timestamp and unique[i] < timestamp and unique[i + 1] > previous]
                row['imu_interval_max_positive_gap_ns'] = max(gaps, default=0)
                if previous < times[0] or timestamp > times[-1]:
                    row['status'] = 'unbracketed_interval'
                elif any(gap > limit_ns for gap in gaps):
                    row['status'] = 'imu_gap'
        row['usable_for_receive_time_alignment'] = row['status'] == 'matched'
        associations.append(row)
    matched = sum(row['usable_for_receive_time_alignment'] for row in associations)
    if matched != len(lidar):
        failures.append('Some lidar frames lack valid IMU bounds or cross an excessive IMU receive gap')
    quality = {
        'schema_version': 1, 'status': 'fail' if failures else 'pass', 'failures': failures,
        'synchronization_level': 'host_receive_time_only',
        'declared_common_host_clock_id': clock_id.strip(),
        'hardware_sync_verified': False, 'device_clock_alignment_verified': False,
        'sensor_sampling_times_estimated': False,
        'max_imu_gap_ms_engineering_threshold': max_imu_gap_ms,
        'imu': stream_summary(imu, 'imu'), 'lidar': stream_summary(lidar, 'lidar'),
        'imu_valid_six_axis_samples': len(valid), 'imu_excluded_samples': len(imu) - len(valid),
        'common_receive_coverage_start_ns': coverage_start,
        'common_receive_coverage_end_ns': coverage_end,
        'common_receive_coverage_s': coverage_s, 'common_coverage_at_least_180_s': coverage_s >= 180,
        'imu_gaps_intersecting_common_coverage_ms': _distribution([gap / 1e6 for gap in common_gaps]),
        'imu_common_gaps_above_threshold': sum(gap > limit_ns for gap in common_gaps),
        'lidar_frames_matched': matched, 'lidar_frames_unusable': len(lidar) - matched,
        'lidar_receive_time_alignment_coverage_ratio': matched / len(lidar) if lidar else 0.0,
        'nearest_imu_absolute_receive_difference_ms': _distribution([
            abs(row['nearest_imu_minus_lidar_ns']) / 1e6 for row in associations
            if row['nearest_imu_minus_lidar_ns'] is not None]),
        'effective_motion_duration_s_verified': None, 'two_motion_modes_verified': False,
        'limitations': [
            'Timestamps are real host receive completions, not sensor sampling times. Transport, USB/network buffering and scheduling latency remain.',
            'Duplicate receive timestamps are preserved. Group index boundaries refer to original IMU frame indexes; invalid six-axis rows within that span remain excluded.',
            'Nearest ties choose the earlier receive-time group. Signed difference is IMU receive time minus recorded lidar host timestamp. Consult capture metadata for the exact receive/callback reference point.',
            'Intervals include valid IMU samples in (previous lidar receive time, current lidar receive time]. The first frame has no preceding interval.',
            'Nearest-group fields on unusable rows are diagnostic evidence only; no interpolation, extrapolation, gap bridging or device-clock mapping is performed.',
            'A 20 ms default gap is an engineering check, not a hardware accuracy claim. Observed receive rate is not a verified sensor sampling frequency.',
            'Common coverage does not establish effective motion duration, motion modes, rigid integration, or completion of the whole course Step 3.',
        ],
    }
    return associations, quality


def align_capture(imu_csv, lidar_csv, output_dir, max_imu_gap_ms=20.0, clock_id=''):
    """Save a new report directory, including a readable failure for bad input."""
    output_dir = Path(output_dir)
    if output_dir.exists():
        raise ValueError(f'Output directory already exists: {output_dir}')
    output_dir.mkdir(parents=True, exist_ok=False)
    try:
        imu = read_stream(imu_csv, 'imu')
        lidar = read_stream(lidar_csv, 'lidar')
        associations, quality = associate(imu, lidar, max_imu_gap_ms, clock_id)
    except (OSError, ValueError, csv.Error) as error:
        associations = []
        quality = {'schema_version': 1, 'status': 'fail', 'failures': [str(error)],
                   'synchronization_level': 'host_receive_time_only',
                   'hardware_sync_verified': False, 'device_clock_alignment_verified': False,
                   'sensor_sampling_times_estimated': False}
    quality['inputs'] = {'imu': str(Path(imu_csv).resolve()), 'lidar': str(Path(lidar_csv).resolve())}
    with (output_dir / 'associations.csv').open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(associations)
    with (output_dir / 'quality.json').open('x', encoding='utf-8') as stream:
        json.dump(quality, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    return quality


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--imu', type=Path, required=True, help='H-30 decoded CSV')
    parser.add_argument('--lidar', type=Path, required=True, help='Lidar frame index CSV')
    parser.add_argument('--output-dir', type=Path, required=True, help='New output directory')
    parser.add_argument('--clock-id', default='')
    parser.add_argument('--max-imu-gap-ms', type=float, default=20.0)
    args = parser.parse_args(argv)
    try:
        quality = align_capture(args.imu, args.lidar, args.output_dir, args.max_imu_gap_ms, args.clock_id)
    except (OSError, ValueError) as error:
        print(f'Alignment output error: {error}', file=sys.stderr)
        return 2
    print(f"Host receive-time alignment {quality['status']}: {args.output_dir.resolve()}")
    return 0 if quality['status'] == 'pass' else 1


if __name__ == '__main__':
    raise SystemExit(main())

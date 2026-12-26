#!/usr/bin/env python3
"""Decode an immutable H-30 serial capture; never communicates with a device.

Reads capture.json, imu_raw.bin and receive_chunks.csv produced by
capture_h30.ps1. Receive times belong to the serial Read completion, not to
individual sensor samples. Frames returned together retain equal timestamps.
"""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import struct
import sys


INTEGER = re.compile(r"[+-]?\d+\Z", re.ASCII)
SCALE = 1e-6
KNOWN_LENGTHS = {0x01: 2, 0x10: 12, 0x20: 12, 0x30: 12, 0x31: 12,
                 0x40: 12, 0x41: 16, 0x50: 11, 0x51: 4, 0x52: 4,
                 0x68: 20, 0x70: 12, 0x80: 1}
VALUE_COLUMNS = (
    'ax_m_s2', 'ay_m_s2', 'az_m_s2',
    'gx_deg_s', 'gy_deg_s', 'gz_deg_s',
    'gx_rad_s', 'gy_rad_s', 'gz_rad_s',
    'pitch_deg', 'roll_deg', 'yaw_deg', 'q0', 'q1', 'q2', 'q3', 'qw', 'qx', 'qy', 'qz',
    'sample_timestamp_us_raw', 'dataready_timestamp_us_raw', 'temperature_c',
)
COLUMNS = ('seq', 'frame_index', 't_host_ns', 't_device_ns', 'raw_offset',
           'length', 'receive_chunk_index', 'tlv_valid', 'tlv_errors') + VALUE_COLUMNS


class DecodeError(ValueError):
    """Capture evidence is incomplete or internally inconsistent."""


def integer(value, description):
    if not isinstance(value, str) or not INTEGER.fullmatch(value.strip()):
        raise DecodeError(f'{description}: expected a decimal integer')
    return int(value)


def json_integer(value, description, minimum=None):
    if isinstance(value, bool) or not isinstance(value, int):
        raise DecodeError(f'{description}: expected an integer JSON value')
    if minimum is not None and value < minimum:
        raise DecodeError(f'{description}: must be at least {minimum}')
    return value


def _reject_constant(value):
    raise DecodeError(f'JSON contains a nonfinite number: {value}')


def checksum(data):
    first = second = 0
    for value in data:
        first = (first + value) & 0xff
        second = (second + first) & 0xff
    return bytes((first, second))


def read_capture(directory):
    """Verify exact raw bytes, complete chunk coverage and the QPC conversion."""
    metadata_path = directory / 'capture.json'
    metadata = json.loads(metadata_path.read_text(encoding='utf-8-sig'),
                          parse_constant=_reject_constant)
    if not isinstance(metadata, dict):
        raise DecodeError('capture.json must contain an object')
    raw = (directory / 'imu_raw.bin').read_bytes()
    expected_hash = metadata.get('raw_sha256')
    if not isinstance(expected_hash, str) or not re.fullmatch(r'[0-9a-fA-F]{64}', expected_hash):
        raise DecodeError('capture.json is missing a valid raw_sha256')
    digest = hashlib.sha256(raw).hexdigest()
    if digest != expected_hash.lower():
        raise DecodeError('Raw SHA256 does not match capture.json')
    if json_integer(metadata.get('bytes_received'), 'bytes_received', 0) != len(raw):
        raise DecodeError('bytes_received does not match raw file length')
    frequency = json_integer(metadata.get('qpc_frequency_hz'), 'qpc_frequency_hz', 1)
    qpc_start = json_integer(metadata.get('qpc_start'), 'qpc_start', 0)
    qpc_end = json_integer(metadata.get('qpc_end'), 'qpc_end', qpc_start)
    chunks = []
    next_offset = 0
    fields = ('chunk_index', 'raw_offset', 'byte_count', 'qpc_ticks', 't_host_ns')
    with (directory / 'receive_chunks.csv').open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or len(set(reader.fieldnames)) != len(reader.fieldnames):
            raise DecodeError('Chunk index has missing or duplicate headers')
        if not set(fields).issubset(reader.fieldnames):
            raise DecodeError('Chunk index is missing required columns')
        for number, row in enumerate(reader, 2):
            if None in row:
                raise DecodeError(f'Chunk index line {number}: extra CSV fields')
            entry = {key: integer(row.get(key), f'Chunk line {number}:{key}') for key in fields}
            if entry['chunk_index'] != len(chunks) or entry['raw_offset'] != next_offset:
                raise DecodeError(f'Chunk line {number}: indexes/offsets must cover raw bytes contiguously')
            if entry['byte_count'] <= 0:
                raise DecodeError(f'Chunk line {number}: byte_count must be positive')
            if not qpc_start <= entry['qpc_ticks'] <= qpc_end:
                raise DecodeError(f'Chunk line {number}: QPC outside capture bounds')
            if entry['t_host_ns'] != entry['qpc_ticks'] * 1_000_000_000 // frequency:
                raise DecodeError(f'Chunk line {number}: host nanoseconds do not match QPC')
            if chunks and entry['qpc_ticks'] < chunks[-1]['qpc_ticks']:
                raise DecodeError(f'Chunk line {number}: QPC/receive time moves backwards')
            chunks.append(entry)
            next_offset += entry['byte_count']
    if next_offset != len(raw):
        raise DecodeError('Chunk index does not completely cover the raw file')
    if json_integer(metadata.get('read_chunks'), 'read_chunks', 0) != len(chunks):
        raise DecodeError('read_chunks does not match the chunk index')
    if not raw or not chunks:
        raise DecodeError('Capture contains no serial bytes')
    return raw, chunks, metadata, digest


def decode_payload(payload):
    """Return only fields in this payload; malformed/duplicate TLVs blank it."""
    values = {}
    seen = set()
    types = []
    errors = []
    position = 0
    while position < len(payload):
        if position + 2 > len(payload):
            errors.append('truncated TLV header')
            break
        kind, size = payload[position:position + 2]
        position += 2
        types.append(f'0x{kind:02x}/{size}')
        if kind in seen:
            errors.append(f'duplicate TLV type 0x{kind:02x}')
        seen.add(kind)
        if position + size > len(payload):
            errors.append(f'TLV 0x{kind:02x} exceeds payload boundary')
            break
        data = payload[position:position + size]
        position += size
        if kind in KNOWN_LENGTHS and size != KNOWN_LENGTHS[kind]:
            errors.append(f'TLV 0x{kind:02x} length {size}, expected {KNOWN_LENGTHS[kind]}')
            continue
        if kind in (0x10, 0x20, 0x40):
            triple = [value * SCALE for value in struct.unpack('<iii', data)]
            if kind == 0x10:
                values.update(zip(('ax_m_s2', 'ay_m_s2', 'az_m_s2'), triple))
            elif kind == 0x20:
                values.update(zip(('gx_deg_s', 'gy_deg_s', 'gz_deg_s'), triple))
                values.update(zip(('gx_rad_s', 'gy_rad_s', 'gz_rad_s'), map(math.radians, triple)))
            else:
                # Original Yesense decoder and protocol: pitch, roll, yaw.
                values.update(zip(('pitch_deg', 'roll_deg', 'yaw_deg'), triple))
        elif kind == 0x41:
            quaternion = [value * SCALE for value in struct.unpack('<iiii', data)]
            values.update(zip(('q0', 'q1', 'q2', 'q3'), quaternion))
            # Supplied Yesense ROS2 yesense_node.cpp:344-347 maps q0 to w.
            values.update(zip(('qw', 'qx', 'qy', 'qz'), quaternion))
        elif kind in (0x51, 0x52):
            key = 'sample_timestamp_us_raw' if kind == 0x51 else 'dataready_timestamp_us_raw'
            values[key] = struct.unpack('<I', data)[0]
        elif kind == 0x01:
            values['temperature_c'] = struct.unpack('<h', data)[0] * 0.01
    return ({} if errors else values), types, errors


def _complete_valid_after(raw, start):
    """Find a later complete valid frame when an erroneous LEN suggests EOF."""
    position = raw.find(b'YS', start)
    while position >= 0 and position + 7 <= len(raw):
        end = position + raw[position + 4] + 7
        if end <= len(raw) and checksum(raw[position + 2:end - 2]) == raw[end - 2:end]:
            return position
        position = raw.find(b'YS', position + 1)
    return None


def parse_frames(raw, chunks):
    frames = []
    position = 0
    checksum_failures = 0
    incomplete_candidates = 0
    trailing_incomplete = 0
    type_counts = Counter()
    chunk_starts = [chunk['raw_offset'] for chunk in chunks]
    while position + 2 <= len(raw):
        found = raw.find(b'YS', position)
        if found < 0:
            break
        if found + 7 > len(raw):
            trailing_incomplete = len(raw) - found
            break
        end = found + raw[found + 4] + 7
        if end > len(raw):
            if _complete_valid_after(raw, found + 1) is not None:
                incomplete_candidates += 1
                position = found + 1
                continue
            trailing_incomplete = len(raw) - found
            break
        if checksum(raw[found + 2:end - 2]) != raw[end - 2:end]:
            checksum_failures += 1
            position = found + 1
            continue
        values, types, errors = decode_payload(raw[found + 5:end - 2])
        type_counts.update(types)
        chunk_index = bisect_right(chunk_starts, end - 1) - 1
        chunk = chunks[chunk_index]
        frame = {key: None for key in COLUMNS}
        frame.update(values)
        frame.update({
            'seq': struct.unpack_from('<H', raw, found + 2)[0],
            'frame_index': len(frames), 'raw_offset': found, 'length': end - found,
            'receive_chunk_index': chunk['chunk_index'], 't_host_ns': chunk['t_host_ns'],
            't_device_ns': (values['sample_timestamp_us_raw'] * 1000
                            if 'sample_timestamp_us_raw' in values else None),
            'tlv_valid': not errors, 'tlv_errors': '; '.join(errors),
        })
        frames.append(frame)
        position = end
    verified_bytes = sum(frame['length'] for frame in frames)
    first = frames[0]['raw_offset'] if frames else None
    last_end = frames[-1]['raw_offset'] + frames[-1]['length'] if frames else 0
    parsing = {
        'checksum_valid_frames': len(frames),
        'checksum_failure_candidates': checksum_failures,
        'incomplete_length_candidates_before_later_valid_frame': incomplete_candidates,
        'checksum_verified_bytes': verified_bytes,
        'unframed_bytes': len(raw) - verified_bytes,
        'leading_unframed_bytes': first,
        'trailing_unframed_bytes': len(raw) - last_end,
        'trailing_incomplete_frame_bytes': trailing_incomplete,
        'malformed_tlv_frames': sum(not frame['tlv_valid'] for frame in frames),
        'tlv_type_length_counts': dict(sorted(type_counts.items())),
        'checksum_note': 'Counts are candidate headers, not a proven number of lost or corrupted sensor packets.',
        'boundary_note': 'Recording may start/end inside a frame; unframed boundary bytes alone do not prove transmission loss.',
    }
    return frames, parsing


def numeric_summary(values):
    if not values:
        return {'count': 0, 'mean': None, 'sample_std': None, 'min': None, 'max': None}
    return {'count': len(values), 'mean': statistics.fmean(values),
            'sample_std': statistics.stdev(values) if len(values) >= 2 else None,
            'min': min(values), 'max': max(values)}


def summarize(frames, parsing, metadata, digest):
    times = [frame['t_host_ns'] for frame in frames]
    duration = (times[-1] - times[0]) / 1e9 if len(times) >= 2 else 0
    sequence_anomalies = []
    wraps = 0
    for index, (previous, current) in enumerate(zip(frames, frames[1:]), 1):
        expected = previous['seq'] % 60000 + 1
        if current['seq'] != expected:
            sequence_anomalies.append({'frame_index': index, 'previous': previous['seq'],
                                       'current': current['seq'], 'expected': expected})
        if previous['seq'] == 60000 and current['seq'] == 1:
            wraps += 1
    invalid_seq = sum(not 1 <= frame['seq'] <= 60000 for frame in frames)
    columns = {key: numeric_summary([frame[key] for frame in frames if frame[key] is not None])
               for key in VALUE_COLUMNS}
    norms = {}
    for label, keys in (
        ('acceleration_norm_m_s2', ('ax_m_s2', 'ay_m_s2', 'az_m_s2')),
        ('angular_velocity_norm_rad_s', ('gx_rad_s', 'gy_rad_s', 'gz_rad_s')),
        ('quaternion_norm', ('q0', 'q1', 'q2', 'q3')),
    ):
        norms[label] = numeric_summary([math.hypot(*(frame[key] for key in keys))
                                       for frame in frames if all(frame[key] is not None for key in keys)])
    core = ('ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s')
    core_count = sum(all(frame[key] is not None for key in core) for frame in frames)
    failures = []
    if metadata.get('error'):
        failures.append('Capture metadata reports a serial read/capture error; bytes may be partial')
    if 'capture_status' in metadata and metadata['capture_status'] != 'raw_bytes_received':
        failures.append('Capture metadata does not report a completed raw_bytes_received capture')
    if invalid_seq:
        failures.append('At least one TID is outside the documented 1..60000 range')
    if sequence_anomalies:
        failures.append('Frame-counter continuity anomaly needs investigation; this alone does not prove packet loss')
    if not frames:
        failures.append('No checksum-valid Yesense frames found')
    if not core_count:
        failures.append('No frame contains both acceleration and angular velocity')
    if parsing['checksum_failure_candidates']:
        failures.append('At least one candidate header failed its checksum')
    if parsing['malformed_tlv_frames']:
        failures.append('Checksum-valid frames with malformed or duplicate TLVs exist')
    sample_count = columns['sample_timestamp_us_raw']['count']
    by_chunk = Counter(frame['receive_chunk_index'] for frame in frames)
    return {
        'schema_version': 1, 'validation': 'h30_read_only_raw_data',
        'status': 'fail' if failures else 'pass', 'failures': failures,
        'raw_sha256_verified': digest, 'data_kind': metadata.get('data_kind'),
        'port': metadata.get('port'), 'baud_rate': metadata.get('baud_rate'),
        'serial_mode': metadata.get('serial_mode'),
        'sensor_payload_bytes_sent_during_capture': metadata.get('serial_payload_bytes_sent'),
        'sensor_configuration_changed_during_capture': metadata.get('sensor_configuration_changed'),
        'parsing': parsing,
        'frames_with_acceleration_and_angular_velocity': core_count,
        'sequence': {
            'first_tid': frames[0]['seq'] if frames else None,
            'last_tid': frames[-1]['seq'] if frames else None,
            'verified_60000_to_1_wraps': wraps, 'out_of_range_tid_count': invalid_seq,
            'unexpected_transitions': len(sequence_anomalies),
            'anomaly_examples': sequence_anomalies[:10],
            'note': 'TID is a frame counter, not a sampling timestamp. Unexpected transitions need investigation and do not alone establish packet loss.',
        },
        'receive_timing': {
            'clock_api': metadata.get('host_clock_api'),
            'timestamp_reference': 'Last byte of frame belongs to the serial Read chunk whose completion is timestamped',
            'first_frame_host_ns': times[0] if times else None,
            'last_frame_host_ns': times[-1] if times else None,
            'host_receive_coverage_s': duration,
            'frame_count_rate_hz_over_host_coverage': (len(frames) - 1) / duration if duration > 0 else None,
            'consecutive_equal_frame_receive_timestamps': sum(a == b for a, b in zip(times, times[1:])),
            'chunks_containing_multiple_complete_frames': sum(value > 1 for value in by_chunk.values()),
            'max_complete_frames_assigned_to_one_chunk': max(by_chunk.values()) if by_chunk else 0,
            'interpolated_or_artificial_receive_timestamps': False,
        },
        'sample_timestamp': {
            'available_frames': sample_count, 'all_frames_have_device_sample_timestamp': bool(frames) and sample_count == len(frames),
            't_device_ns_definition': 'Unaligned uint32 sampling timestamp in microseconds multiplied exactly by 1000; no wrap extension or host offset applied',
            'uint32_microsecond_wrap_period_s': 4294.967296,
            'device_clock_alignment_verified': False,
        },
        'field_statistics': columns, 'norm_statistics': norms,
        'synchronization_level': 'serial_read_chunk_receive_time_only',
        'hardware_sync_verified': False, 'stationary_state_verified': False,
        'operator_reported_condition': metadata.get('operator_reported_condition'),
        'stationary_state_operator_confirmed': metadata.get('operator_reported_condition') == 'stationary_user_confirmed',
        'stationary_state_independently_verified': False,
        'quaternion_field_order': 'q0=w, q1=x, q2=y, q3=z; supplied Yesense ROS2 yesense_node.cpp:344-347',
        'calibration_completed': False,
        'limitations': [
            'Passing validates byte framing, checksums and decoded raw inertial output, not calibrated accuracy, axis alignment or synchronization.',
            'Host times measure serial read completion and include device/USB/driver buffering and scheduling delays.',
            'All frames completed in one read chunk retain the same receive time; no monotonic nanosecond offsets are invented.',
            'Acceleration includes gravity; it is not free acceleration. Angular velocity is converted from protocol degrees/s to radians/s.',
            'Any stationary state is an operator report, not an independently tracked reference. Vector statistics are observations, not sensor bias or noise specifications.',
            'Euler payload order is pitch, roll, yaw. Quaternion aliases follow the supplied ROS2 driver; no reference-frame transform is inferred.',
            'Missing data fields remain empty on each frame; values are never carried forward.',
            'TID continuity cannot exclude loss of an entire frame-counter cycle, and a nominal 200 Hz rate is not a device-clock measurement.',
        ],
    }


def decode_capture(capture_dir, output_dir):
    capture_dir, output_dir = Path(capture_dir), Path(output_dir)
    if output_dir.exists():
        raise DecodeError('Output directory already exists; choose a new directory')
    raw, chunks, metadata, digest = read_capture(capture_dir)
    frames, parsing = parse_frames(raw, chunks)
    result = summarize(frames, parsing, metadata, digest)
    result['capture_directory'] = str(capture_dir.resolve())
    output_dir.mkdir(parents=True, exist_ok=False)
    with (output_dir / 'decoded.csv').open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(frames)
    with (output_dir / 'imu_index.csv').open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=('seq', 't_host_ns', 't_device_ns'), extrasaction='ignore')
        writer.writeheader()
        writer.writerows(frames)
    with (output_dir / 'validation.json').open('x', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-dir', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True, help='New directory; existing outputs are never replaced')
    args = parser.parse_args(argv)
    try:
        result = decode_capture(args.capture_dir, args.output_dir)
    except (OSError, ValueError, csv.Error) as error:
        print(f'H-30 decode failed: {error}', file=sys.stderr)
        return 2
    print(f"H-30 raw validation {result['status']}: {result['parsing']['checksum_valid_frames']} frames; {args.output_dir.resolve()}")
    return 0 if result['status'] == 'pass' else 1


if __name__ == '__main__':
    raise SystemExit(main())

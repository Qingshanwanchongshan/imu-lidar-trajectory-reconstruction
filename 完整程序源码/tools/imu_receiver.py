#!/usr/bin/env python3
"""Isolated H-30 receiver owned by capture_sync, using the same Windows QPC.

Separating the receiver protects serial timestamping from the manufacturer's
native SDK holding the Python GIL. No sensor payload/config commands are sent.
"""
from __future__ import annotations
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import socket
import sys
import time

from capture_sync import QpcClock, SERIAL_WHEEL
if SERIAL_WHEEL.exists():
    sys.path.insert(0, str(SERIAL_WHEEL))


def atomic_json(path, value):
    temporary = path.with_suffix('.pending')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
    try:
        temporary.replace(path)
        return True
    except PermissionError:
        # Windows readers can briefly deny delete sharing. Heartbeats are
        # advisory; skip this update rather than delay or stop serial reads.
        return False


def receive(directory, port, baud, session_id, max_duration):
    import serial
    directory = Path(directory)
    clock = QpcClock()
    start = clock.ticks()
    started_utc = datetime.now(timezone.utc).isoformat()
    total = chunks = 0
    last_host_ns = None
    error = None
    serial_port = serial.Serial()
    serial_port.port, serial_port.baudrate, serial_port.timeout = port, baud, 0.025
    serial_port.bytesize, serial_port.parity, serial_port.stopbits = 8, 'N', 1
    serial_port.xonxoff = serial_port.rtscts = serial_port.dsrdtr = False
    serial_port.dtr = serial_port.rts = False
    status = {'session_id': session_id, 'qpc_frequency_hz': clock.frequency,
              'machine_name': socket.gethostname(), 'bytes_received': 0, 'read_chunks': 0,
              'last_host_ns': None, 'error': None}
    try:
        with (directory / 'imu_raw.bin').open('xb') as raw, \
                (directory / 'receive_chunks.csv').open('x', newline='', encoding='utf-8') as index:
            writer = csv.writer(index)
            writer.writerow(('chunk_index', 'raw_offset', 'byte_count', 'qpc_ticks', 't_host_ns'))
            serial_port.open()
            ready_ticks = clock.ticks()
            atomic_json(directory / 'ready.json', {**status, 'qpc_ticks': ready_ticks,
                        'clock_api': 'Windows QueryPerformanceCounter'})
            deadline = time.monotonic() + max_duration
            next_status = 0
            while not (directory / 'stop.request').exists():
                if time.monotonic() > deadline:
                    raise TimeoutError('controller did not stop receiver within maximum runtime')
                data = serial_port.read(min(65536, max(1, serial_port.in_waiting)))
                ticks = clock.ticks()
                if data:
                    last_host_ns = ticks * 1_000_000_000 // clock.frequency
                    raw.write(data)
                    writer.writerow((chunks, total, len(data), ticks, last_host_ns))
                    total += len(data)
                    chunks += 1
                if time.monotonic() >= next_status:
                    status.update(bytes_received=total, read_chunks=chunks, last_host_ns=last_host_ns)
                    atomic_json(directory / 'status.json', status)
                    next_status = time.monotonic() + 0.25
    except Exception as caught:
        error = f'{type(caught).__name__}: {caught}'
    finally:
        serial_port.close()
    end = clock.ticks()
    metadata = {
        'schema_version': 1, 'data_kind': 'real_measurement', 'port': port, 'baud_rate': baud,
        'serial_mode': '8N1, no flow control, DTR false, RTS false',
        'serial_payload_bytes_sent': 0, 'sensor_configuration_changed': False,
        'session_id': session_id, 'machine_name': socket.gethostname(),
        'capture_started_utc': started_utc, 'capture_ended_utc': datetime.now(timezone.utc).isoformat(),
        'qpc_start': start, 'qpc_end': end, 'qpc_frequency_hz': clock.frequency,
        'host_clock_api': 'Windows QueryPerformanceCounter, integer ticks * 1000000000 // frequency',
        'timestamp_reference': 'Immediately after serial Read returns, before disk writes',
        'bytes_received': total, 'read_chunks': chunks, 'error': error,
        'capture_status': 'failed_or_partial' if error or not total else 'raw_bytes_received',
        'operator_reported_condition': 'unspecified', 'chunk_timestamps_are_sensor_sample_times': False,
    }
    raw_path = directory / 'imu_raw.bin'
    if raw_path.exists():
        metadata['raw_sha256'] = hashlib.sha256(raw_path.read_bytes()).hexdigest()
    (directory / 'capture.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    status.update(bytes_received=total, read_chunks=chunks, last_host_ns=last_host_ns, error=error)
    atomic_json(directory / 'status.json', status)
    return 1 if error or not total else 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, type=Path)
    parser.add_argument('--port', required=True)
    parser.add_argument('--baud', required=True, type=int)
    parser.add_argument('--session-id', required=True)
    parser.add_argument('--max-duration', required=True, type=float)
    options = parser.parse_args()
    raise SystemExit(receive(options.directory, options.port, options.baud,
                             options.session_id, options.max_duration))

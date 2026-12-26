#!/usr/bin/env python3
"""Receive H-30 and XT-M60 under one controller on a shared Windows QPC clock.

This is host observation time alignment. IMU Read completion and the M60 SDK
frame callback have different transport/processing delays; neither is a common
hardware sample trigger. Raw bytes, device times and duplicate host times are
preserved. Run with Python 3.12 for the manufacturer's Windows SDK.
"""
from __future__ import annotations

import argparse
from contextlib import ExitStack
import csv
import ctypes
from datetime import datetime, timezone
from functools import partial
import hashlib
import json
import math
from pathlib import Path
import queue
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
SERIAL_WHEEL = ROOT / 'vendor/wheels/pyserial-3.5-py2.py3-none-any.whl'
if SERIAL_WHEEL.exists():
    sys.path.insert(0, str(SERIAL_WHEEL))


def write_json(path, value):
    with Path(path).open('x', encoding='utf-8') as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def read_heartbeat(path):
    """An atomically replaced Windows status file is advisory, never raw data."""
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (PermissionError, FileNotFoundError):
        return None


class QpcClock:
    """Use exactly the QPC ticks/ns conversion used by capture_h30.ps1."""
    def __init__(self):
        if sys.platform != 'win32':
            raise RuntimeError('Live acquisition requires Windows QPC')
        self.kernel = ctypes.WinDLL('kernel32', use_last_error=True)
        self.kernel.QueryPerformanceCounter.argtypes = [ctypes.POINTER(ctypes.c_longlong)]
        self.kernel.QueryPerformanceCounter.restype = ctypes.c_int
        self.kernel.QueryPerformanceFrequency.argtypes = [ctypes.POINTER(ctypes.c_longlong)]
        self.kernel.QueryPerformanceFrequency.restype = ctypes.c_int
        frequency = ctypes.c_longlong()
        if not self.kernel.QueryPerformanceFrequency(ctypes.byref(frequency)) or frequency.value <= 0:
            raise OSError('QueryPerformanceFrequency failed')
        self.frequency = frequency.value

    def ticks(self):
        ticks = ctypes.c_longlong()
        if not self.kernel.QueryPerformanceCounter(ctypes.byref(ticks)):
            raise OSError('QueryPerformanceCounter failed')
        return ticks.value

    def ns(self):
        return self.ticks() * 1_000_000_000 // self.frequency


def capture(output_dir, duration_s=20, port='COM5', baud_rate=460800,
            lidar_ip='192.168.0.101', max_imu_gap_ms=20, queue_size=128,
            startup_timeout_s=15, *, stream_timeout_s=2, guided_motion=False, serial_factory=None, adapter_factory=None,
            clock=None, interrupt_requested=lambda: False):
    """Capture real observations; injectable transports are for tests only.

    A bounded writer queue keeps disk work out of both receive paths. An
    overflow is a recorded acquisition failure, never a silently dropped frame.
    An output directory is always new, including for partial/failed captures.
    """
    if not math.isfinite(duration_s) or not 0 < duration_s <= 7200:
        raise ValueError('duration must be finite and in (0,7200] seconds')
    if guided_motion and duration_s < 220:
        raise ValueError('guided motion requires at least 220 seconds')
    if not math.isfinite(max_imu_gap_ms) or max_imu_gap_ms <= 0:
        raise ValueError('max-imu-gap-ms must be finite and positive')
    if not math.isfinite(startup_timeout_s) or startup_timeout_s <= 0:
        raise ValueError('startup-timeout must be finite and positive')
    if not math.isfinite(stream_timeout_s) or stream_timeout_s <= 0:
        raise ValueError('stream-timeout must be finite and positive')
    if not isinstance(queue_size, int) or queue_size < 1:
        raise ValueError('queue-size must be a positive integer')
    directory = Path(output_dir).resolve()
    if directory.exists():
        raise ValueError(f'Output directory already exists: {directory}')
    # Load dependencies before creating a misleading empty measurement folder.
    isolated_imu = serial_factory is None
    if serial_factory is None:
        import serial
        serial_factory = serial.Serial
    isolated_lidar = adapter_factory is None
    if isolated_lidar:
        from lidar_receiver import IsolatedM60
    clock = clock or QpcClock()
    # Keep the reader and disk writer responsive while copying frame buffers.
    sys.setswitchinterval(0.001)
    directory.mkdir(parents=True, exist_ok=False)
    imu_dir = directory / 'raw/imu'
    imu_dir.mkdir(parents=True)
    (directory / 'evidence').mkdir()
    session_id = uuid.uuid4().hex
    clock_id = f'{socket.gethostname()}:QPC:{session_id}'
    started_utc = datetime.now(timezone.utc).isoformat()
    qpc_start = clock.ticks()
    stop = threading.Event()
    pending = queue.Queue(maxsize=queue_size)
    errors = []
    events = []
    counts = {'imu_bytes': 0, 'imu_chunks': 0, 'lidar_frames': 0,
              'queue_overflows': 0, 'max_queue_depth': 0}
    error_lock = threading.Lock()
    first_imu, first_lidar = threading.Event(), threading.Event()
    lidar_done = threading.Event()
    last_observation = {'imu': None, 'lidar': None}
    receiver = receiver_log = None
    qpc_process_proof = None

    def refresh_receiver():
        if receiver is None:
            return
        status_path = imu_dir / 'status.json'
        if status_path.exists():
            status = read_heartbeat(status_path)
            if status is None:
                # Atomic heartbeat replacement can briefly deny an open on
                # Windows. Retain the last observed time; watchdog still
                # detects a persistently inaccessible/stalled receiver.
                return
            counts['imu_bytes'], counts['imu_chunks'] = status['bytes_received'], status['read_chunks']
            if status['last_host_ns'] is not None:
                first_imu.set()
                last_observation['imu'] = time.monotonic() - max(0, clock.ns() - status['last_host_ns']) / 1e9
            if status.get('error'):
                fail(f"IMU receiver failed: {status['error']}")
        if receiver.poll() is not None and not stop.is_set():
            fail(f'IMU receiver exited unexpectedly with code {receiver.returncode}')

    def fail(message):
        with error_lock:
            if message not in errors:
                errors.append(message)
        stop.set()

    def enqueue(kind, payload):
        if stop.is_set():
            return
        try:
            pending.put_nowait((kind, payload))
            counts['max_queue_depth'] = max(counts['max_queue_depth'], pending.qsize())
        except queue.Full:
            counts['queue_overflows'] += 1
            fail(f'writer queue full; unsaved {kind} observation; capture is partial')

    def on_frame(snapshot):
        if lidar_done.is_set():
            return
        enqueue('lidar', snapshot)
        last_observation['lidar'] = time.monotonic()
        first_lidar.set()

    def on_event(event):
        # Cap diagnostic events to avoid unbounded memory on repeated SDK logs.
        if len(events) < 1000:
            events.append({'t_host_ns': clock.ns(), 'event': event if isinstance(event, dict) else str(event)})
        if isinstance(event, dict) and event.get('level') == 'error':
            fail(f'M60 callback: {event}')

    def receive_imu(serial_port):
        try:
            while not stop.is_set():
                # Read one byte when idle, then drain currently available bytes.
                # One completion time belongs to the returned block, even if it
                # contains several frames. No nominal-rate reconstruction.
                data = serial_port.read(min(65536, max(1, serial_port.in_waiting)))
                ticks = clock.ticks()
                if data:
                    enqueue('imu', (data, ticks))
                    last_observation['imu'] = time.monotonic()
                    first_imu.set()
        except Exception as error:
            fail(f'IMU read failed: {type(error).__name__}: {error}')

    def writer():
        try:
            from xt_m60 import write_frame
            with ExitStack() as stack:
                # Publish the timestamp immediately after all three frame files close.
                lidar = stack.enter_context((directory / 'lidar_index.csv').open(
                    'x', newline='', encoding='utf-8', buffering=1))
                if not isolated_imu:
                    raw = stack.enter_context((imu_dir / 'imu_raw.bin').open('xb'))
                    chunks = stack.enter_context((imu_dir / 'receive_chunks.csv').open('x', newline='', encoding='utf-8'))
                    iw = csv.writer(chunks)
                    iw.writerow(('chunk_index', 'raw_offset', 'byte_count', 'qpc_ticks', 't_host_ns'))
                fields = ('seq', 'frame_index', 't_host_ns', 't_device_ns', 'width', 'height',
                          'device_timestamp_seconds', 'device_timestamp_nanoseconds',
                          'device_timestamp_type', 'device_timestamp_state',
                          'valid_point_count', 'temperature_c', 'vcsel_temperature_c',
                          'raw_path', 'pointcloud_path', 'range_path')
                lw = csv.DictWriter(lidar, fieldnames=fields, extrasaction='ignore')
                lw.writeheader()
                while True:
                    item = pending.get()
                    if item is None:
                        break
                    kind, payload = item
                    if kind == 'imu':
                        data, ticks = payload
                        raw.write(data)
                        iw.writerow((counts['imu_chunks'], counts['imu_bytes'], len(data), ticks,
                                     ticks * 1_000_000_000 // clock.frequency))
                        counts['imu_chunks'] += 1
                        counts['imu_bytes'] += len(data)
                    else:
                        index = counts['lidar_frames']
                        paths = write_frame(payload, directory, f'{index:08d}')
                        lw.writerow({**payload, **paths, 'frame_index': index})
                        counts['lidar_frames'] += 1
        except Exception as error:
            fail(f'writer failed: {type(error).__name__}: {error}')

    serial_port = adapter = imu_thread = None
    disk_thread = threading.Thread(target=writer, name='sensor-disk-writer', daemon=True)
    disk_thread.start()
    requested_window = None
    motion_cues = []
    interrupted = False

    def check_interrupt():
        if interrupt_requested() or (directory / 'control_stop.request').exists():
            raise KeyboardInterrupt

    try:
        if isolated_imu:
            launch_ticks = clock.ticks()
            receiver_log = (imu_dir / 'receiver.log').open('x', encoding='utf-8')
            receiver = subprocess.Popen([
                sys.executable, '-u', str(ROOT / 'tools/imu_receiver.py'), '--directory', str(imu_dir),
                '--port', port, '--baud', str(baud_rate), '--session-id', session_id,
                '--max-duration', str(duration_s + 3 * startup_timeout_s + 15)],
                stdout=receiver_log, stderr=subprocess.STDOUT,
                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
            ready_deadline = time.monotonic() + startup_timeout_s
            while not (imu_dir / 'ready.json').exists() and not stop.is_set():
                check_interrupt()
                refresh_receiver()
                if time.monotonic() >= ready_deadline:
                    raise TimeoutError('IMU receiver did not become ready')
                time.sleep(0.02)
            if not stop.is_set():
                proof = json.loads((imu_dir / 'ready.json').read_text(encoding='utf-8'))
                observed_ticks = clock.ticks()
                verified = (proof['qpc_frequency_hz'] == clock.frequency and
                            proof['machine_name'] == socket.gethostname() and proof['session_id'] == session_id and
                            launch_ticks <= proof['qpc_ticks'] <= observed_ticks)
                qpc_process_proof = {**proof, 'parent_before_launch_ticks': launch_ticks,
                                     'parent_after_ready_ticks': observed_ticks,
                                     'same_machine_frequency_and_bracket_verified': verified}
                if not verified:
                    raise RuntimeError('IMU receiver QPC domain verification failed')
        else:
            serial_port = serial_factory()
            serial_port.port, serial_port.baudrate = port, baud_rate
            serial_port.timeout = 0.05
            serial_port.bytesize, serial_port.parity, serial_port.stopbits = 8, 'N', 1
            serial_port.xonxoff = serial_port.rtscts = serial_port.dsrdtr = False
            serial_port.dtr = serial_port.rts = False
            serial_port.open()
            imu_thread = threading.Thread(target=receive_imu, args=(serial_port,), name='imu-receiver', daemon=True)
            imu_thread.start()
        check_interrupt()
        if isolated_lidar:
            adapter_factory = partial(IsolatedM60, check_interrupt=check_interrupt)
        adapter = adapter_factory(lidar_ip, on_frame, clock.ns, on_event=on_event,
                                  log_dir=str(directory / 'sdk_logs'))
        adapter.start(timeout_s=startup_timeout_s)
        deadline = time.monotonic() + startup_timeout_s
        while not stop.is_set() and not (first_imu.is_set() and first_lidar.is_set()):
            check_interrupt()
            if getattr(adapter, 'error', None):
                fail(f'M60 adapter error: {adapter.error}')
                break
            refresh_receiver()
            if time.monotonic() >= deadline:
                fail('startup timeout: both IMU and lidar must produce real observations')
                break
            time.sleep(0.02)
        requested_window = clock.ns()
        deadline = time.monotonic() + duration_s
        next_progress = time.monotonic()
        while not stop.is_set() and time.monotonic() < deadline:
            check_interrupt()
            refresh_receiver()
            if getattr(adapter, 'error', None):
                fail(f'M60 adapter error: {adapter.error}')
                break
            for name, observed in last_observation.items():
                if observed is None or time.monotonic() - observed > stream_timeout_s:
                    fail(f'{name} stream stalled for more than {stream_timeout_s:g} seconds')
            if guided_motion:
                elapsed = (clock.ns() - requested_window) / 1e9
                stages = ((0, 'stationary_start'), (10, 'short_linear_back_and_forth'),
                          (110, 'slow_left_right_rotation'), (210, 'stationary_end'))
                stage = max(i for i, (begin, _) in enumerate(stages) if elapsed >= begin)
                if len(motion_cues) <= stage:
                    cue = {'t_host_ns': clock.ns(), 'elapsed_s': elapsed, 'mode': stages[stage][1],
                           'performed_user_confirmed': False, 'evidence': 'controller_instruction_cue_only'}
                    motion_cues.append(cue)
                    print('MOTION_CUE ' + json.dumps(cue), flush=True)
            if time.monotonic() >= next_progress:
                print(f"Receiving: IMU {counts['imu_bytes']} bytes / {counts['imu_chunks']} blocks; "
                      f"lidar {counts['lidar_frames']} frames", flush=True)
                next_progress = time.monotonic() + 5
            time.sleep(0.02)
    except KeyboardInterrupt:
        interrupted = True
        errors.append('operator interrupted capture; retained observations are partial')
    except Exception as error:
        fail(f'acquisition failed: {type(error).__name__}: {error}')
    finally:
        # Freeze the accepted frame set before stopping IMU. Native SDK shutdown
        # must never delay the IMU stop request or the disk writer's progress.
        lidar_done.set()
        print('Stopping capture. Saving queued frames and validating data...', flush=True)
        if not stop.is_set() and first_lidar.is_set():
            time.sleep(0.15)
        stop.set()
        if receiver is not None:
            (imu_dir / 'stop.request').touch()
            try:
                receiver.wait(timeout=3)
            except subprocess.TimeoutExpired:
                receiver.kill()
                receiver.wait(timeout=3)
                fail('IMU receiver did not stop within 3 seconds; process terminated')
            refresh_receiver()
            if receiver.returncode:
                fail(f'IMU receiver exited with code {receiver.returncode}')
            receiver_log.close()
        if imu_thread is not None:
            imu_thread.join(timeout=2)
            if imu_thread.is_alive():
                fail('IMU receiver did not stop within 2 seconds')
        if serial_port is not None:
            try:
                serial_port.close()
            except Exception as error:
                fail(f'IMU close failed: {error}')
        if adapter is not None:
            try:
                adapter.close()
            except Exception as error:
                fail(f'M60 close failed: {error}')
        qpc_end = clock.ticks()
        # The writer has stopped only after every accepted observation is saved.
        drain_deadline = time.monotonic() + 30
        while disk_thread.is_alive() and time.monotonic() < drain_deadline:
            try:
                pending.put(None, timeout=0.1)
                break
            except queue.Full:
                continue
        disk_thread.join(timeout=max(0, drain_deadline - time.monotonic()))
        if disk_thread.is_alive():
            fail('writer did not drain within 30 seconds; session is partial')

    if not counts['imu_bytes']:
        fail('no IMU bytes saved')
    if not counts['lidar_frames']:
        fail('no lidar frames saved')
    imu_metadata = {
        'schema_version': 1, 'data_kind': 'real_measurement', 'port': port, 'baud_rate': baud_rate,
        'serial_mode': '8N1, no flow control, DTR false, RTS false',
        'serial_payload_bytes_sent': 0, 'sensor_configuration_changed': False,
        'capture_started_utc': started_utc, 'capture_ended_utc': datetime.now(timezone.utc).isoformat(),
        'qpc_start': qpc_start, 'qpc_end': qpc_end, 'qpc_frequency_hz': clock.frequency,
        'host_clock_api': 'Windows QueryPerformanceCounter, integer ticks * 1000000000 // frequency',
        'host_clock_id': clock_id, 'timestamp_reference': 'Immediately after serial Read returns, before queue/disk',
        'bytes_received': counts['imu_bytes'], 'read_chunks': counts['imu_chunks'],
        'capture_status': 'failed_or_partial' if errors else 'raw_bytes_received',
        'error': '; '.join(errors) or None, 'operator_reported_condition': 'unspecified',
    }
    raw_path = imu_dir / 'imu_raw.bin'
    if raw_path.exists() and not disk_thread.is_alive():
        imu_metadata['raw_sha256'] = hashlib.sha256(raw_path.read_bytes()).hexdigest()
    if isolated_imu:
        child_metadata = imu_dir / 'capture.json'
        if child_metadata.exists():
            imu_metadata = json.loads(child_metadata.read_text(encoding='utf-8'))
            counts['imu_bytes'] = imu_metadata['bytes_received']
            counts['imu_chunks'] = imu_metadata['read_chunks']
        else:
            write_json(child_metadata, imu_metadata)
            fail('IMU subprocess did not produce complete capture metadata')
    else:
        write_json(imu_dir / 'capture.json', imu_metadata)
    session = {
        'schema_version': 1, 'session_id': session_id, 'data_kind': 'real_measurement',
        'capture_started_utc': started_utc, 'capture_ended_utc': datetime.now(timezone.utc).isoformat(),
        'requested_duration_s_after_both_streams_available': duration_s,
        'stream_timeout_s': stream_timeout_s,
        'requested_window_start_host_ns': requested_window,
        'counts': counts, 'errors': errors, 'interrupted': interrupted,
        'capture_status': 'failed_or_partial' if errors else 'received_both_streams',
        'timing': {'host_clock_id': clock_id, 'host_clock_api': imu_metadata['host_clock_api'],
                   'qpc_frequency_hz': clock.frequency,
                   'imu_isolated_receiver_process': isolated_imu,
                   'lidar_isolated_receiver_process': isolated_lidar,
                   'qpc_process_domain_verification': qpc_process_proof,
                   'synchronization_level': 'host_receive_time_only',
                   'imu_timestamp_reference': imu_metadata['timestamp_reference'],
                   'lidar_timestamp_reference': 'Manufacturer SDK frame callback entry before snapshot/queue/disk',
                   'hardware_sync_verified': False, 'device_clock_alignment_verified': False,
                   'sample_time_uncertainty_ns': None,
                   'transport_and_sdk_latency_calibrated': False},
        'lidar': getattr(adapter, 'metadata', {}) if adapter is not None else {},
        'software': {'python': sys.version, 'gil_switch_interval_s': sys.getswitchinterval()},
        'motion': {'instruction_cues': motion_cues, 'segments': [], 'effective_motion_duration_s_verified': None,
                   'two_motion_modes_verified': False},
        'step3_full_experiment_completed': False,
        'limitations': ['Times align host observations, not hardware sensor sample times.',
                        'No motion labels or rigid installation are inferred from recording.',
                        'Device timestamps retain their original independent epochs.'],
    }
    write_json(directory / 'sdk_events.json', events)
    # Preserve acquisition metadata even if the process dies during postprocessing.
    write_json(directory / 'evidence/acquisition.json', session)
    try:
        if disk_thread.is_alive():
            raise RuntimeError('Writer still active; raw integrity and decoding cannot be established')
        from decode_h30 import decode_capture
        decoded = decode_capture(imu_dir, directory / 'imu')
        session['imu_validation_status'] = decoded['status']
        if decoded['status'] != 'pass':
            errors.append('IMU raw validation failed; see imu/validation.json')
        from align_sensors import align_capture
        alignment = align_capture(directory / 'imu/decoded.csv', directory / 'lidar_index.csv',
                                  directory / 'aligned', max_imu_gap_ms=max_imu_gap_ms, clock_id=clock_id)
        session['alignment_status'] = alignment.get('status')
        if alignment.get('status') != 'pass':
            errors.append('Receive-time alignment failed; see aligned/quality.json')
    except Exception as error:
        errors.append(f'postprocessing failed: {type(error).__name__}: {error}')
    if errors:
        session['capture_status'] = 'failed_or_partial'
    session['overall_status'] = 'fail' if errors else 'pass'
    write_json(directory / 'session.json', session)
    print(f"Capture {session['capture_status']}; alignment {session.get('alignment_status', 'unavailable')}: {directory}", flush=True)
    return session


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--duration', type=float, default=20)
    parser.add_argument('--imu-port', default='COM5')
    parser.add_argument('--baud-rate', type=int, default=460800)
    parser.add_argument('--lidar-ip', default='192.168.0.101')
    parser.add_argument('--max-imu-gap-ms', type=float, default=20)
    parser.add_argument('--queue-size', type=int, default=128)
    parser.add_argument('--startup-timeout', type=float, default=15)
    parser.add_argument('--stream-timeout', type=float, default=2)
    parser.add_argument('--guided-motion', action='store_true', help='220s protocol cues; instructions are not proof of performed motion')
    args = parser.parse_args(argv)
    output = args.output_dir or ROOT / 'data' / (datetime.now().strftime('%Y%m%d_%H%M%S') + '_sync_' + uuid.uuid4().hex[:8])
    # Avoid asynchronous KeyboardInterrupt inside Popen, drain, or postprocessing.
    # Signal handlers only latch intent, including repeated Ctrl+C during cleanup.
    interrupted = False

    def request_stop(signum, frame):
        nonlocal interrupted
        interrupted = True

    previous = signal.signal(signal.SIGINT, request_stop)
    try:
        result = capture(output, args.duration, args.imu_port, args.baud_rate, args.lidar_ip,
                         args.max_imu_gap_ms, args.queue_size, args.startup_timeout,
                         stream_timeout_s=args.stream_timeout, guided_motion=args.guided_motion,
                         interrupt_requested=lambda: interrupted)
        return 0 if not result['errors'] and result.get('alignment_status') == 'pass' else 1
    except (OSError, ValueError, ImportError, RuntimeError) as error:
        print(f'capture failed: {error}', file=sys.stderr)
        return 2
    finally:
        signal.signal(signal.SIGINT, previous)


if __name__ == '__main__':
    raise SystemExit(main())

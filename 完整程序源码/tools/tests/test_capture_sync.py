"""Synthetic transports exercise acquisition failures without opening hardware."""
import csv
import hashlib
import importlib.util
import json
import signal
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch


TOOLS = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('capture_sync_under_test', TOOLS / 'capture_sync.py')
capture_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(capture_module)


def imu_frame(tid):
    payload = bytes((0x10, 12)) + struct.pack('<iii', 0, 0, 9806650)
    payload += bytes((0x20, 12)) + struct.pack('<iii', 0, 0, 0)
    body = struct.pack('<HB', tid, len(payload)) + payload
    a = b = 0
    for value in body:
        a = (a + value) & 255
        b = (b + a) & 255
    return b'YS' + body + bytes((a, b))


class FakeClock:
    frequency = 10_000_003

    def ticks(self):
        # A large, non-round tick value catches floating-point conversions.
        return 2**54 + time.perf_counter_ns() * self.frequency // 1_000_000_000

    def ns(self):
        return self.ticks() * 1_000_000_000 // self.frequency


class FakeSerial:
    def __init__(self, *, empty=False, fail_after=None, interval=0.003):
        self.empty = empty
        self.fail_after = fail_after
        self.interval = interval
        self.reads = 0
        self.opened = False
        self.closed = False
        self.ready = threading.Event()

    def open(self):
        self.opened = True

    def close(self):
        self.closed = True

    @property
    def in_waiting(self):
        return len(imu_frame(1)) * 2

    def read(self, size):
        time.sleep(self.interval)
        if self.empty:
            return b''
        if self.fail_after is not None and self.reads >= self.fail_after:
            raise OSError('synthetic serial disconnect')
        tid = self.reads * 2 + 1
        self.reads += 1
        self.ready.set()
        # Two complete samples intentionally share one receive completion.
        return imu_frame(tid) + imu_frame(tid + 1)


class FakeAdapter:
    def __init__(self, ip, on_frame, clock_ns, *, on_event=None, log_dir=None,
                 serial_port=None, mode='normal'):
        self.on_frame = on_frame
        self.clock_ns = clock_ns
        self.on_event = on_event
        self.serial_port = serial_port
        self.mode = mode
        self.error = None
        self.metadata = {'test_fixture': True, 'ip': ip}
        self.done = threading.Event()
        self.thread = None
        self.seq = 0
        self.closed = False

    def emit(self):
        self.on_frame({'seq': self.seq, 'width': 1, 'height': 1,
                       't_host_ns': self.clock_ns(), 't_device_ns': None})
        self.seq += 1

    def start(self, timeout_s):
        if self.serial_port and not self.serial_port.empty:
            self.serial_port.ready.wait(0.2)
            time.sleep(0.002)
        if self.mode == 'empty':
            return
        self.emit()
        if self.mode == 'raise_after_frame':
            raise RuntimeError('synthetic SDK startup failure')
        if self.mode == 'event_error':
            self.on_event({'level': 'error', 'message': 'synthetic callback failure'})
            return
        if self.mode == 'silent_after_first_frame':
            return

        def produce():
            while not self.done.wait(0.012):
                if self.mode == 'adapter_error':
                    self.error = 'synthetic SDK connection lost'
                    return
                self.emit()

        self.thread = threading.Thread(target=produce, daemon=True)
        self.thread.start()

    def close(self):
        self.done.set()
        if self.thread:
            self.thread.join(0.5)
        self.closed = True


def save_fake_frame(snapshot, output_dir, stem):
    result = {}
    for key, folder, suffix in (('raw_path', 'raw/lidar', '.xbin'),
                                ('pointcloud_path', 'pointclouds', '.pcd'),
                                ('range_path', 'ranges', '.npz')):
        relative = Path(folder) / (stem + suffix)
        path = Path(output_dir) / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b'synthetic transport fixture')
        result[key] = relative.as_posix()
    return result


def sdk_double(pipe, stop, mode, log_dir, timeout_s):
    pipe.send(('ready', {'test_fixture': True}))
    time.sleep(0.02)
    pipe.send(('frame', {'seq': 7, 't_host_ns': FakeClock().ns(), 'width': 1, 'height': 1}))
    if mode == 'crash':
        return
    stop.poll(5)
    if mode == 'blocked':
        time.sleep(30)
    pipe.send(('closed', {'frame_callbacks': 1}))


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.output = self.root / 'measurement'
        self.serial = FakeSerial()
        self.adapters = []
        self.mode = 'normal'
        self.fake_module = types.ModuleType('xt_m60')
        self.fake_module.write_frame = save_fake_frame
        self.path_patch = patch.object(sys, 'path', [str(TOOLS), *sys.path])
        self.path_patch.start()
        self.addCleanup(self.path_patch.stop)
        self.modules_patch = patch.dict(sys.modules, {'xt_m60': self.fake_module})
        self.modules_patch.start()
        self.addCleanup(self.modules_patch.stop)

    def adapter_factory(self, *args, **kwargs):
        adapter = FakeAdapter(*args, **kwargs, serial_port=self.serial, mode=self.mode)
        self.adapters.append(adapter)
        return adapter

    def run_capture(self, duration_s=0.075, **kwargs):
        return capture_module.capture(
            self.output, duration_s=duration_s, startup_timeout_s=0.1,
            serial_factory=lambda: self.serial, adapter_factory=self.adapter_factory,
            clock=FakeClock(), **kwargs)

    def test_integer_qpc_conversion_does_not_round_large_ticks(self):
        clock = types.SimpleNamespace(ticks=lambda: 2**61 + 17, frequency=10_000_003)
        result = capture_module.QpcClock.ns(clock)
        self.assertIsInstance(result, int)
        self.assertEqual(result, (2**61 + 17) * 1_000_000_000 // 10_000_003)

    def test_repeated_ctrl_c_is_cooperative_and_restores_handler(self):
        original = signal.getsignal(signal.SIGINT)
        def simulate(*args, interrupt_requested, **kwargs):
            self.assertFalse(interrupt_requested())
            for _ in range(2):
                signal.raise_signal(signal.SIGINT)
                self.assertTrue(interrupt_requested())
            return {'errors': ['interrupted']}
        with patch.object(capture_module, 'capture', simulate):
            self.assertEqual(capture_module.main([]), 1)
        self.assertIs(signal.getsignal(signal.SIGINT), original)

    def test_visible_index_and_imu_tail_on_early_stop(self):
        def stop_after_two_frames():
            index = self.output / 'lidar_index.csv'
            return index.exists() and len(index.read_text(encoding='utf8').splitlines()) >= 3
        result = self.run_capture(duration_s=0.5, interrupt_requested=stop_after_two_frames)
        self.assertTrue(result['interrupted'])
        self.assertGreaterEqual(result['counts']['lidar_frames'], 2)
        self.assertEqual(result['alignment_status'], 'pass')
        self.assertTrue((self.output / 'session.json').is_file())

    def test_isolated_sdk_finishes_crashes_or_blocks_at_close(self):
        from lidar_receiver import IsolatedM60
        for mode in ('normal', 'crash', 'blocked'):
            with self.subTest(mode=mode):
                out = self.root / mode
                def factory(ip, *args, **kwargs):
                    return IsolatedM60(mode, *args, worker=sdk_double, close_timeout=0.6, **kwargs)
                result = capture_module.capture(
                    out, duration_s=0.05, startup_timeout_s=1, serial_factory=FakeSerial,
                    adapter_factory=factory, clock=FakeClock())
                self.assertEqual(result['counts']['lidar_frames'], 1)
                self.assertTrue((out / 'session.json').is_file())
                self.assertTrue((out / 'imu/decoded.csv').is_file())
                self.assertTrue((out / 'aligned/quality.json').is_file())
                errors = ' '.join(result['errors'])
                if mode == 'blocked':
                    self.assertIn('SDK shutdown exceeded', errors)
                elif mode == 'crash':
                    self.assertIn('before shutdown acknowledgement', errors)
                else:
                    self.assertEqual(result['lidar']['frame_callbacks'], 1)
                    self.assertNotIn('M60 close failed', errors)

    def test_windows_heartbeat_access_race_is_advisory(self):
        path = self.root / 'heartbeat.json'
        path.write_text('{"bytes_received": 67}', encoding='utf-8')
        self.assertEqual(capture_module.read_heartbeat(path)['bytes_received'], 67)
        with patch.object(Path, 'read_text', side_effect=PermissionError('atomic rename')):
            self.assertIsNone(capture_module.read_heartbeat(path))
        self.assertIsNone(capture_module.read_heartbeat(self.root / 'not_yet_written.json'))

    def test_real_chunk_times_and_bytes_survive_round_trip_decode(self):
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'received_both_streams')
        self.assertEqual(result['errors'], [])
        self.assertTrue(self.serial.opened)
        self.assertTrue(self.serial.closed)
        self.assertTrue(self.adapters[0].closed)
        self.assertFalse(self.serial.dtr)
        self.assertFalse(self.serial.rts)
        raw_dir = self.output / 'raw/imu'
        metadata = json.loads((raw_dir / 'capture.json').read_text(encoding='utf-8'))
        raw = (raw_dir / 'imu_raw.bin').read_bytes()
        self.assertEqual(metadata['raw_sha256'], hashlib.sha256(raw).hexdigest())
        self.assertEqual(metadata['bytes_received'], len(raw))
        with (raw_dir / 'receive_chunks.csv').open(newline='', encoding='utf-8') as stream:
            chunks = list(csv.DictReader(stream))
        for row in chunks:
            self.assertEqual(int(row['t_host_ns']),
                             int(row['qpc_ticks']) * 1_000_000_000 // FakeClock.frequency)
        with (self.output / 'imu/decoded.csv').open(newline='', encoding='utf-8') as stream:
            decoded = list(csv.DictReader(stream))
        self.assertEqual(len(decoded), 2 * len(chunks))
        for left, right in zip(decoded[::2], decoded[1::2]):
            self.assertEqual(left['t_host_ns'], right['t_host_ns'])
            self.assertEqual(left['receive_chunk_index'], right['receive_chunk_index'])
            self.assertEqual(left['t_device_ns'], '')
        self.assertEqual(result['timing']['synchronization_level'], 'host_receive_time_only')
        self.assertFalse(result['timing']['hardware_sync_verified'])
        self.assertFalse(result['step3_full_experiment_completed'])

    def test_serial_disconnect_keeps_partial_raw_data_and_errors(self):
        self.serial.fail_after = 4
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertGreater(result['counts']['imu_bytes'], 0)
        self.assertTrue(any('synthetic serial disconnect' in item for item in result['errors']))
        self.assertTrue((self.output / 'raw/imu/capture.json').is_file())
        self.assertTrue((self.output / 'session.json').is_file())

    def test_sdk_startup_exception_preserves_accepted_observations(self):
        self.mode = 'raise_after_frame'
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertGreater(result['counts']['imu_bytes'], 0)
        self.assertEqual(result['counts']['lidar_frames'], 1)
        self.assertTrue(any('synthetic SDK startup failure' in error for error in result['errors']))
        self.assertTrue(self.serial.closed)
        self.assertTrue(self.adapters[0].closed)

    def test_sdk_callback_error_is_not_silently_ignored(self):
        self.mode = 'event_error'
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertTrue(any('synthetic callback failure' in error for error in result['errors']))

    def test_adapter_error_during_capture_is_reported(self):
        self.mode = 'adapter_error'
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertTrue(any('synthetic SDK connection lost' in error for error in result['errors']))

    def test_lidar_stall_after_successful_start_is_a_failure(self):
        self.mode = 'silent_after_first_frame'
        # Leave multiple watchdog polls after timeout even under Windows scheduling jitter.
        result = self.run_capture(duration_s=0.5, stream_timeout_s=0.1)
        self.assertEqual(result['overall_status'], 'fail')
        self.assertTrue(any('lidar stream stalled' in error for error in result['errors']))

    def test_imu_stall_after_successful_start_is_a_failure(self):
        original_read = self.serial.read
        def silently_stalled(size):
            if self.serial.reads >= 4:
                time.sleep(0.003)
                return b''
            return original_read(size)
        self.serial.read = silently_stalled
        result = self.run_capture(duration_s=0.5, stream_timeout_s=0.1)
        self.assertEqual(result['overall_status'], 'fail')
        self.assertTrue(any('imu stream stalled' in error for error in result['errors']))

    def test_queue_overflow_stops_capture_without_claiming_lossless_success(self):
        def slow_write(*args):
            time.sleep(0.04)
            return save_fake_frame(*args)
        self.fake_module.write_frame = slow_write
        self.serial.interval = 0.001
        result = self.run_capture(queue_size=1)
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertGreater(result['counts']['queue_overflows'], 0)
        self.assertTrue(any('queue full' in error for error in result['errors']))
        raw_dir = self.output / 'raw/imu'
        metadata = json.loads((raw_dir / 'capture.json').read_text(encoding='utf-8'))
        self.assertEqual(metadata['bytes_received'], (raw_dir / 'imu_raw.bin').stat().st_size)
        self.assertEqual(metadata['capture_status'], 'failed_or_partial')

    def test_missing_imu_stream_never_reports_received_both_streams(self):
        self.serial.empty = True
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertEqual(result['counts']['imu_bytes'], 0)
        self.assertTrue(any('startup timeout' in error for error in result['errors']))
        self.assertTrue(any('no IMU bytes' in error for error in result['errors']))

    def test_missing_lidar_stream_never_reports_received_both_streams(self):
        self.mode = 'empty'
        result = self.run_capture()
        self.assertEqual(result['capture_status'], 'failed_or_partial')
        self.assertEqual(result['counts']['lidar_frames'], 0)
        self.assertTrue(any('no lidar frames' in error for error in result['errors']))

    def test_existing_output_is_preserved_before_transports_are_created(self):
        self.output.mkdir()
        sentinel = self.output / 'evidence.txt'
        sentinel.write_text('keep me', encoding='utf-8')
        with self.assertRaisesRegex(ValueError, 'already exists'):
            self.run_capture()
        self.assertEqual(sentinel.read_text(encoding='utf-8'), 'keep me')
        self.assertFalse(self.serial.opened)
        self.assertEqual(self.adapters, [])

    def test_invalid_duration_does_not_create_measurement_folder(self):
        for duration in (0, -1, float('nan'), float('inf'), 7201):
            with self.subTest(duration=duration), self.assertRaises(ValueError):
                capture_module.capture(self.output, duration_s=duration,
                                       serial_factory=lambda: self.serial,
                                       adapter_factory=self.adapter_factory, clock=FakeClock())
        self.assertFalse(self.output.exists())


if __name__ == '__main__':
    unittest.main()

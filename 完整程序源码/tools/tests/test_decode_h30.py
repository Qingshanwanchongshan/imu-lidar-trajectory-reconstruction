"""Synthetic byte fixtures verify decoding, not actual device accuracy."""
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest

SPEC = importlib.util.spec_from_file_location('decode_h30', Path(__file__).resolve().parents[1] / 'decode_h30.py')
decoder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(decoder)


def packet(kind, values, fmt='iii'):
    body = struct.pack('<' + fmt, *values)
    return bytes((kind, len(body))) + body


def frame(tid, payload):
    body = struct.pack('<HB', tid, len(payload)) + payload
    return b'YS' + body + decoder.checksum(body)


class DecodeTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def fixture(self, raw, sizes=None, times=None):
        directory = self.root / 'capture'
        directory.mkdir()
        (directory / 'imu_raw.bin').write_bytes(raw)
        sizes = sizes or [len(raw)]
        times = times or [100 + i for i in range(len(sizes))]
        with (directory / 'receive_chunks.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(('chunk_index', 'raw_offset', 'byte_count', 'qpc_ticks', 't_host_ns'))
            offset = 0
            for i, (size, ticks) in enumerate(zip(sizes, times)):
                writer.writerow((i, offset, size, ticks, ticks * 100))
                offset += size
        metadata = {'raw_sha256': hashlib.sha256(raw).hexdigest(), 'bytes_received': len(raw),
                    'qpc_frequency_hz': 10000000, 'qpc_start': 0, 'qpc_end': 100000,
                    'read_chunks': len(sizes), 'data_kind': 'synthetic_test_fixture',
                    'serial_payload_bytes_sent': 0, 'sensor_configuration_changed': False}
        (directory / 'capture.json').write_text(json.dumps(metadata), encoding='utf-8')
        return directory

    def parse(self, raw, sizes=None, times=None):
        directory = self.fixture(raw, sizes, times)
        data, chunks, _, _ = decoder.read_capture(directory)
        return decoder.parse_frames(data, chunks)

    def core(self):
        return packet(0x10, (-1000000, 2000000, 9806650)) + packet(0x20, (90000000, -180000000, 0))

    def test_signed_scales_gyro_radians_and_pitch_roll_order(self):
        payload = self.core() + packet(0x40, (1000000, 2000000, -3000000))
        payload += packet(0x41, (1000000, 0, 0, 0), 'iiii')
        values, stats = self.parse(frame(123, payload))
        self.assertEqual(stats['checksum_failure_candidates'], 0)
        item = values[0]
        self.assertAlmostEqual(item['ax_m_s2'], -1)
        self.assertAlmostEqual(item['az_m_s2'], 9.80665)
        self.assertAlmostEqual(item['gx_rad_s'], math.pi / 2)
        self.assertAlmostEqual(item['gy_rad_s'], -math.pi)
        self.assertEqual((item['pitch_deg'], item['roll_deg'], item['yaw_deg']), (1, 2, -3))
        self.assertEqual(item['q0'], 1)

    def test_last_byte_chunk_and_duplicate_receive_times_preserved(self):
        first, second = frame(1, self.core()), frame(2, self.core())
        raw = first + second
        values, _ = self.parse(raw, [10, len(raw) - 10], [100, 200])
        self.assertEqual([v['receive_chunk_index'] for v in values], [1, 1])
        self.assertEqual([v['t_host_ns'] for v in values], [20000, 20000])

    def test_checksum_corruption_recovers_next_frame(self):
        damaged = bytearray(frame(1, self.core()))
        damaged[-1] ^= 1
        values, stats = self.parse(bytes(damaged) + frame(2, self.core()))
        self.assertEqual([v['seq'] for v in values], [2])
        self.assertEqual(stats['checksum_failure_candidates'], 1)

    def test_incomplete_false_length_recovers_later_frame(self):
        raw = b'YS\x01\x00\xffbroken' + frame(2, self.core())
        values, stats = self.parse(raw)
        self.assertEqual(len(values), 1)
        self.assertEqual(stats['incomplete_length_candidates_before_later_valid_frame'], 1)

    def test_tlv_wrong_known_length_blanks_frame(self):
        values, stats = self.parse(frame(1, bytes((0x10, 1, 0)) + packet(0x20, (0, 0, 0))))
        self.assertEqual(stats['malformed_tlv_frames'], 1)
        self.assertFalse(values[0]['tlv_valid'])
        self.assertIsNone(values[0]['gx_rad_s'])

    def test_tlv_duplicate_and_boundary_error(self):
        payload = self.core() + packet(0x10, (0, 0, 1))
        values, _ = self.parse(frame(1, payload))
        self.assertIn('duplicate', values[0]['tlv_errors'])

    def test_tlv_overrun_does_not_read_checksum_as_payload(self):
        values, _ = self.parse(frame(1, bytes((0x10, 12, 1, 2))))
        self.assertIn('exceeds payload', values[0]['tlv_errors'])
        self.assertIsNone(values[0]['ax_m_s2'])

    def test_unknown_tlv_is_retained_in_counts_and_skipped(self):
        values, stats = self.parse(frame(1, self.core() + bytes((0xee, 2, 1, 2))))
        self.assertTrue(values[0]['tlv_valid'])
        self.assertEqual(stats['tlv_type_length_counts']['0xee/2'], 1)

    def test_missing_fields_never_carried_forward(self):
        values, _ = self.parse(frame(1, self.core()) + frame(2, packet(0x20, (0, 0, 0))))
        self.assertIsNotNone(values[0]['ax_m_s2'])
        self.assertIsNone(values[1]['ax_m_s2'])
        self.assertIsNone(values[1]['t_device_ns'])

    def test_sample_timestamp_is_unsigned_unaligned_microseconds(self):
        values, _ = self.parse(frame(1, self.core() + packet(0x51, (0xffffffff,), 'I')))
        self.assertEqual(values[0]['sample_timestamp_us_raw'], 4294967295)
        self.assertEqual(values[0]['t_device_ns'], 4294967295000)

    def test_tid_wrap_and_batching_are_reported_without_fake_timestamps(self):
        raw = frame(60000, self.core()) + frame(1, self.core())
        source = self.fixture(raw)
        result = decoder.decode_capture(source, self.root / 'output')
        self.assertEqual(result['sequence']['verified_60000_to_1_wraps'], 1)
        self.assertEqual(result['sequence']['unexpected_transitions'], 0)
        self.assertEqual(result['receive_timing']['consecutive_equal_frame_receive_timestamps'], 1)
        self.assertIsNone(result['receive_timing']['frame_count_rate_hz_over_host_coverage'])
        self.assertFalse(result['hardware_sync_verified'])
        self.assertFalse(result['stationary_state_verified'])

    def test_capture_boundaries_do_not_imply_checksum_failures(self):
        good = frame(1, self.core())
        values, stats = self.parse(b'partial' + good + good[:9])
        self.assertEqual(len(values), 1)
        self.assertEqual(stats['leading_unframed_bytes'], 7)
        self.assertEqual(stats['trailing_incomplete_frame_bytes'], 9)
        self.assertEqual(stats['checksum_failure_candidates'], 0)

    def test_out_of_range_tid_prevents_passing(self):
        source = self.fixture(frame(0, self.core()) + frame(1, self.core()))
        result = decoder.decode_capture(source, self.root / 'output')
        self.assertEqual(result['status'], 'fail')
        self.assertEqual(result['sequence']['out_of_range_tid_count'], 1)
        self.assertIn('outside', ' '.join(result['failures']))

    def test_sequence_continuity_anomaly_prevents_passing(self):
        source = self.fixture(frame(10, self.core()) + frame(12, self.core()))
        result = decoder.decode_capture(source, self.root / 'output')
        self.assertEqual(result['status'], 'fail')
        self.assertEqual(result['sequence']['unexpected_transitions'], 1)
        self.assertIn('does not prove packet loss', ' '.join(result['failures']))

    def test_partial_or_errored_capture_prevents_passing(self):
        source = self.fixture(frame(1, self.core()))
        path = source / 'capture.json'
        metadata = json.loads(path.read_text())
        metadata['error'] = 'Read interrupted'
        path.write_text(json.dumps(metadata))
        result = decoder.decode_capture(source, self.root / 'error_output')
        self.assertEqual(result['status'], 'fail')
        self.assertIn('capture error', ' '.join(result['failures']))
        metadata['error'] = None
        metadata['capture_status'] = 'failed_or_partial'
        path.write_text(json.dumps(metadata))
        result = decoder.decode_capture(source, self.root / 'partial_output')
        self.assertEqual(result['status'], 'fail')
        self.assertIn('completed', ' '.join(result['failures']))

    def test_sha_mismatch_is_rejected(self):
        source = self.fixture(frame(1, self.core()))
        with (source / 'imu_raw.bin').open('ab') as stream:
            stream.write(b'x')
        with self.assertRaisesRegex(decoder.DecodeError, 'SHA256'):
            decoder.read_capture(source)

    def test_duplicate_header_and_backwards_chunk_times_rejected(self):
        source = self.fixture(frame(1, self.core()), [10, len(frame(1, self.core())) - 10], [200, 100])
        with self.assertRaisesRegex(decoder.DecodeError, 'backwards'):
            decoder.read_capture(source)
        index = source / 'receive_chunks.csv'
        text = index.read_text()
        index.write_text(text.replace('chunk_index,raw_offset', 'chunk_index,chunk_index'))
        with self.assertRaisesRegex(decoder.DecodeError, 'duplicate'):
            decoder.read_capture(source)

    def test_nonfinite_json_and_output_overwrite_rejected(self):
        source = self.fixture(frame(1, self.core()))
        output = self.root / 'output'
        decoder.decode_capture(source, output)
        with self.assertRaisesRegex(decoder.DecodeError, 'already exists'):
            decoder.decode_capture(source, output)
        path = source / 'capture.json'
        path.write_text(path.read_text()[:-1] + ',"bad":NaN}')
        with self.assertRaisesRegex(decoder.DecodeError, 'nonfinite'):
            decoder.read_capture(source)


if __name__ == '__main__':
    unittest.main()

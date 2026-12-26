"""Synthetic fixtures verify association logic, not physical synchronization."""
import contextlib
import csv
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest


SPEC = importlib.util.spec_from_file_location('align_sensors', Path(__file__).resolve().parents[1] / 'align_sensors.py')
align = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(align)


def imu(times):
    return [dict(seq=i + 1, frame_index=i, t_host_ns=t, t_device_ns=None,
                 valid_for_alignment=True, tlv_valid=True,
                 **dict(zip(align.AXES, (0, 0, 9.81, 0, 0, 0))))
            for i, t in enumerate(times)]


def lidar(times):
    return [dict(seq=i, frame_index=i, t_host_ns=t, t_device_ns=None,
                 pointcloud_path=f'pointclouds/{i}.pcd', range_path=f'ranges/{i}.bin')
            for i, t in enumerate(times)]


class AssociationTests(unittest.TestCase):
    def test_lidar_uint16_sequence_rollover_is_not_an_anomaly(self):
        frames = lidar([0, 10, 20])
        for item, seq in zip(frames, (65534, 65535, 0)):
            item['seq'] = seq
        self.assertEqual(align.stream_summary(frames, 'lidar')['sequence_increment_anomalies'], 0)

    def run_alignment(self, itimes, ltimes, gap=20):
        return align.associate(imu(itimes), lidar(ltimes), gap, 'one-process-qpc-session')

    def test_duplicate_imu_times_preserve_all_samples_and_exact_groups(self):
        rows, quality = self.run_alignment([0, 10, 10, 20, 30], [10, 20])
        self.assertEqual(quality['status'], 'pass')
        self.assertEqual(quality['imu']['equal_receive_time_transitions'], 1)
        self.assertEqual(rows[0]['nearest_imu_frame_index_first'], 1)
        self.assertEqual(rows[0]['nearest_imu_frame_index_last'], 2)
        self.assertEqual(rows[0]['nearest_imu_group_count'], 2)
        self.assertEqual(rows[0]['before_imu_t_host_ns'], 10)
        self.assertEqual(rows[0]['after_imu_t_host_ns'], 10)
        self.assertEqual(rows[0]['imu_bracket_span_ns'], 0)
        self.assertEqual(rows[0]['nearest_imu_minus_lidar_ns'], 0)
        self.assertIsNone(rows[0]['imu_interval_sample_count'])

    def test_frame_interval_keeps_every_high_rate_sample_once(self):
        rows, quality = self.run_alignment([0, 5, 10, 10, 15, 20, 25], [0, 10, 20])
        self.assertEqual(quality['status'], 'pass')
        self.assertEqual(rows[1]['imu_interval_sample_count'], 3)
        self.assertEqual(rows[1]['imu_interval_frame_index_first'], 1)
        self.assertEqual(rows[1]['imu_interval_frame_index_last'], 3)
        self.assertEqual(rows[2]['imu_interval_sample_count'], 2)
        self.assertEqual(rows[2]['imu_interval_frame_index_first'], 4)
        self.assertEqual(rows[2]['imu_interval_frame_index_last'], 5)

    def test_nearest_tie_uses_earlier_group_and_signed_difference(self):
        rows, _ = self.run_alignment([0, 10, 20, 30], [5, 17])
        self.assertEqual(rows[0]['nearest_imu_t_host_ns'], 0)
        self.assertEqual(rows[0]['nearest_imu_minus_lidar_ns'], -5)
        self.assertEqual(rows[1]['nearest_imu_t_host_ns'], 20)
        self.assertEqual(rows[1]['nearest_imu_minus_lidar_ns'], 3)

    def test_no_bounds_are_diagnostic_only_no_extrapolation(self):
        rows, quality = self.run_alignment([10, 20, 30], [5, 25, 35])
        self.assertEqual(quality['status'], 'fail')
        self.assertEqual(rows[0]['status'], 'unbracketed')
        self.assertEqual(rows[1]['status'], 'unbracketed_interval')
        self.assertEqual(rows[2]['status'], 'unbracketed_interval')
        self.assertTrue(all(not row['usable_for_receive_time_alignment'] for row in rows))
        self.assertIsNone(rows[0]['before_imu_t_host_ns'])
        self.assertIsNone(rows[2]['after_imu_t_host_ns'])

    def test_imu_gap_blocks_match(self):
        rows, quality = self.run_alignment([0, 100_000_000, 200_000_000], [50_000_000, 150_000_000])
        self.assertEqual(quality['status'], 'fail')
        self.assertEqual(rows[0]['status'], 'imu_gap')
        self.assertEqual(rows[0]['imu_bracket_span_ns'], 100_000_000)
        self.assertFalse(rows[0]['usable_for_receive_time_alignment'])

    def test_exact_endpoints_do_not_hide_gap_between_lidar_frames(self):
        rows, quality = self.run_alignment([0, 100_000_000], [0, 100_000_000])
        self.assertEqual(quality['status'], 'fail')
        self.assertEqual(rows[0]['status'], 'matched')
        self.assertEqual(rows[1]['status'], 'imu_gap')
        self.assertEqual(rows[1]['imu_bracket_span_ns'], 0)
        self.assertEqual(rows[1]['imu_interval_max_positive_gap_ns'], 100_000_000)

    def test_gap_crossing_window_boundary_checked_in_full(self):
        _, quality = self.run_alignment([0, 100_000_000, 110_000_000], [90_000_000, 105_000_000])
        self.assertEqual(quality['imu_common_gaps_above_threshold'], 1)
        self.assertEqual(quality['imu_gaps_intersecting_common_coverage_ms']['max'], 100)

    def test_outside_coverage_gap_does_not_fail(self):
        _, quality = self.run_alignment([0, 100_000_000, 110_000_000, 120_000_000, 200_000_000],
                                         [100_000_000, 120_000_000])
        self.assertEqual(quality['status'], 'pass')
        self.assertEqual(quality['imu_common_gaps_above_threshold'], 0)

    def test_equal_lidar_times_kept_with_empty_interval(self):
        rows, quality = self.run_alignment([0, 10, 20, 30], [5, 5, 25])
        self.assertEqual(quality['status'], 'pass')
        self.assertEqual(quality['lidar']['equal_receive_time_transitions'], 1)
        self.assertEqual(rows[1]['imu_interval_sample_count'], 0)
        self.assertIsNone(rows[1]['imu_interval_frame_index_first'])
        self.assertEqual(rows[1]['imu_interval_max_positive_gap_ns'], 0)

    def test_invalid_imu_rows_excluded_not_carried_forward(self):
        data = imu([0, 10, 20, 30])
        data[1]['valid_for_alignment'] = False
        rows, quality = align.associate(data, lidar([0, 20]), clock_id='qpc')
        self.assertEqual(quality['status'], 'fail')
        self.assertEqual(quality['imu_excluded_samples'], 1)
        self.assertEqual(rows[1]['imu_interval_sample_count'], 1)
        self.assertEqual(rows[1]['imu_interval_frame_index_first'], 2)

    def test_empty_or_single_stream_is_readable_failure(self):
        for data, frames in (([], []), (imu([0]), lidar([0, 10])), (imu([0, 10]), [])):
            with self.subTest(data=data, frames=frames):
                rows, quality = align.associate(data, frames, clock_id='qpc')
                self.assertEqual(quality['status'], 'fail')
                self.assertEqual(len(rows), len(frames))

    def test_180_second_coverage_does_not_claim_motion(self):
        _, quality = self.run_alignment([0, 180_000_000_000], [0, 180_000_000_000], gap=180001)
        self.assertTrue(quality['common_coverage_at_least_180_s'])
        self.assertIsNone(quality['effective_motion_duration_s_verified'])
        self.assertFalse(quality['two_motion_modes_verified'])
        self.assertFalse(quality['hardware_sync_verified'])
        self.assertFalse(quality['device_clock_alignment_verified'])
        self.assertFalse(quality['sensor_sampling_times_estimated'])

    def test_h30_documented_sequence_rollover(self):
        data = imu([0, 10, 20])
        data[0]['seq'], data[1]['seq'], data[2]['seq'] = 60000, 1, 2
        _, quality = align.associate(data, lidar([0, 20]), clock_id='qpc')
        self.assertEqual(quality['imu']['sequence_increment_anomalies'], 0)

    def test_clock_identifier_required_and_invalid_gap_rejected(self):
        _, quality = align.associate(imu([0, 10]), lidar([0, 10]))
        self.assertEqual(quality['status'], 'fail')
        for gap in (0, -1, float('nan'), float('inf')):
            with self.subTest(gap=gap), self.assertRaises(ValueError):
                self.run_alignment([0, 10], [0, 10], gap)


class FileTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def write(self, filename, rows, fields):
        path = self.root / filename
        with path.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(rows)
        return path

    def streams(self, itimes=(0, 10, 10, 20), ltimes=(5, 15)):
        return self.write('imu.csv', imu(itimes), align.BASE + ('tlv_valid',) + align.AXES), self.write('lidar.csv', lidar(ltimes), align.LIDAR_FIELDS)

    def test_full_csv_outputs_preserve_integer_precision_paths_and_boolean(self):
        base = 123456789012345678901
        ipath, lpath = self.streams((base, base + 10, base + 10, base + 20), (base + 5, base + 15))
        quality = align.align_capture(ipath, lpath, self.root / 'aligned', clock_id='qpc')
        self.assertEqual(quality['status'], 'pass')
        with (self.root / 'aligned' / 'associations.csv').open(newline='', encoding='utf-8') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[0]['lidar_t_host_ns'], str(base + 5))
        self.assertEqual(rows[0]['pointcloud_path'], 'pointclouds/0.pcd')
        self.assertEqual(rows[0]['range_path'], 'ranges/0.bin')
        self.assertEqual(rows[0]['usable_for_receive_time_alignment'], 'True')
        self.assertEqual(json.loads((self.root / 'aligned' / 'quality.json').read_text(encoding='utf-8'))['status'], 'pass')

    def test_repeated_output_protected(self):
        ipath, lpath = self.streams()
        output = self.root / 'aligned'
        align.align_capture(ipath, lpath, output, clock_id='qpc')
        old = (output / 'quality.json').read_bytes()
        with self.assertRaises(ValueError):
            align.align_capture(ipath, lpath, output, clock_id='qpc')
        self.assertEqual((output / 'quality.json').read_bytes(), old)

    def test_bad_inputs_write_failure_quality_and_header_only_associations(self):
        for index, bad in enumerate(('NaN', '1.0', '1e9', '', '-1', 'inf')):
            ipath, lpath = self.streams()
            data = imu([0, 10, 20])
            data[1]['t_host_ns'] = bad
            self.write('imu.csv', data, align.BASE + ('tlv_valid',) + align.AXES)
            output = self.root / f'bad{index}'
            quality = align.align_capture(ipath, lpath, output, clock_id='qpc')
            self.assertEqual(quality['status'], 'fail')
            self.assertTrue((output / 'quality.json').is_file())
            with (output / 'associations.csv').open(newline='', encoding='utf-8') as stream:
                self.assertEqual(list(csv.DictReader(stream)), [])

    def test_backwards_times_rejected_without_sorting(self):
        ipath, lpath = self.streams((0, 20, 10), (0, 15))
        quality = align.align_capture(ipath, lpath, self.root / 'backwards', clock_id='qpc')
        self.assertEqual(quality['status'], 'fail')
        self.assertIn('backwards', quality['failures'][0])

    def test_bad_headers_boolean_and_nonfinite_axes(self):
        ipath, _ = self.streams()
        content = ipath.read_text()
        ipath.write_text(content.replace('tlv_valid', 'seq'))
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            align.read_stream(ipath, 'imu')
        self.streams()
        data = imu([0, 10, 20])
        data[1]['tlv_valid'] = 'unknown'
        self.write('imu.csv', data, align.BASE + ('tlv_valid',) + align.AXES)
        with self.assertRaisesRegex(ValueError, 'boolean'):
            align.read_stream(ipath, 'imu')
        data[1]['tlv_valid'] = True
        data[1]['ax_m_s2'] = 'NaN'
        self.write('imu.csv', data, align.BASE + ('tlv_valid',) + align.AXES)
        self.assertFalse(align.read_stream(ipath, 'imu')[1]['valid_for_alignment'])

    def test_empty_streams_still_write_reports(self):
        ipath, lpath = self.streams((), ())
        quality = align.align_capture(ipath, lpath, self.root / 'empty', clock_id='qpc')
        self.assertEqual(quality['status'], 'fail')
        self.assertEqual(quality['imu']['samples'], 0)

    def test_cli_exit_codes(self):
        ipath, lpath = self.streams()
        args = ['--imu', str(ipath), '--lidar', str(lpath), '--output-dir', str(self.root / 'cli'), '--clock-id', 'qpc']
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(align.main(args), 0)
            self.assertEqual(align.main(args), 2)
            args[5] = str(self.root / 'fail-cli')
            self.assertEqual(align.main(args[:-2]), 1)


if __name__ == '__main__':
    unittest.main()

"""Transport regression fixtures; these do not establish sensor accuracy."""
import csv
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

import numpy as np

_LIVE_DIR = str(Path(__file__).resolve().parent)
if _LIVE_DIR not in sys.path:
    sys.path.insert(0, _LIVE_DIR)

import run_realtime
from sender import (
    apply_imu_calibration_sample,
    checksum,
    filter_lidar_points,
    parse_imu_chunk,
    reconstruct_device_timestamps,
    recover_lidar_tail,
    replay_events,
)


def frame(sequence):
    acceleration = bytes((0x10, 12)) + struct.pack('<iii', 1000000, -2000000, 9806650)
    gyroscope = bytes((0x20, 12)) + struct.pack('<iii', 0, 90000000, -90000000)
    body = struct.pack('<HB', sequence, len(acceleration + gyroscope)) + acceleration + gyroscope
    return b'YS' + body + checksum(body)


class LiveDecoderTests(unittest.TestCase):
    def test_device_only_tail_checks_clock_layout_sequence_and_imu_bounds(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('raw/lidar', 'pointclouds', 'ranges'):
                (root / name).mkdir(parents=True)
            def save(index, seq, ms):
                raw = bytearray(43430)
                raw[:8] = b'\x03\x00\x00\x00\x7e\xff\xaa\x55'
                raw[-4:] = b'\xff\x7e\x55\xaa'
                struct.pack_into('<HHH', raw, 14, seq, 160, 60)
                struct.pack_into('<Q', raw, -63, ms)
                (root / f'raw/lidar/{index:08d}.xbin').write_bytes(raw)
            save(0, 65535, 1000)
            save(1, 0, 1100)
            save(2, 1, 1200)
            for path in ('pointclouds/00000001.pcd', 'ranges/00000001.npz'):
                (root / path).touch()
            rows = [dict(frame_index=0, seq=65535, t_device_ns=1_000_000_000)]
            stamps = [5_000_000_000]
            fit = {'slope': 1.0001}
            self.assertEqual(recover_lidar_tail(root, rows, stamps, fit, 5_100_000_000), [])
            tail = recover_lidar_tail(root, rows, stamps, fit, 6_000_000_000)
            self.assertEqual(len(tail), 1)
            self.assertEqual(stamps[-1], 5_100_010_000)
            self.assertNotIn('t_host_ns', rows[-1])
            save(1, 1, 1100)
            with self.assertRaisesRegex(ValueError, 'differ from index'):
                recover_lidar_tail(root, rows, stamps, fit, 6_000_000_000)
            with self.assertRaisesRegex(ValueError, 'Discontinuous'):
                recover_lidar_tail(root, rows[:1], stamps[:1], fit, 6_000_000_000)

    def test_split_and_batched_frames_keep_chunk_receive_time(self):
        first, second = frame(60000), frame(1)
        buffer = bytearray()
        self.assertEqual(parse_imu_chunk(buffer, b'noiseY', 10), [])
        self.assertEqual(parse_imu_chunk(buffer, first[1:10], 20), [])
        rows = parse_imu_chunk(buffer, first[10:] + second, 30000000000000)
        self.assertEqual([(seq, stamp) for seq, stamp, _ in rows],
                         [(60000, 30000000000000), (1, 30000000000000)])
        values = struct.unpack('<6d', rows[0][2])
        self.assertEqual(values[:3], (1., -2., 9.80665))
        self.assertAlmostEqual(values[4], 1.5707963267948966)
        self.assertEqual(buffer, b'')

    def test_corrupt_frame_resynchronizes_without_sending_bad_values(self):
        damaged = bytearray(frame(8))
        damaged[-1] ^= 1
        rows = parse_imu_chunk(bytearray(), damaged + frame(9), 42)
        self.assertEqual([row[0] for row in rows], [9])

    def test_missing_six_axis_fields_stops_instead_of_reusing_previous_values(self):
        body = struct.pack('<HB', 1, 0)
        with self.assertRaisesRegex(ValueError, 'six-axis'):
            parse_imu_chunk(bytearray(), b'YS' + body + checksum(body), 42)

    def test_replay_events_applies_car_z_negation_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'imu').mkdir()
            (root / 'pointclouds').mkdir()
            (root / 'ranges').mkdir()
            with (root / 'imu/decoded.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 'tlv_valid', 'ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s'])
                writer.writerow([1, 1000, 'True', 0.0, 0.0, 9.8, 0.0, 0.0, 0.0])
            raw_pts = np.array([[1.2, -0.4, -0.8, 50.0]], dtype='<f4')
            header = (
                "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
                "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n"
            ).encode('ascii')
            (root / 'pointclouds/00000000.pcd').write_bytes(header + raw_pts.tobytes())
            np.savez(root / 'ranges/00000000.npz', valid_range=np.array([[True]]))
            with (root / 'lidar_index.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 'pointcloud_path', 'range_path'])
                writer.writerow([7, 2000, 'pointclouds/00000000.pcd', 'ranges/00000000.npz'])

            events = list(replay_events(root))
            self.assertEqual(len(events), 2)
            kind, seq, stamp, payload, _ = events[1]
            self.assertEqual((kind, seq, stamp), (2, 7, 2000))
            pts = np.frombuffer(payload, dtype='<f4').reshape(-1, 4)
            np.testing.assert_allclose(pts, [[1.2, -0.4, 0.8, 50.0]])

    def test_reconstruct_device_timestamps_removes_batching_and_jitter(self):
        ref_host_ns = 1_000_000_000_000
        rows = []
        # 240 samples at 5 ms device interval with occasional 30 ms host stalls / duplicates.
        for idx in range(240):
            dev_ns = 500_000_000 + idx * 5_000_000
            clean_host = ref_host_ns + 10_000_000 + idx * 5_000_100  # +20 ppm drift
            stall_ns = 30_000_000 if (idx % 17 in (5, 6, 7)) else 0
            rows.append({'t_device_ns': str(dev_ns), 't_host_ns': str(clean_host + stall_ns)})
        rebuilt, info = reconstruct_device_timestamps(rows, ref_host_ns)
        self.assertEqual(len(rebuilt), 240)
        diffs_ms = np.diff(rebuilt) / 1e6
        self.assertAlmostEqual(float(diffs_ms.min()), 5.0001, places=3)
        self.assertAlmostEqual(float(diffs_ms.max()), 5.0001, places=3)
        self.assertAlmostEqual(info['clock_drift_ppm'], 20.0, delta=0.5)
        self.assertLess(info['env_fit_max_err_ms'], 0.05)

    def test_replay_events_device_rebuilt_applies_imu_offset_once_and_custom_imu_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'pointclouds').mkdir()
            (root / 'ranges').mkdir()
            ext_imu = root / 'external_imu.csv'
            with ext_imu.open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 't_device_ns', 'tlv_valid',
                                 'ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s'])
                for idx in range(120):
                    dev = 10_000_000 + idx * 5_000_000
                    host = 2_000_000_000 + idx * 5_000_000 + (25_000_000 if idx % 10 == 5 else 0)
                    writer.writerow([idx + 1, host, dev, 'True', 0.0, 0.0, 9.8, 0.0, 0.0, 0.0])
            raw_pts = np.array([[1.2, -0.4, -0.8, 50.0]], dtype='<f4')
            header = (
                "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
                "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n"
            ).encode('ascii')
            for idx in range(4):
                (root / f'pointclouds/{idx:08d}.pcd').write_bytes(header + raw_pts.tobytes())
                np.savez(root / f'ranges/{idx:08d}.npz', valid_range=np.array([[True]]))
            with (root / 'lidar_index.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 't_device_ns', 'pointcloud_path', 'range_path'])
                for idx in range(4):
                    dev = 90_000_000 + idx * 100_000_000
                    host = 2_000_000_000 + idx * 100_000_000
                    writer.writerow([idx + 1, host, dev, f'pointclouds/{idx:08d}.pcd', f'ranges/{idx:08d}.npz'])

            meta = {}
            events = list(replay_events(root, timestamp_mode='device_rebuilt',
                                        imu_time_offset_ms=95.0, imu_csv=ext_imu, metadata=meta))
            imu_stamps = [stamp for kind, _, stamp, _, _ in events if kind == 1]
            lidar_stamps = [stamp for kind, _, stamp, _, _ in events if kind == 2]
            self.assertEqual(len(imu_stamps), 120)
            self.assertEqual(len(lidar_stamps), 4)
            self.assertAlmostEqual((imu_stamps[0] - lidar_stamps[0]) / 1e6, 95.0, delta=0.5)
            self.assertEqual(meta['timestamp_mode'], 'device_rebuilt')
            self.assertEqual(meta['imu_time_offset_ms'], 95.0)
            self.assertIsNotNone(meta['clock_reconstruction'])

    def test_reconstruct_device_timestamps_rejects_missing_device_time(self):
        rows = [{'t_host_ns': '1000', 't_device_ns': ''}, {'t_host_ns': '2000', 't_device_ns': '200'}]
        with self.assertRaisesRegex(ValueError, 't_device_ns'):
            reconstruct_device_timestamps(rows, 1000)

    def test_filter_lidar_points_min_intensity_and_empty_fallback(self):
        raw_pts = np.array([
            [1.0, 0.0, -0.5, 2.0],    # valid geometry, low intensity
            [2.0, 0.5, -1.0, 5.0],    # exact threshold boundary
            [3.0, -0.5, -1.5, 25.0],  # above threshold
            [0.05, 0.0, 0.0, 99.0],   # too close (<= 0.15 m)
            [4.0, 0.0, -0.2, 80.0],   # invalid range mask
        ], dtype='<f4')
        valid_mask = np.array([True, True, True, True, False])

        # Default min_intensity=0.0 preserves all geometrically valid points unchanged.
        default_pts, fallback = filter_lidar_points(raw_pts, valid_mask, min_intensity=0.0)
        self.assertFalse(fallback)
        np.testing.assert_allclose(default_pts, [
            [1.0, 0.0, 0.5, 2.0],
            [2.0, 0.5, 1.0, 5.0],
            [3.0, -0.5, 1.5, 25.0],
        ])

        # Positive min_intensity filters points[:, 3] >= min_intensity.
        gated_pts, fallback = filter_lidar_points(raw_pts, valid_mask, min_intensity=5.0)
        self.assertFalse(fallback)
        np.testing.assert_allclose(gated_pts, [
            [2.0, 0.5, 1.0, 5.0],
            [3.0, -0.5, 1.5, 25.0],
        ])

        # Empty-cloud protection: if intensity gating would drop all valid points, fall back to base_valid.
        fallback_pts, fallback = filter_lidar_points(raw_pts, valid_mask, min_intensity=500.0)
        self.assertTrue(fallback)
        np.testing.assert_allclose(fallback_pts, default_pts)

        # If no geometrically valid points exist at all, raise ValueError.
        with self.assertRaisesRegex(ValueError, 'no valid points'):
            filter_lidar_points(raw_pts, np.zeros(len(raw_pts), dtype=bool), min_intensity=5.0)

        # Negative or non-finite min_intensity is rejected.
        for bad in (-1.0, float('nan'), float('inf')):
            with self.assertRaisesRegex(ValueError, 'min_intensity'):
                filter_lidar_points(raw_pts, valid_mask, min_intensity=bad)

    def test_replay_events_min_intensity_filtering_metadata_and_fallback(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'imu').mkdir()
            (root / 'pointclouds').mkdir()
            (root / 'ranges').mkdir()
            with (root / 'imu/decoded.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 'tlv_valid', 'ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s'])
                writer.writerow([1, 1000, 'True', 0.0, 0.0, 9.8, 0.0, 0.0, 0.0])

            header = (
                "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
                "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA binary\n"
            ).encode('ascii')
            frame0 = np.array([
                [1.0, 0.0, -0.5, 2.5],
                [2.0, 0.2, -0.8, 5.0],
                [3.0, -0.2, -1.0, 42.0],
            ], dtype='<f4')
            frame1 = np.array([
                [1.5, 0.1, -0.4, 1.0],
                [2.5, -0.1, -0.6, 3.0],
                [3.5, 0.0, -0.9, 4.9],
            ], dtype='<f4')
            for idx, pts in enumerate((frame0, frame1)):
                (root / f'pointclouds/{idx:08d}.pcd').write_bytes(header + pts.tobytes())
                np.savez(root / f'ranges/{idx:08d}.npz', valid_range=np.array([[True, True, True]]))
            with (root / 'lidar_index.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 'pointcloud_path', 'range_path'])
                writer.writerow([10, 2000, 'pointclouds/00000000.pcd', 'ranges/00000000.npz'])
                writer.writerow([11, 3000, 'pointclouds/00000001.pcd', 'ranges/00000001.npz'])

            meta = {}
            events = list(replay_events(root, metadata=meta, min_intensity=5.0))
            lidar_events = [ev for ev in events if ev[0] == 2]
            self.assertEqual(len(lidar_events), 2)

            pts0 = np.frombuffer(lidar_events[0][3], dtype='<f4').reshape(-1, 4)
            np.testing.assert_allclose(pts0, [
                [2.0, 0.2, 0.8, 5.0],
                [3.0, -0.2, 1.0, 42.0],
            ])
            # Frame 1 has all points below 5.0 -> empty-cloud protection falls back to all 3 valid points.
            pts1 = np.frombuffer(lidar_events[1][3], dtype='<f4').reshape(-1, 4)
            np.testing.assert_allclose(pts1, [
                [1.5, 0.1, 0.4, 1.0],
                [2.5, -0.1, 0.6, 3.0],
                [3.5, 0.0, 0.9, 4.9],
            ])
            self.assertEqual(meta['min_intensity'], 5.0)
            self.assertEqual(meta['intensity_filter_fallback_frames'], 1)

    def test_run_realtime_parser_and_session_record_min_intensity(self):
        parser = run_realtime.build_parser()
        default_args = parser.parse_args(['bridge-replay'])
        self.assertEqual(default_args.min_intensity, 0.0)
        args = parser.parse_args(['bridge-replay', '--min-intensity', '5.0'])
        self.assertEqual(args.min_intensity, 5.0)
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / 'session_out'
            run_realtime.prepare(out_dir, args)
            session = json.loads((out_dir / 'session.json').read_text(encoding='utf-8'))
            self.assertEqual(session['min_intensity'], 5.0)

    def _write_valid_imu_calibration(self, path):
        payload = {
            'schema_version': 1,
            'calibration': 'imu-six-face',
            'status': 'offline_fit_passed',
            'axis_order': ['x', 'y', 'z'],
            'accelerometer': {
                'bias_m_s2': [-0.02, 0.03, 0.018],
                'scale': [0.999, 0.998, 0.997],
                'preserves_gravity': True,
            },
            'gyroscope': {
                'bias_rad_s': [0.001, -0.002, -0.0005],
            },
        }
        path.write_text(json.dumps(payload, indent=2), encoding='utf-8')
        return payload

    def test_parse_imu_chunk_applies_six_face_calibration_and_keeps_none_default(self):
        raw_chunk = frame(42)
        default_rows = parse_imu_chunk(bytearray(), raw_chunk, 123456)
        raw_values = struct.unpack('<6d', default_rows[0][2])
        self.assertEqual(raw_values[:3], (1.0, -2.0, 9.80665))

        cal = {
            'accelerometer_bias_m_s2': [-0.02, 0.03, 0.018],
            'accelerometer_scale': [0.999, 0.998, 0.997],
            'gyroscope_bias_rad_s': [0.001, -0.002, -0.0005],
        }
        cal_rows = parse_imu_chunk(bytearray(), raw_chunk, 123456, imu_calibration=cal)
        cal_values = struct.unpack('<6d', cal_rows[0][2])
        expected = (
            (1.0 - (-0.02)) / 0.999,
            (-2.0 - 0.03) / 0.998,
            (9.80665 - 0.018) / 0.997,
            raw_values[3] - 0.001,
            raw_values[4] - (-0.002),
            raw_values[5] - (-0.0005),
        )
        np.testing.assert_allclose(cal_values, expected, rtol=1e-12, atol=1e-12)
        # Gravity is preserved (~9.8 m/s^2 on Z).
        self.assertGreater(cal_values[2], 9.5)
        # None default leaves sample unchanged.
        self.assertEqual(apply_imu_calibration_sample(raw_values, None), raw_values)

    def test_replay_events_applies_imu_calibration_and_keeps_none_default(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'imu').mkdir()
            (root / 'pointclouds').mkdir()
            (root / 'ranges').mkdir()
            with (root / 'imu/decoded.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 'tlv_valid', 'ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s'])
                writer.writerow([1, 1000, 'True', 0.1, -0.2, 9.81, 0.01, -0.02, 0.03])
            raw_pts = np.array([[1.2, -0.4, -0.8, 50.0]], dtype='<f4')
            header = (
                "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
                "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n"
            ).encode('ascii')
            (root / 'pointclouds/00000000.pcd').write_bytes(header + raw_pts.tobytes())
            np.savez(root / 'ranges/00000000.npz', valid_range=np.array([[True]]))
            with (root / 'lidar_index.csv').open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(['seq', 't_host_ns', 'pointcloud_path', 'range_path'])
                writer.writerow([7, 2000, 'pointclouds/00000000.pcd', 'ranges/00000000.npz'])

            # Default None leaves values unchanged and records None in metadata.
            meta_none = {}
            events_none = list(replay_events(root, metadata=meta_none))
            vals_none = struct.unpack('<6d', events_none[0][3])
            np.testing.assert_allclose(vals_none, [0.1, -0.2, 9.81, 0.01, -0.02, 0.03], rtol=1e-12, atol=1e-12)
            self.assertIsNone(meta_none['imu_calibration'])
            self.assertIsNone(meta_none['imu_calibration_sha256'])
            self.assertIsNone(meta_none['imu_calibration_parameters'])

            # Valid six-face JSON applies (a - b) / s and g - bg and records path/sha256/params.
            cal_path = root / 'imu_six_face_fit.json'
            self._write_valid_imu_calibration(cal_path)
            meta_cal = {}
            events_cal = list(replay_events(root, metadata=meta_cal, imu_calibration=cal_path))
            vals_cal = struct.unpack('<6d', events_cal[0][3])
            expected = [
                (0.1 - (-0.02)) / 0.999,
                (-0.2 - 0.03) / 0.998,
                (9.81 - 0.018) / 0.997,
                0.01 - 0.001,
                -0.02 - (-0.002),
                0.03 - (-0.0005),
            ]
            np.testing.assert_allclose(vals_cal, expected, rtol=1e-12, atol=1e-12)
            self.assertEqual(meta_cal['imu_calibration'], str(cal_path.resolve()))
            self.assertEqual(len(meta_cal['imu_calibration_sha256']), 64)
            self.assertEqual(meta_cal['imu_calibration_parameters']['accelerometer_scale'], [0.999, 0.998, 0.997])

    def test_replay_events_rejects_invalid_imu_calibration_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'imu').mkdir()
            (root / 'imu/decoded.csv').write_text('seq,t_host_ns,tlv_valid,ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s\n', encoding='utf-8')
            (root / 'lidar_index.csv').write_text('seq,t_host_ns,pointcloud_path,range_path\n', encoding='utf-8')

            bad_schema = root / 'bad_schema.json'
            bad_schema.write_text(json.dumps({'schema_version': 99, 'calibration': 'imu-six-face'}), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'schema_version'):
                list(replay_events(root, imu_calibration=bad_schema))

            bad_gravity = root / 'bad_gravity.json'
            bad_gravity.write_text(json.dumps({
                'schema_version': 1, 'calibration': 'imu-six-face', 'status': 'offline_fit_passed',
                'axis_order': ['x', 'y', 'z'],
                'accelerometer': {'bias_m_s2': [0, 0, 0], 'scale': [1, 1, 1], 'preserves_gravity': False},
                'gyroscope': {'bias_rad_s': [0, 0, 0]},
            }), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'gravity'):
                list(replay_events(root, imu_calibration=bad_gravity))

            bad_scale = root / 'bad_scale.json'
            bad_scale.write_text(json.dumps({
                'schema_version': 1, 'calibration': 'imu-six-face', 'status': 'offline_fit_passed',
                'axis_order': ['x', 'y', 'z'],
                'accelerometer': {'bias_m_s2': [0, 0, 0], 'scale': [1, -1, 1], 'preserves_gravity': True},
                'gyroscope': {'bias_rad_s': [0, 0, 0]},
            }), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'positive'):
                list(replay_events(root, imu_calibration=bad_scale))

    def test_run_realtime_parser_and_session_record_imu_calibration(self):
        parser = run_realtime.build_parser()
        default_args = parser.parse_args(['bridge-replay'])
        self.assertIsNone(default_args.imu_calibration)
        with tempfile.TemporaryDirectory() as tmp:
            cal_path = Path(tmp) / 'imu_six_face_fit.json'
            self._write_valid_imu_calibration(cal_path)
            args = parser.parse_args(['bridge-replay', '--imu-calibration', str(cal_path)])
            self.assertEqual(args.imu_calibration, cal_path)
            out_dir = Path(tmp) / 'session_out'
            run_realtime.prepare(out_dir, args)
            session = json.loads((out_dir / 'session.json').read_text(encoding='utf-8'))
            self.assertEqual(session['imu_calibration'], str(cal_path.resolve()))

            missing_args = parser.parse_args(['bridge-replay', '--imu-calibration', str(Path(tmp) / 'missing.json')])
            with self.assertRaises(FileNotFoundError):
                run_realtime.prepare(Path(tmp) / 'session_missing', missing_args)


if __name__ == '__main__':
    unittest.main()

"""Regression checks for repository-local result and live raw-data paths."""
import json
from pathlib import Path
import tempfile
import unittest
from urllib.request import urlopen

import run_realtime


class RunRealtimePathTests(unittest.TestCase):
    def test_serve_uses_current_viewer_without_replacing_archived_assets(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            (output / 'index.html').write_text('archived page', encoding='utf-8')
            (output / 'status.json').write_text('{"state":"complete"}', encoding='utf-8')
            server = run_realtime.serve(output)
            try:
                url = (output / 'viewer_url.txt').read_text(encoding='utf-8')
                def read(name):
                    with urlopen(url + name, timeout=3) as response:
                        return response.read()
                self.assertEqual(read(''), read('index.html?test=1'))
                self.assertIn('室内定位与轨迹重构', read('').decode('utf-8'))
                self.assertNotIn(b'glim', read('').lower())
                for name, asset in run_realtime.ASSETS.items():
                    self.assertEqual(read(name), asset.read_bytes())
                self.assertEqual(json.loads(read('status.json'))['state'], 'complete')
                self.assertEqual((output / 'index.html').read_text(encoding='utf-8'), 'archived page')
                self.assertFalse((output / 'viewer.css').exists())
            finally:
                server.shutdown()
                server.server_close()

    def test_defaults_live_inside_repository(self):
        self.assertEqual(run_realtime.DEFAULT_RESULTS_DIR, run_realtime.PROJECT / 'results')
        self.assertEqual(run_realtime.DEFAULT_RAW_DATA_ROOT, run_realtime.PROJECT / 'data')
        self.assertEqual(run_realtime.DEFAULT_CONFIG, run_realtime.PROJECT / 'config/glim_cpu')
        sensors = json.loads((run_realtime.DEFAULT_CONFIG / 'config_sensors.json').read_text(encoding='utf-8'))['sensors']
        archive_path = run_realtime.PROJECT / 'config/calibration/r_lidar_imu_20261206.json'
        archive = json.loads(archive_path.read_text(encoding='utf-8'))
        self.assertEqual(sensors['T_lidar_imu'], archive['T_lidar_imu'])
        self.assertEqual(sensors['imu_acc_noise'], 0.005)
        self.assertEqual(sensors['imu_gyro_noise'], 0.001)
        self.assertEqual(sensors['imu_bias_noise_acc'], 0.0001)
        self.assertEqual(sensors['imu_bias_noise_gyro'], 5e-06)
        ros = json.loads((run_realtime.DEFAULT_CONFIG / 'config_ros.json').read_text(encoding='utf-8'))
        self.assertEqual(ros['glim_ros']['imu_time_offset'], 0.0)
        self.assertEqual(
            run_realtime.default_output_dir('live', '20261128_200000'),
            run_realtime.PROJECT / 'results/live_20261128_200000_live',
        )
        self.assertEqual(
            run_realtime.default_raw_data_dir('20261128_200000'),
            run_realtime.PROJECT / 'data/20261128_200000_live',
        )

    def test_prepare_records_raw_data_dir_and_rejects_existing_dir(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            config_dir = root / 'config_cpu'
            config_dir.mkdir()
            (config_dir / 'config.json').write_text('{}', encoding='utf-8')
            (config_dir / 'config_ros.json').write_text(json.dumps({'glim_ros': {}}), encoding='utf-8')
            custom_extrinsic = [0.05, 0.0, 0.1, 0.0, 0.0, 0.0, 1.0]
            (config_dir / 'config_sensors.json').write_text(
                json.dumps({'sensors': {'T_lidar_imu': custom_extrinsic}}), encoding='utf-8',
            )
            output = root / 'results/live_20261128_200000_live'
            raw_dir = root / 'data/20261128_200000_live'
            args = run_realtime.build_parser().parse_args([
                'live', '--config', str(config_dir), '--output', str(output), '--raw-data-dir', str(raw_dir),
            ])
            run_realtime.prepare(output, args, raw_data_dir=raw_dir)
            for name, asset in run_realtime.ASSETS.items():
                self.assertEqual((output / name).read_bytes(), asset.read_bytes())
            session = json.loads((output / 'session.json').read_text(encoding='utf-8'))
            self.assertEqual(session['raw_data_dir'], str(raw_dir))
            self.assertEqual(session['source_mode'], 'live')
            self.assertEqual(session['calibration_status'], 'extrinsic_from_glim_sensor_config')
            self.assertEqual(session['T_lidar_imu'], custom_extrinsic)

            raw_dir.mkdir(parents=True)
            with self.assertRaises(FileExistsError):
                run_realtime.prepare(root / 'results/another', args, raw_data_dir=raw_dir)


if __name__ == '__main__':
    unittest.main()

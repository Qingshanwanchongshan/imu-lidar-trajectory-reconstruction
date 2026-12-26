"""Correction fixtures are synthetic and are not hardware calibration evidence."""

import contextlib
import copy
import csv
import importlib.util
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest import mock


SPEC = importlib.util.spec_from_file_location('apply_imu_calibration',
    Path(__file__).resolve().parents[1] / 'apply_imu_calibration.py')
apply = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(apply)


class ApplyCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.input = self.root / 'decoded.csv'
        self.fit = self.root / 'fit.json'
        self.output = self.root / 'corrected.csv'
        self.report = self.root / 'report.json'
        self.parameters = {
            'schema_version': 1, 'calibration': 'imu-six-face', 'status': 'offline_fit_passed',
            'axis_order': ['x', 'y', 'z'],
            'accelerometer': {'bias_m_s2': [0.12, -0.04, 0.2], 'scale': [1.02, .98, 1.04], 'preserves_gravity': True},
            'gyroscope': {'bias_rad_s': [.01, -.02, .03]},
        }
        self.headers = ['seq', 't_host_ns', 'qw', 'empty_optional', 'ax_m_s2', 'ay_m_s2', 'az_m_s2',
                        'gx_rad_s', 'gy_rad_s', 'gz_rad_s', 'gx_deg_s']
        self.rows = [
            {'seq': '00017', 't_host_ns': '9007199254740993123', 'qw': '0.999999000', 'empty_optional': '',
             'ax_m_s2': '0.1200', 'ay_m_s2': '-0.040', 'az_m_s2': repr(9.80665 * 1.04 + .2),
             'gx_rad_s': '.01', 'gy_rad_s': '-.02', 'gz_rad_s': '.03', 'gx_deg_s': '123.456'},
            {'seq': '00018', 't_host_ns': '9007199254740993123', 'qw': '0.999999000', 'empty_optional': '',
             'ax_m_s2': repr(2 * 1.02 + .12), 'ay_m_s2': repr(-3 * .98 - .04), 'az_m_s2': repr(4 * 1.04 + .2),
             'gx_rad_s': '.11', 'gy_rad_s': '-.22', 'gz_rad_s': '.33', 'gx_deg_s': '789.012'},
        ]
        self.write_fit()
        self.write_csv()

    def write_fit(self, value=None):
        self.fit.write_text(json.dumps(value or self.parameters), encoding='utf-8')

    def write_csv(self, rows=None, headers=None):
        with self.input.open('w', encoding='utf-8-sig', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=headers or self.headers)
            writer.writeheader()
            writer.writerows(self.rows if rows is None else rows)

    def run_apply(self, force=False):
        return apply.apply_calibration(self.input, self.fit, self.output, self.report, force)

    def read_output(self):
        with self.output.open(encoding='utf-8', newline='') as stream:
            return list(csv.DictReader(stream))

    def assert_no_outputs(self):
        self.assertFalse(self.output.exists())
        self.assertFalse(self.report.exists())
        self.assertFalse(list(self.root.glob('.imu_*')))

    def test_known_bias_and_scale_preserve_gravity_and_raw_strings(self):
        original_input, original_fit = self.input.read_bytes(), self.fit.read_bytes()
        result = self.run_apply()
        rows = self.read_output()
        self.assertEqual(self.input.read_bytes(), original_input)
        self.assertEqual(self.fit.read_bytes(), original_fit)
        for original, corrected in zip(self.rows, rows):
            for key, value in original.items():
                self.assertEqual(corrected[key], value)
        acceleration = [float(rows[0][key]) for key in apply.CORRECTED_ACCEL_COLUMNS]
        self.assertAlmostEqual(math.hypot(*acceleration), 9.80665)
        for actual, expected in zip((float(rows[1][key]) for key in apply.CORRECTED_ACCEL_COLUMNS), (2, -3, 4)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip((float(rows[1][key]) for key in apply.CORRECTED_GYRO_COLUMNS), (.1, -.2, .3)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(result['rows'], 2)
        self.assertTrue(result['accelerometer_gravity_preserved'])
        self.assertFalse(result['gyroscope_scale_corrected'])
        self.assertFalse(result['euler_and_quaternion_recomputed'])

    def test_missing_radians_not_replaced_by_degree_columns(self):
        headers = [key for key in self.headers if key != 'gx_rad_s']
        self.write_csv([{key: value for key, value in row.items() if key in headers} for row in self.rows], headers)
        with self.assertRaisesRegex(apply.CalibrationApplyError, 'gx_rad_s'):
            self.run_apply()
        self.assert_no_outputs()

    def test_required_values_nonfinite_blank_and_nonnumeric_rejected(self):
        for value in ('nan', 'inf', '-inf', '', ' ', 'junk'):
            rows = copy.deepcopy(self.rows)
            rows[1]['gy_rad_s'] = value
            self.write_csv(rows)
            with self.subTest(value=value), self.assertRaises(apply.CalibrationApplyError):
                self.run_apply()
            self.assert_no_outputs()

    def test_duplicate_headers_and_corrected_column_collision_rejected(self):
        self.input.write_text('ax_m_s2,ax_m_s2\n1,2\n', encoding='utf-8')
        with self.assertRaisesRegex(apply.CalibrationApplyError, 'duplicate'):
            self.run_apply()
        self.assert_no_outputs()
        headers = self.headers + ['gx_corrected_rad_s']
        self.write_csv([dict(row, gx_corrected_rad_s='0') for row in self.rows], headers)
        with self.assertRaisesRegex(apply.CalibrationApplyError, 'second correction'):
            self.run_apply()
        self.assert_no_outputs()

    def test_empty_and_malformed_rows_rejected(self):
        self.write_csv([])
        with self.assertRaisesRegex(apply.CalibrationApplyError, 'no data'):
            self.run_apply()
        self.assert_no_outputs()
        self.write_csv()
        with self.input.open('a', encoding='utf-8') as stream:
            stream.write('short,row\n')
        with self.assertRaisesRegex(apply.CalibrationApplyError, 'field count'):
            self.run_apply()
        self.assert_no_outputs()

    def test_bad_json_and_duplicate_json_key_rejected(self):
        for contents in ('{broken', '{"x": 1, "x": 2}', '[]'):
            self.fit.write_text(contents, encoding='utf-8')
            with self.subTest(contents=contents), self.assertRaises(ValueError):
                self.run_apply()
            self.assert_no_outputs()

    def test_schema_shape_scale_axis_and_gravity_guards(self):
        changes = [
            ('schema_version', 2), ('schema_version', True), ('calibration', 'lidar-range'),
            ('status', 'not_fitted'), ('axis_order', ['y', 'x', 'z']),
            ('accelerometer', {'bias_m_s2': [0, 0, 0], 'scale': [1, 1, 1]}),
        ]
        for key, value in changes:
            fit = copy.deepcopy(self.parameters)
            fit[key] = value
            self.write_fit(fit)
            with self.subTest(key=key, value=value), self.assertRaises(apply.CalibrationApplyError):
                self.run_apply()
            self.assert_no_outputs()
        for group, key, value in (
            ('accelerometer', 'bias_m_s2', [0, 0]),
            ('accelerometer', 'bias_m_s2', ['0', 0, 0]),
            ('accelerometer', 'scale', [1, 0, 1]),
            ('accelerometer', 'scale', [1, -1, 1]),
            ('gyroscope', 'bias_rad_s', [0, False, 0]),
            ('gyroscope', 'bias_rad_s', [0, float('nan'), 0]),
            ('gyroscope', 'scale', [1, 1, 1]),
        ):
            fit = copy.deepcopy(self.parameters)
            fit[group][key] = value
            self.write_fit(fit)
            with self.subTest(group=group, key=key, value=value), self.assertRaises(apply.CalibrationApplyError):
                self.run_apply()
            self.assert_no_outputs()

    def test_output_and_report_protected_without_force(self):
        for target in (self.output, self.report):
            target.write_text('existing data', encoding='utf-8')
            with self.assertRaisesRegex(apply.CalibrationApplyError, 'already exists'):
                self.run_apply()
            self.assertEqual(target.read_text(encoding='utf-8'), 'existing data')
            target.unlink()
        self.run_apply()
        self.run_apply(force=True)
        self.assertEqual(len(self.read_output()), 2)

    def test_input_calibration_and_output_path_aliases_protected_even_force(self):
        original_input, original_fit = self.input.read_bytes(), self.fit.read_bytes()
        for output, report in ((self.input, self.report), (self.fit, self.report),
                               (self.output, self.input), (self.output, self.fit), (self.output, self.output)):
            with self.subTest(output=output, report=report), self.assertRaises(apply.CalibrationApplyError):
                apply.apply_calibration(self.input, self.fit, output, report, force=True)
        self.assertEqual(self.input.read_bytes(), original_input)
        self.assertEqual(self.fit.read_bytes(), original_fit)
        self.assert_no_outputs()

    def test_validation_error_does_not_replace_existing_files_with_force(self):
        self.output.write_text('before csv', encoding='utf-8')
        self.report.write_text('before report', encoding='utf-8')
        rows = copy.deepcopy(self.rows)
        rows[1]['az_m_s2'] = 'NaN'
        self.write_csv(rows)
        with self.assertRaises(apply.CalibrationApplyError):
            self.run_apply(force=True)
        self.assertEqual(self.output.read_text(encoding='utf-8'), 'before csv')
        self.assertEqual(self.report.read_text(encoding='utf-8'), 'before report')

    def test_second_publish_failure_rolls_back_both_existing_outputs(self):
        self.output.write_text('old csv', encoding='utf-8')
        self.report.write_text('old report', encoding='utf-8')
        original_replace = apply.os.replace
        failed = False
        def replace(source, destination):
            nonlocal failed
            if not failed and Path(destination) == self.report and Path(source).name.startswith('.imu_correct_'):
                failed = True
                raise OSError('simulated report publish failure')
            return original_replace(source, destination)
        with mock.patch.object(apply.os, 'replace', side_effect=replace):
            with self.assertRaisesRegex(OSError, 'simulated'):
                self.run_apply(force=True)
        self.assertEqual(self.output.read_text(encoding='utf-8'), 'old csv')
        self.assertEqual(self.report.read_text(encoding='utf-8'), 'old report')
        self.assertFalse(list(self.root.glob('.imu_*')))

    def test_cli_status_and_json_report(self):
        args = ['--input', str(self.input), '--calibration', str(self.fit),
                '--output', str(self.output), '--report', str(self.report)]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(apply.main(args), 0)
            report = json.loads(self.report.read_text(encoding='utf-8'))
            self.assertEqual(report['status'], 'applied')
            self.assertEqual(apply.main(args), 2)


if __name__ == '__main__':
    unittest.main()

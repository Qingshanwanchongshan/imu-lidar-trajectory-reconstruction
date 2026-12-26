"""Meaningful calibration checks use synthetic fixtures, not hardware evidence."""

import contextlib
import csv
import importlib.util
import io
import json
import math
from pathlib import Path
import tempfile
import unittest


SPEC = importlib.util.spec_from_file_location("calibrate", Path(__file__).resolve().parents[1] / "calibrate.py")
calibrate = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(calibrate)


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def write_csv(self, filename, columns, rows):
        path = self.root / filename
        with path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            writer.writerows(rows)
        return path

    def imu_rows(self, bias=(0.12, -0.07, 0.20), scale=(1.02, 0.97, 1.04), gyro=(0.01, -0.02, 0.03)):
        rows = []
        for face in calibrate.FACES:
            expected = [0.0, 0.0, 0.0]
            expected["xyz".index(face[1])] = calibrate.GRAVITY * (1 if face[0] == "+" else -1)
            for sample in range(21):
                row = {"face": face, "t_s": sample / 10}
                row.update({key: expected[i] * scale[i] + bias[i]
                            for i, key in enumerate(("ax_m_s2", "ay_m_s2", "az_m_s2"))})
                row.update({key: gyro[i] for i, key in enumerate(("gx_rad_s", "gy_rad_s", "gz_rad_s"))})
                rows.append(row)
        return rows

    def write_imu(self, rows):
        return self.write_csv("imu.csv", calibrate.IMU_COLUMNS, rows)

    def write_lidar(self, pairs):
        return self.write_csv("lidar.csv", ("target_m", "measured_m"),
                              [{"target_m": a, "measured_m": b} for a, b in pairs])

    def test_imu_recovers_bias_scale_gyro_and_preserves_gravity(self):
        result = calibrate.calibrate_imu(self.write_imu(self.imu_rows()))
        for actual, expected in zip(result["accelerometer"]["bias_m_s2"], (0.12, -0.07, 0.20)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(result["accelerometer"]["scale"], (1.02, 0.97, 1.04)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(result["gyroscope"]["bias_rad_s"], (0.01, -0.02, 0.03)):
            self.assertAlmostEqual(actual, expected)
        self.assertTrue(result["accelerometer"]["preserves_gravity"])
        for face in calibrate.FACES:
            vec = result["faces"][face]["corrected_accel_mean_m_s2"]
            self.assertAlmostEqual(sum(value * value for value in vec) ** .5, calibrate.GRAVITY)

    def test_imu_missing_face_rejected(self):
        with self.assertRaisesRegex(calibrate.CalibrationError, "Missing IMU faces"):
            calibrate.calibrate_imu(self.write_imu([row for row in self.imu_rows() if row["face"] != "-z"]))

    def test_imu_wrong_pose_cross_axis_rejected(self):
        rows = self.imu_rows()
        for row in rows:
            if row["face"] == "+y":
                row["ax_m_s2"] += 4.0
        with self.assertRaisesRegex(calibrate.CalibrationError, "gravity direction"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_imu_swapped_axis_signs_rejected(self):
        rows = self.imu_rows()
        for row in rows:
            if row["face"] in ("+x", "-x"):
                row["face"] = "-x" if row["face"] == "+x" else "+x"
        with self.assertRaisesRegex(calibrate.CalibrationError, "invalid scale"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_imu_acceleration_fluctuation_rejected(self):
        rows = self.imu_rows()
        rows[3]["ax_m_s2"] += 3
        with self.assertRaisesRegex(calibrate.CalibrationError, "acceleration.*stationary"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_imu_gyro_fluctuation_rejected(self):
        rows = self.imu_rows()
        rows[3]["gx_rad_s"] += .1
        with self.assertRaisesRegex(calibrate.CalibrationError, "angular rate.*stationary"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_imu_different_constant_gyro_across_faces_rejected(self):
        rows = self.imu_rows()
        for row in rows:
            if row["face"] == "+x":
                row["gx_rad_s"] += .1
        with self.assertRaisesRegex(calibrate.CalibrationError, "Gyro means differ"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_imu_duplicate_timestamps_rejected(self):
        rows = self.imu_rows()
        rows[1]["t_s"] = rows[0]["t_s"]
        with self.assertRaisesRegex(calibrate.CalibrationError, "strictly increase"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_batched_timestamps_preserve_samples_and_gravity(self):
        rows = self.imu_rows()
        for index, row in enumerate(rows):
            row["t_s"] = ((index % 21) // 2) / 10
            if index % 21 == 0:
                row["gx_rad_s"] += .001
        result = calibrate.calibrate_imu(self.write_imu(rows), allow_batched_timestamps=True)
        self.assertEqual(result["timestamp_mode"], "host_receive_batched")
        self.assertEqual(result["samples"], len(rows))
        self.assertAlmostEqual(result["gyroscope"]["bias_rad_s"][0], .01 + .001 / 21)
        for face in calibrate.FACES:
            stats = result["faces"][face]
            self.assertEqual(stats["samples"], 21)
            self.assertEqual(stats["distinct_timestamp_count"], 11)
            self.assertEqual(stats["duplicate_timestamp_count"], 10)
            self.assertAlmostEqual(math.hypot(*stats["corrected_accel_mean_m_s2"]), calibrate.GRAVITY)

    def test_batched_timestamps_reject_backwards_and_zero_duration(self):
        rows = self.imu_rows()
        rows[1]["t_s"] = -.1
        with self.assertRaisesRegex(calibrate.CalibrationError, "backwards"):
            calibrate.calibrate_imu(self.write_imu(rows), allow_batched_timestamps=True)
        for row in rows:
            row["t_s"] = 0
        with self.assertRaisesRegex(calibrate.CalibrationError, "span at least"):
            calibrate.calibrate_imu(self.write_imu(rows), allow_batched_timestamps=True)

    def test_pose_tilt_limit_rejects_and_explicit_limit_is_reported(self):
        rows = self.imu_rows()
        for row in rows:
            if row["face"] == "+y":
                row["ax_m_s2"] = .12 + 1.02 * calibrate.GRAVITY * math.sin(math.radians(5))
                row["ay_m_s2"] = -.07 + .97 * calibrate.GRAVITY * math.cos(math.radians(5))
        path = self.write_imu(rows)
        with self.assertRaisesRegex(calibrate.CalibrationError, "tilt.*pose limit"):
            calibrate.calibrate_imu(path)
        result = calibrate.calibrate_imu(path, max_pose_tilt_deg=6)
        self.assertGreater(result["faces"]["+y"]["corrected_gravity_direction_tilt_deg"], 4.9)
        self.assertEqual(result["quality_checks"]["max_pose_tilt_deg"], 6)

    def test_explicit_acceleration_scale_bounds_do_not_change_generic_default(self):
        path = self.write_imu(self.imu_rows(scale=(1.3, .7, 1.04)))
        self.assertAlmostEqual(calibrate.calibrate_imu(path)["accelerometer"]["scale"][0], 1.3)
        with self.assertRaisesRegex(calibrate.CalibrationError, "requested scale bounds"):
            calibrate.calibrate_imu(path, accel_scale_min=.8, accel_scale_max=1.2)

    def test_invalid_pose_and_scale_arguments_rejected(self):
        path = self.write_imu(self.imu_rows())
        for limit in (0, -1, 90, float('nan'), float('inf')):
            with self.subTest(limit=limit), self.assertRaisesRegex(calibrate.CalibrationError, "max-pose-tilt-deg"):
                calibrate.calibrate_imu(path, max_pose_tilt_deg=limit)
        for arguments in ({"accel_scale_min": 0}, {"accel_scale_max": float('nan')},
                          {"accel_scale_min": 2, "accel_scale_max": 1}):
            with self.subTest(arguments=arguments), self.assertRaises(calibrate.CalibrationError):
                calibrate.calibrate_imu(path, **arguments)

    def test_cli_batched_timestamps_and_pose_arguments(self):
        rows = self.imu_rows()
        for index, row in enumerate(rows):
            row["t_s"] = ((index % 21) // 2) / 10
        path = self.write_imu(rows)
        output = self.root / 'batched.json'
        arguments = ['imu-six-face', '--input', str(path), '--output', str(output),
                     '--allow-batched-timestamps', '--max-pose-tilt-deg', '3',
                     '--accel-scale-min', '.8', '--accel-scale-max', '1.2']
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(calibrate.main(arguments), 0)
        result = json.loads(output.read_text(encoding='utf-8'))
        self.assertEqual(result['timestamp_mode'], 'host_receive_batched')
        self.assertEqual(result['quality_checks']['requested_accelerometer_scale_bounds'], [.8, 1.2])

    def test_imu_short_or_undersampled_segment_rejected(self):
        with self.assertRaisesRegex(calibrate.CalibrationError, "at least 20"):
            calibrate.calibrate_imu(self.write_imu([r for i, r in enumerate(self.imu_rows()) if i % 21 < 10]))
        rows = self.imu_rows()
        for row in rows:
            row["t_s"] *= .1
        with self.assertRaisesRegex(calibrate.CalibrationError, "span at least"):
            calibrate.calibrate_imu(self.write_imu(rows))

    def test_nonfinite_rejected_for_both_calibrations(self):
        for value in ("nan", "inf", "-inf"):
            rows = self.imu_rows()
            rows[0]["az_m_s2"] = value
            with self.subTest(value=value, kind="imu"), self.assertRaisesRegex(calibrate.CalibrationError, "finite"):
                calibrate.calibrate_imu(self.write_imu(rows))
            with self.subTest(value=value, kind="lidar"), self.assertRaisesRegex(calibrate.CalibrationError, "finite"):
                calibrate.calibrate_lidar(self.write_lidar([(1, 1), (2, value)]))

    def test_lidar_recovers_known_error_and_rmse(self):
        result = calibrate.calibrate_lidar(self.write_lidar([(a, 1.03 * a + .04) for a in (.5, 1, 2, 3, 4)]))
        self.assertAlmostEqual(result["scale"], 1.03)
        self.assertAlmostEqual(result["bias_m"], .04)
        self.assertLess(result["rmse_after_m"], 1e-12)
        self.assertGreater(result["rmse_before_m"], .04)
        self.assertEqual(result["calibrated_target_interval_m"], [.5, 4])
        self.assertIn("extrapolation", " ".join(result["limitations"]))

    def test_lidar_ols_has_expected_residual(self):
        result = calibrate.calibrate_lidar(self.write_lidar([(1, 1.1), (2, 2.0), (3, 3.1)]))
        self.assertAlmostEqual(result["scale"], 1.0)
        self.assertAlmostEqual(result["bias_m"], 1 / 15)
        self.assertAlmostEqual(result["rmse_after_m"], (2 / 900) ** .5)

    def test_lidar_degenerate_or_invalid_distances_rejected(self):
        for pairs, message in [([(1, 1), (1, 1.1)], "distinct"),
                               ([(1, 1), (1 + 1e-12, 1.1)], "degenerate"),
                               ([(1, 2), (2, 1)], "positive and nonzero"),
                               ([(1, 1), (2, 1)], "positive and nonzero"),
                               ([(0, .1), (1, 1)], "positive metres"),
                               ([(1, -1), (2, 2)], "positive metres")]:
            with self.subTest(pairs=pairs), self.assertRaisesRegex(calibrate.CalibrationError, message):
                calibrate.calibrate_lidar(self.write_lidar(pairs))

    def test_csv_missing_column_rejected(self):
        path = self.write_csv("missing.csv", ("target_m",), [{"target_m": 1}])
        with self.assertRaisesRegex(calibrate.CalibrationError, "Missing CSV columns"):
            calibrate.calibrate_lidar(path)

    def test_cli_writes_json_protects_output_and_input(self):
        path = self.write_lidar([(1, 1.1), (2, 2.2), (3, 3.3)])
        output = self.root / "result.json"
        args = ["lidar-range", "--input", str(path), "--output", str(output)]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(calibrate.main(args), 0)
            original = output.read_text(encoding="utf-8")
            self.assertEqual(json.loads(original)["calibration"], "lidar-range")
            self.assertEqual(calibrate.main(args), 2)
            self.assertEqual(output.read_text(encoding="utf-8"), original)
            self.assertEqual(calibrate.main(args + ["--force"]), 0)
            csv_original = path.read_bytes()
            self.assertEqual(calibrate.main(["lidar-range", "--input", str(path), "--output", str(path), "--force"]), 2)
            self.assertEqual(path.read_bytes(), csv_original)

    def test_failed_fit_does_not_create_json(self):
        path = self.write_lidar([(1, 1), (1, 2)])
        output = self.root / "invalid.json"
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(calibrate.main(["lidar-range", "--input", str(path), "--output", str(output)]), 2)
        self.assertFalse(output.exists())


if __name__ == "__main__":
    unittest.main()

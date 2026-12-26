"""Synthetic computation checks; these are not real calibration evidence."""

import contextlib
import csv
import importlib.util
import io
import json
import math
from pathlib import Path
import tempfile
import unittest


SPEC = importlib.util.spec_from_file_location(
    "calibrate_lidar_relative", Path(__file__).resolve().parents[1] / "calibrate_lidar_relative.py")
relative = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(relative)


class RelativeRangeTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def write(self, rows, filename="relative.csv"):
        path = self.root / filename
        with path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("displacement_m", "measured_m"))
            writer.writerows(rows)
        return path

    def fixture(self, scale=1.04, intercept=.75):
        return [(d, intercept + scale * d + noise)
                for d in (-.1, 0, .1, .2) for noise in (-.001, .001)]

    def test_recovers_scale_but_never_claims_bias_or_absolute_accuracy(self):
        result = relative.calibrate_relative(self.write(self.fixture()))
        self.assertAlmostEqual(result["scale"], 1.04)
        self.assertAlmostEqual(result["baseline_measured_intercept_m"], .75)
        self.assertEqual(result["status"], "relative_scale_fit_only")
        self.assertFalse(result["absolute_range_bias_estimated"])
        self.assertFalse(result["extrinsics_estimated"])
        self.assertFalse(result["independent_validation_performed"])
        self.assertNotIn("bias_m", result)
        self.assertLess(result["relative_group_error_after"]["rmse_m"], 1e-14)
        self.assertGreater(result["relative_group_error_before"]["rmse_m"], .004)
        self.assertAlmostEqual(result["fit_residual_frame_rmse_m"], .001)
        self.assertEqual(result["calibrated_displacement_interval_m"], [-.1, .2])
        for group in result["groups"]:
            self.assertEqual(group["frames"], 2)
            self.assertAlmostEqual(group["frame_sample_std_m"], math.sqrt(2) * .001)
            self.assertAlmostEqual(group["corrected_delta_from_zero_group_m"], group["displacement_m"])

    def test_unknown_constant_distance_offset_does_not_change_relative_result(self):
        first = relative.calibrate_relative(self.write(self.fixture(), "first.csv"))
        second = relative.calibrate_relative(self.write(self.fixture(intercept=4.5), "second.csv"))
        self.assertAlmostEqual(first["scale"], second["scale"])
        self.assertAlmostEqual(second["baseline_measured_intercept_m"], 4.5)
        self.assertAlmostEqual(first["relative_group_error_after"]["rmse_m"], second["relative_group_error_after"]["rmse_m"])

    def test_group_delta_uses_observed_baseline_instead_of_fit_intercept(self):
        rows = [(0, 1.01), (0, 1.01), (.1, 1.1), (.1, 1.1), (.2, 1.2), (.2, 1.2)]
        result = relative.calibrate_relative(self.write(rows))
        self.assertAlmostEqual(result["scale"], .95)
        self.assertAlmostEqual(result["zero_group_measured_mean_m"], 1.01)
        self.assertNotAlmostEqual(result["baseline_measured_intercept_m"], 1.01)
        group = result["groups"][1]
        self.assertAlmostEqual(group["measured_delta_from_zero_group_m"], .09)
        self.assertAlmostEqual(group["relative_error_after_m"], .09 / .95 - .1)

    def test_equal_frame_weight_is_preserved(self):
        rows = [(0, 1), (0, 1), (.1, 1.1), (.1, 1.1)] + [(.2, 1.22)] * 6
        result = relative.calibrate_relative(self.write(rows))
        xs = [d for d, m in rows]
        ys = [m for d, m in rows]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        expected = sum((x - mx) * (y - my) for x, y in rows) / sum((x - mx) ** 2 for x in xs)
        self.assertAlmostEqual(result["scale"], expected)

    def test_missing_baseline_distinct_groups_or_repeats_rejected(self):
        cases = [
            ([(.1, 1), (.1, 1), (.2, 1.1), (.2, 1.1), (.3, 1.2), (.3, 1.2)], "zero displacement"),
            ([(0, 1), (0, 1), (.1, 1.1), (.1, 1.1)], "three distinct"),
            ([(0, 1), (0, 1), (.1, 1.1), (.2, 1.2), (.2, 1.2)], "two frames"),
        ]
        for rows, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(relative.CalibrationError, message):
                relative.calibrate_relative(self.write(rows))

    def test_degenerate_or_nonpositive_scale_rejected(self):
        cases = [
            ([(d, 1 + d) for d in (0, 1e-12, 2e-12) for _ in range(2)], "degenerate"),
            (self.fixture(scale=-1), "scale.*positive"),
            (self.fixture(scale=0), "scale.*positive"),
        ]
        for rows, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(relative.CalibrationError, message):
                relative.calibrate_relative(self.write(rows))

    def test_nonfinite_and_nonpositive_measurements_rejected(self):
        for column in (0, 1):
            for invalid in ("nan", "inf", "-inf", "text", ""):
                rows = [list(row) for row in self.fixture()]
                rows[0][column] = invalid
                with self.subTest(column=column, invalid=invalid), self.assertRaises(relative.CalibrationError):
                    relative.calibrate_relative(self.write(rows))
        for invalid in (0, -1):
            rows = self.fixture()
            rows[0] = (rows[0][0], invalid)
            with self.subTest(invalid=invalid), self.assertRaisesRegex(relative.CalibrationError, "positive metres"):
                relative.calibrate_relative(self.write(rows))

    def test_bad_csv_headers_or_rows_rejected(self):
        path = self.root / "bad.csv"
        for text, message in [
            ("displacement_m,displacement_m,measured_m\n0,0,1\n", "duplicate"),
            ("target_m,measured_m\n0,1\n", "Missing CSV"),
            ("displacement_m,measured_m\n0,1,extra\n", "too many"),
            ("displacement_m,measured_m\n", "no data"),
        ]:
            path.write_text(text, encoding="utf-8")
            with self.subTest(message=message), self.assertRaisesRegex(relative.CalibrationError, message):
                relative.calibrate_relative(path)

    def test_validation_uses_its_own_baseline_and_fitting_scale_only(self):
        fit = self.write(self.fixture(), "fit.csv")
        validation = self.write(
            [(d, 3.7 + 1.04 * d + noise) for d in (0, .05, .15)
             for noise in (-.002, .002)], "validation.csv")
        result = relative.calibrate_relative(fit, validation, independent_capture_declared=True)
        checked = result["validation"]
        self.assertTrue(result["validation_input_evaluated"])
        self.assertFalse(result["independent_validation_performed"])
        self.assertEqual(checked["status"], "evaluated")
        self.assertEqual(checked["independence_status"], "independence_not_verified")
        self.assertTrue(checked["independent_capture_declared"])
        self.assertFalse(checked["scale_refitted"])
        self.assertAlmostEqual(checked["scale_used"], 1.04)
        self.assertAlmostEqual(checked["zero_group_measured_mean_m"], 3.7)
        self.assertLess(checked["relative_group_error_after"]["rmse_m"], 1e-14)
        self.assertGreater(checked["relative_group_error_before"]["rmse_m"], .002)
        self.assertFalse(checked["extrapolation_present"])
        self.assertIsNone(checked["acceptance_threshold_m"])

    def test_validation_does_not_refit_scale_or_hide_extrapolation(self):
        fit = self.write(self.fixture(), "fit.csv")
        validation = self.write([(d, 2 + 1.1 * d) for d in (0, .3) for _ in range(2)],
                                "validation.csv")
        checked = relative.calibrate_relative(fit, validation)["validation"]
        self.assertFalse(checked["independent_capture_declared"])
        self.assertAlmostEqual(checked["scale_used"], 1.04)
        self.assertAlmostEqual(checked["groups"][1]["relative_error_after_m"], .33 / 1.04 - .3)
        self.assertGreater(checked["relative_group_error_after"]["rmse_m"], .01)
        self.assertTrue(checked["extrapolation_present"])
        self.assertEqual(checked["outside_fit_interval_displacements_m"], [.3])

    def test_validation_requires_baseline_two_groups_and_repeated_frames(self):
        fit = self.write(self.fixture(), "fit.csv")
        for rows, message in [
            ([(.1, 1), (.1, 1), (.2, 1.1), (.2, 1.1)], "zero displacement"),
            ([(0, 1), (0, 1)], "two distinct"),
            ([(0, 1), (0, 1), (.1, 1.1)], "two frames"),
        ]:
            validation = self.write(rows, "validation.csv")
            with self.subTest(message=message), self.assertRaisesRegex(relative.CalibrationError, message):
                relative.calibrate_relative(fit, validation)
        with self.assertRaisesRegex(relative.CalibrationError, "requires validation-input"):
            relative.calibrate_relative(fit, independent_capture_declared=True)

    def test_validation_input_cannot_equal_fit_or_output_even_with_force(self):
        fit = self.write(self.fixture(), "fit.csv")
        validation = self.write([(d, 2 + d) for d in (0, .1) for _ in range(2)], "validation.csv")
        original = validation.read_bytes()
        output = self.root / "fit.json"
        with self.assertRaisesRegex(relative.CalibrationError, "different files"):
            relative.calibrate_relative(fit, fit)
        args = ["--input", str(fit), "--validation-input", str(validation),
                "--output", str(validation), "--force"]
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(relative.main(args), 2)
        self.assertEqual(validation.read_bytes(), original)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            args = ["--input", str(fit), "--validation-input", str(validation),
                    "--output", str(output), "--independent-capture-declared"]
            self.assertEqual(relative.main(args), 0)
        self.assertTrue(json.loads(output.read_text(encoding="utf-8"))["validation"]["independent_capture_declared"])

    def test_samefile_aliases_cannot_leak_fit_into_validation_or_overwrite_validation(self):
        fit = self.write(self.fixture(), "fit.csv")
        fit_alias = self.root / "fit_alias.csv"
        try:
            fit_alias.hardlink_to(fit)
        except OSError as exc:
            self.skipTest(f"Hard links unavailable: {exc}")
        with self.assertRaisesRegex(relative.CalibrationError, "different files"):
            relative.calibrate_relative(fit, fit_alias)
        validation = self.write([(d, 2 + d) for d in (0, .1) for _ in range(2)], "validation.csv")
        alias_output = self.root / "validation_alias.csv"
        alias_output.hardlink_to(validation)
        original = validation.read_bytes()
        with contextlib.redirect_stderr(io.StringIO()):
            args = ["--input", str(fit), "--validation-input", str(validation),
                    "--output", str(alias_output), "--force"]
            self.assertEqual(relative.main(args), 2)
        self.assertEqual(validation.read_bytes(), original)

    def test_cli_output_protection_and_no_result_on_invalid_data(self):
        path = self.write(self.fixture())
        output = self.root / "fit.json"
        args = ["--input", str(path), "--output", str(output)]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(relative.main(args), 0)
            encoded = output.read_bytes()
            self.assertEqual(json.loads(encoded)["status"], "relative_scale_fit_only")
            self.assertEqual(relative.main(args), 2)
            self.assertEqual(output.read_bytes(), encoded)
            self.assertEqual(relative.main(args + ["--force"]), 0)
            original = path.read_bytes()
            self.assertEqual(relative.main(["--input", str(path), "--output", str(path), "--force"]), 2)
            self.assertEqual(path.read_bytes(), original)
            invalid = self.write([(0, 1), (0, 1)], "invalid.csv")
            bad_output = self.root / "invalid.json"
            self.assertEqual(relative.main(["--input", str(invalid), "--output", str(bad_output)]), 2)
            self.assertFalse(bad_output.exists())


if __name__ == "__main__":
    unittest.main()

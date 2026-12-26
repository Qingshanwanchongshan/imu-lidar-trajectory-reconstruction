"""All inputs here are synthetic and are not hardware calibration evidence."""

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


TOOLS = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("validate_lidar_range", TOOLS / "validate_lidar_range.py")
validate = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(validate)
CAL_SPEC = importlib.util.spec_from_file_location("calibrate", TOOLS / "calibrate.py")
calibrate = importlib.util.module_from_spec(CAL_SPEC)
CAL_SPEC.loader.exec_module(calibrate)


class LidarRangeValidationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.training = self.root / "training.csv"
        self.input = self.root / "holdout.csv"
        self.fit = self.root / "fit.json"
        self.output = self.root / "evaluation.json"
        self.write_csv(self.training, [(x, 1.03 * x + .04) for x in (1, 2, 4)])
        self.parameters = calibrate.calibrate_lidar(self.training)
        self.write_fit()
        self.write_csv(self.input, [(2.5, 1.03 * (2.5 + e) + .04) for e in (-.01, 0, .01)])

    def write_csv(self, path, pairs):
        with path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["target_m", "measured_m", "run_id", "frame"])
            for index, pair in enumerate(pairs):
                writer.writerow([*pair, "synthetic_holdout", f"{index:05}"])

    def write_fit(self, value=None):
        self.fit.write_text(json.dumps(self.parameters if value is None else value), encoding="utf-8")

    def run_cli(self, *extra):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return validate.main(["--input", str(self.input), "--fit", str(self.fit),
                                  "--output", str(self.output), *extra])

    def test_known_fit_applies_without_refitting_and_reports_repeatability(self):
        result = validate.evaluate(self.input, self.fit)
        self.assertEqual(result["status"], "evaluated")
        self.assertIsNone(result["criterion"]["met"])
        self.assertAlmostEqual(result["after"]["mean_error_m"], 0)
        self.assertAlmostEqual(result["after"]["rmse_m"], math.sqrt(2 / 3) * .01)
        self.assertAlmostEqual(result["after"]["max_abs_error_m"], .01)
        self.assertAlmostEqual(result["groups"][0]["corrected_sample_std_m"], .01)
        self.assertAlmostEqual(result["groups"][0]["measured_sample_std_m"], .0103)
        self.assertEqual(result["observations"][0]["source_metadata"]["frame"], "00000")
        self.assertEqual(result["scale"], self.parameters["scale"])
        self.assertTrue(result["all_validation_targets_within_calibrated_interval"])
        self.assertFalse(result["independence"]["independently_verified_by_tool"])

    def test_threshold_has_distinct_failure_exit_and_report(self):
        self.assertEqual(self.run_cli("--max-abs-error-m", ".005"), 1)
        result = json.loads(self.output.read_text(encoding="utf-8"))
        self.assertFalse(result["criterion"]["met"])
        self.assertEqual(result["status"], "requested_error_threshold_exceeded")
        self.assertEqual(self.run_cli("--force", "--max-abs-error-m", ".02",
                                     "--independent-capture-declared", "--independence-note", "synthetic test"), 0)
        result = json.loads(self.output.read_text(encoding="utf-8"))
        self.assertTrue(result["criterion"]["met"])
        self.assertTrue(result["independence"]["operator_declares_independent_capture"])

    def test_overlap_extrapolation_and_singleton_std_are_explicit(self):
        self.write_csv(self.input, [(2, 2.1), (5, 5.2)])
        result = validate.evaluate(self.input, self.fit)
        self.assertEqual(result["overlapping_fit_target_distances_m"], [2])
        self.assertFalse(result["all_validation_targets_within_calibrated_interval"])
        self.assertFalse(result["observations"][1]["within_calibrated_interval"])
        self.assertIsNone(result["groups"][0]["measured_sample_std_m"])
        self.assertEqual(len(result["warnings"]), 3)

    def test_same_fitting_csv_rejected(self):
        with self.assertRaisesRegex(validate.ValidationError, "differ"):
            validate.evaluate(self.training, self.fit)

    def test_fit_schema_model_and_numeric_values_checked(self):
        cases = [("schema_version", True), ("schema_version", 2), ("calibration", "imu-six-face"),
                 ("status", "incomplete"), ("distance_unit", "mm"), ("model", "different"),
                 ("scale", 0), ("scale", True), ("scale", float("inf")),
                 ("bias_m", float("nan")), ("calibrated_target_interval_m", [1, 1]),
                 ("calibrated_target_interval_m", [1, 5]), ("observations", []),
                 ("input_file", "relative.csv")]
        for key, value in cases:
            with self.subTest(key=key, value=value):
                fit = copy.deepcopy(self.parameters)
                fit[key] = value
                self.write_fit(fit)
                with self.assertRaises(validate.ValidationError):
                    validate.evaluate(self.input, self.fit)

    def test_distances_and_thresholds_must_be_finite_positive(self):
        for value in (0, -1, "nan", "inf", "bad", ""):
            with self.subTest(value=value):
                self.write_csv(self.input, [(2.5, value)])
                with self.assertRaises(validate.ValidationError):
                    validate.evaluate(self.input, self.fit)
        for threshold in (0, -1, float("nan"), float("inf"), True):
            with self.subTest(threshold=threshold), self.assertRaises(validate.ValidationError):
                validate.evaluate(self.input, self.fit, threshold)

    def test_nonpositive_corrected_distance_rejected(self):
        self.write_csv(self.input, [(2.5, .01)])
        with self.assertRaisesRegex(validate.ValidationError, "corrected distance"):
            validate.evaluate(self.input, self.fit)

    def test_cli_protects_all_inputs_even_force_and_existing_output(self):
        self.assertEqual(self.run_cli(), 0)
        original_output = self.output.read_bytes()
        self.assertEqual(self.run_cli(), 2)
        self.assertEqual(self.output.read_bytes(), original_output)
        for path in (self.input, self.fit, self.training):
            before = path.read_bytes()
            with self.subTest(path=path), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(validate.main(["--input", str(self.input), "--fit", str(self.fit),
                                               "--output", str(path), "--force"]), 2)
                self.assertEqual(path.read_bytes(), before)

    def test_invalid_input_creates_no_output(self):
        self.write_csv(self.input, [(0, 1)])
        self.assertEqual(self.run_cli(), 2)
        self.assertFalse(self.output.exists())

    def test_empty_duplicate_columns_extra_fields_and_json_keys_rejected(self):
        for contents in ("target_m,measured_m\n", "target_m,target_m,measured_m\n1,1,1\n",
                         "target_m,measured_m\n1,1,extra\n", "target_m\n1\n"):
            self.input.write_text(contents, encoding="utf-8")
            with self.subTest(contents=contents), self.assertRaises(validate.ValidationError):
                validate.evaluate(self.input, self.fit)
        self.fit.write_text('{"schema_version":1,"schema_version":1}', encoding="utf-8")
        with self.assertRaisesRegex(validate.ValidationError, "Duplicate JSON"):
            validate.evaluate(self.input, self.fit)


if __name__ == "__main__":
    unittest.main()

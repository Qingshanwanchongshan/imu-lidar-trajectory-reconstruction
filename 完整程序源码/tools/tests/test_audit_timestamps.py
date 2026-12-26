"""Synthetic correctness tests; these are not hardware experiment results."""

import contextlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest


TOOL = Path(__file__).resolve().parents[1] / "audit_timestamps.py"
SPEC = importlib.util.spec_from_file_location("audit_timestamps", TOOL)
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)


def rows(times, device_offset=0):
    return [{"seq": i, "t_host_ns": t, "t_device_ns": t + device_offset}
            for i, t in enumerate(times)]


class AuditTests(unittest.TestCase):
    def test_receive_time_matching_and_disclosures(self):
        report = module.audit(rows([0, 10_000_000, 20_000_000]),
                              rows([5_000_000, 15_000_000], 999_999_999_999), "host/boot/1")
        self.assertEqual(report["status"], "pass")
        self.assertEqual(report["synchronization_level"], "host_receive_time_only")
        self.assertFalse(report["hardware_sync_verified"])
        self.assertFalse(report["device_clock_alignment_verified"])
        matching = report["receive_time_matching"]
        self.assertEqual(matching["lidar_frames_with_imu_bounds"], 2)
        self.assertEqual(matching["nearest_imu_receive_time_distance_ms"]["mean"], 5)
        self.assertEqual(matching["imu_receive_bracket_span_ms"]["max"], 10)

    def test_nan_blank_decimal_and_exponent_rejected(self):
        for value in ("NaN", "", "1.0", "1e9", "inf"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                module.integer(value, "timestamp")

    def test_exact_large_integer_not_rounded(self):
        original = "123456789012345678901"
        self.assertEqual(module.integer(original, "timestamp"), 123456789012345678901)

    def test_duplicates_and_backwards_fail_with_counts(self):
        report = module.audit(rows([0, 10, 10, 5]), rows([1, 2]), "host")
        self.assertEqual(report["status"], "fail")
        self.assertEqual(report["imu"]["duplicate_timestamp_count"], 1)
        self.assertEqual(report["imu"]["backward_transitions"], 1)
        self.assertEqual(report["imu"]["non_increasing_transitions"], 2)
        self.assertIsNone(report["receive_time_matching"])

    def test_empty_single_point_and_nonoverlap_fail(self):
        for imu, lidar in (([], rows([1, 2])), (rows([1]), rows([1, 2])),
                           (rows([0, 10]), rows([20, 30])),
                           (rows([0, 10]), rows([10, 20]))):
            with self.subTest(imu=imu, lidar=lidar):
                self.assertEqual(module.audit(imu, lidar, "host")["status"], "fail")

    def test_gap_threshold_and_exact_matches(self):
        report = module.audit(rows([0, 100_000_000, 200_000_000]),
                              rows([50_000_000, 100_000_000]), "host", 20)
        self.assertEqual(report["status"], "fail")
        self.assertEqual(report["receive_time_matching"][
            "lidar_frames_spanning_imu_gap_above_threshold"], 1)
        self.assertEqual(report["receive_time_matching"][
            "lidar_frames_with_exact_receive_time_match"], 1)

    def test_no_threshold_is_not_silently_applied(self):
        report = module.audit(rows([0, 100_000_000, 200_000_000]),
                              rows([50_000_000, 150_000_000]), "host")
        self.assertEqual(report["status"], "pass")
        self.assertIsNone(report["receive_time_matching"][
            "lidar_frames_spanning_imu_gap_above_threshold"])
        self.assertIsNone(report["imu_common_coverage_intervals"]["intervals_above_threshold"])

    def test_exact_lidar_endpoints_do_not_hide_imu_gap(self):
        report = module.audit(rows([0, 180_000_000_000]),
                              rows([0, 180_000_000_000]), "host", 20)
        self.assertEqual(report["status"], "fail")
        self.assertEqual(report["receive_time_matching"][
            "lidar_frames_spanning_imu_gap_above_threshold"], 0)
        self.assertEqual(report["imu_common_coverage_intervals"]["intervals_above_threshold"], 1)
        self.assertEqual(report["imu_common_coverage_intervals"][
            "receive_intervals_ms"]["max"], 180_000)

    def test_large_imu_gaps_outside_common_window_do_not_fail(self):
        report = module.audit(rows([0, 180_000_000_000, 180_010_000_000,
                                    180_020_000_000, 360_000_000_000]),
                              rows([180_000_000_000, 180_020_000_000]), "host", 20)
        self.assertEqual(report["status"], "pass")
        self.assertEqual(report["imu_common_coverage_intervals"]["intervals_above_threshold"], 0)
        self.assertEqual(report["imu_common_coverage_intervals"][
            "receive_intervals_ms"]["count"], 2)

    def test_gap_crossing_common_window_boundary_is_checked_in_full(self):
        report = module.audit(rows([0, 100_000_000, 110_000_000]),
                              rows([90_000_000, 105_000_000]), "host", 20)
        self.assertEqual(report["status"], "fail")
        self.assertEqual(report["imu_common_coverage_intervals"]["intervals_above_threshold"], 1)
        self.assertEqual(report["imu_common_coverage_intervals"][
            "receive_intervals_ms"]["max"], 100)

    def test_unbracketed_frames_fail(self):
        report = module.audit(rows([10, 20, 30]), rows([5, 15, 25, 35]), "host")
        self.assertEqual(report["status"], "fail")
        self.assertEqual(report["receive_time_matching"]["lidar_frames_without_imu_bounds"], 2)

    def test_sequence_rollover_not_claimed_as_packet_loss(self):
        imu = rows([0, 10, 20])
        imu[0]["seq"], imu[1]["seq"], imu[2]["seq"] = 65535, 0, 1
        report = module.audit(imu, rows([5, 15]), "host")
        self.assertEqual(report["status"], "pass")
        self.assertEqual(report["imu"]["sequence_increment_anomalies"], 1)
        self.assertIn("do not prove packet loss", report["imu"]["sequence_note"])

    def test_180_second_coverage_is_not_motion_evidence(self):
        report = module.audit(rows([0, 90_000_000_000, 180_000_000_000]),
                              rows([0, 180_000_000_000]), "host")
        self.assertTrue(report["common_coverage_at_least_180_s"])
        self.assertTrue(any("effective motion" in note for note in report["limitations"]))

    def test_clock_and_gap_arguments(self):
        for clock, gap in ((" ", None), ("host", 0), ("host", -1),
                           ("host", float("nan")), ("host", float("inf"))):
            with self.subTest(clock=clock, gap=gap), self.assertRaises(ValueError):
                module.audit(rows([0, 10]), rows([1, 9]), clock, gap)

    def test_csv_and_output_protection(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            imu, lidar, output = root / "imu.csv", root / "lidar.csv", root / "audit.json"
            imu.write_text("seq,t_host_ns,t_device_ns\n0,0,\n1,10,\n2,20,\n", encoding="utf-8")
            lidar.write_text("seq,t_host_ns,t_device_ns\n0,5,9999\n1,15,10000\n", encoding="utf-8")
            args = ["--imu", str(imu), "--lidar", str(lidar), "--clock-id", "host", "--output", str(output)]
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(module.main(args), 0)
                old = output.read_text(encoding="utf-8")
                self.assertEqual(module.main(args), 2)
                self.assertEqual(output.read_text(encoding="utf-8"), old)
                self.assertEqual(module.main(args + ["--force"]), 0)
            self.assertEqual(json.loads(old)["imu"]["device_timestamp_samples"], 0)

    def test_missing_and_bad_csv_fields(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "index.csv"
            for content in ("seq,t_host_ns\n0,1\n", "seq,t_host_ns,t_device_ns\n0,NaN,\n",
                            "seq,t_host_ns,t_device_ns\n0,1\n",
                            "seq,t_host_ns,t_device_ns\n0,1,1.0\n"):
                with self.subTest(content=content):
                    path.write_text(content, encoding="utf-8")
                    with self.assertRaises(ValueError):
                        module.read_index(path)

    def test_duplicate_csv_header_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "index.csv"
            for content in (
                "seq,t_host_ns,t_device_ns,t_host_ns\n0,1,,2\n",
                "seq,t_host_ns,t_device_ns,extra,extra\n0,1,,a,b\n",
            ):
                with self.subTest(content=content):
                    path.write_text(content, encoding="utf-8")
                    with self.assertRaisesRegex(ValueError, "duplicate CSV column"):
                        module.read_index(path)


if __name__ == "__main__":
    unittest.main()

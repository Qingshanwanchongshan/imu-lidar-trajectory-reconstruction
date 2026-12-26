"""Synthetic PCD fixtures verify geometry and parsing, not hardware accuracy."""

import contextlib
import importlib.util
import io
import json
import math
from pathlib import Path
import random
import struct
import tempfile
import unittest


SPEC = importlib.util.spec_from_file_location("analyze_lidar_plane", Path(__file__).resolve().parents[1] / "analyze_lidar_plane.py")
plane = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(plane)


class PlaneAnalysisTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def points(self, width=5, height=5, scale=1.0, offset=2.0):
        result = []
        for v in range(height):
            for u in range(width):
                x, y = (u - 2) * 0.2, (v - 2) * 0.3
                result.append(tuple(scale * value for value in (x, y, offset + .2 * x - .3 * y)))
        return result

    def write_pcd(self, name="cloud.pcd", points=None, width=5, height=5, mode="binary", viewpoint="0 0 0 1 0 0 0", extra=False):
        if points is None:
            points = self.points(width, height)
        # A COUNT=3 non-XYZ field before x tests byte and token offsets.
        fields = "normal x z y intensity" if extra else "x y z intensity"
        sizes = "4 8 8 8 2" if extra else "4 4 4 4"
        types = "F F F F U" if extra else "F F F F"
        counts = "3 1 1 1 1" if extra else "1 1 1 1"
        header = (f"# synthetic test fixture\nVERSION 0.7\nFIELDS {fields}\nSIZE {sizes}\nTYPE {types}\n"
                  f"COUNT {counts}\nWIDTH {width}\nHEIGHT {height}\nVIEWPOINT {viewpoint}\nPOINTS {len(points)}\nDATA {mode}\n").encode("ascii")
        rows = [(0., 1., 2., x, z, y, 7) if extra else (x, y, z, 7.) for x, y, z in points]
        if mode == "ascii":
            payload = ("\n".join(" ".join(str(value) for value in row) for row in rows) + "\n").encode("ascii")
        else:
            fmt = "<fffdddH" if extra else "<ffff"
            payload = b"".join(struct.pack(fmt, *row) for row in rows)
        path = self.root / name
        path.write_bytes(header + payload)
        return path

    def run_main(self, argv):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return plane.main(argv)

    def test_tilted_plane_distance_normal_and_residual(self):
        path = self.write_pcd()
        result = plane.analyze_file(path, "m")
        magnitude = math.sqrt(1.13)
        self.assertAlmostEqual(result["normal_distance_m"], 2 / magnitude, places=7)
        for actual, expected in zip(result["normal"], (-.2 / magnitude, .3 / magnitude, 1 / magnitude)):
            self.assertAlmostEqual(actual, expected, places=7)
        self.assertLess(result["plane_residual_rms_m"], 1e-7)
        self.assertEqual(result["valid_points"], 25)
        self.assertEqual(len(result["input_sha256"]), 64)
        self.assertFalse(result["outlier_rejection_applied"])

    def test_nonfinite_and_zero_filtered_without_outlier_rejection(self):
        points = self.points()
        points[0] = (math.nan, 2, 3)
        points[1] = (1, math.inf, 3)
        points[2] = (0, 0, 0)
        result = plane.analyze_file(self.write_pcd(points=points), "m")
        self.assertEqual(result["valid_points"], 22)
        self.assertEqual(result["nonfinite_points_excluded"], 2)
        self.assertEqual(result["zero_xyz_points_excluded"], 1)
        self.assertEqual(result["valid_fraction"], 22 / 25)

    def test_random_plane_orientations_recover_known_normal_and_distance(self):
        rng = random.Random(20261026)
        for _ in range(50):
            normal = [rng.uniform(-1, 1) for _ in range(3)]
            length = math.hypot(*normal)
            normal = [value / length for value in normal]
            axis = min(range(3), key=lambda i: abs(normal[i]))
            reference = [float(i == axis) for i in range(3)]
            projection = sum(x * y for x, y in zip(reference, normal))
            u = [reference[i] - projection * normal[i] for i in range(3)]
            length = math.hypot(*u)
            u = [value / length for value in u]
            v = [normal[1] * u[2] - normal[2] * u[1],
                 normal[2] * u[0] - normal[0] * u[2],
                 normal[0] * u[1] - normal[1] * u[0]]
            distance = rng.uniform(.3, 20)
            points = [tuple(distance * normal[k] + (i - 2) * .3 * u[k] + (j - 2) * .4 * v[k]
                            for k in range(3)) for i in range(5) for j in range(5)]
            result = plane.analyze_file(self.write_pcd(points=points, extra=True), "m")
            self.assertLess(math.hypot(*(x - y for x, y in zip(result["normal"], normal))), 1e-10)
            self.assertAlmostEqual(result["normal_distance_m"], distance, places=10)

    def test_empty_valid_roi_rejected(self):
        points = self.points()
        for v in range(1, 4):
            for u in range(1, 4):
                points[v * 5 + u] = (math.nan, math.nan, math.nan)
        path = self.write_pcd(points=points)
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "at least three finite"):
            plane.analyze_file(path, "m", (1, 1, 4, 4))

    def test_ascii_float64_reordered_fields_counts_units_and_roi(self):
        path = self.write_pcd(points=self.points(scale=1000), mode="ascii", extra=True)
        result = plane.analyze_file(path, "mm", (1, 1, 4, 4))
        self.assertAlmostEqual(result["normal_distance_m"], 2 / math.sqrt(1.13), places=12)
        self.assertEqual(result["selected_points"], 9)
        binary = self.write_pcd("extra.pcd", points=self.points(scale=1000), extra=True)
        self.assertAlmostEqual(plane.analyze_file(binary, "mm")["normal_distance_m"], result["normal_distance_m"], places=12)

    def test_binary_requires_exact_payload_length(self):
        path = self.write_pcd()
        raw = path.read_bytes()
        for payload in (raw[:-1], raw + b"\x00"):
            path.write_bytes(payload)
            with self.assertRaisesRegex(plane.PlaneAnalysisError, "payload length"):
                plane.read_pcd(path)

    def test_ascii_requires_exact_value_count(self):
        path = self.write_pcd(mode="ascii")
        path.write_bytes(path.read_bytes() + b" 1")
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "payload has"):
            plane.read_pcd(path)

    def test_compressed_and_nonidentity_viewpoint_rejected(self):
        path = self.write_pcd(mode="binary_compressed")
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "binary_compressed"):
            plane.read_pcd(path)
        path = self.write_pcd(viewpoint="0 0 1 1 0 0 0")
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "Nonidentity VIEWPOINT"):
            plane.read_pcd(path)

    def test_line_and_identical_and_isotropic_points_degenerate(self):
        for points in ([(i, i * 2, 3) for i in range(25)], [(1, 1, 3)] * 25):
            with self.assertRaisesRegex(plane.PlaneAnalysisError, "Degenerate"):
                plane.analyze_file(self.write_pcd(points=points), "m")
        points = [(1, 0, 3), (-1, 0, 3), (0, 1, 3), (0, -1, 3), (0, 0, 4), (0, 0, 2)]
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "Degenerate plane normal"):
            plane.analyze_file(self.write_pcd(points=points, width=3, height=2), "m")

    def test_roi_bounds_organization_and_explicit_unit(self):
        path = self.write_pcd()
        for roi in ((0, 0, 6, 5), (2, 2, 2, 4), (-1, 0, 2, 3)):
            with self.assertRaisesRegex(plane.PlaneAnalysisError, "ROI"):
                plane.analyze_file(path, "m", roi)
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "unit"):
            plane.analyze_file(path, "cm")
        flat = self.write_pcd("flat.pcd", points=self.points(), width=25, height=1)
        with self.assertRaisesRegex(plane.PlaneAnalysisError, "organized"):
            plane.analyze_file(flat, "m", (0, 0, 3, 1))

    def test_metadata_validation(self):
        path = self.write_pcd()
        raw = path.read_bytes()
        for old, new in ((b"WIDTH 5", b"WIDTH 6"), (b"FIELDS x y z intensity", b"FIELDS x x z intensity"),
                         (b"SIZE 4 4 4 4", b"SIZE 3 4 4 4"), (b"COUNT 1 1 1 1", b"COUNT 2 1 1 1")):
            path.write_bytes(raw.replace(old, new))
            with self.assertRaises(plane.PlaneAnalysisError):
                plane.read_pcd(path)

    def test_screen_failure_saved_and_outlier_retained(self):
        points = self.points()
        x, y, z = points[12]
        points[12] = (x, y, z + 1)
        path = self.write_pcd(points=points)
        output = self.root / "report.json"
        self.assertEqual(self.run_main(["--input", str(path), "--output", str(output), "--xyz-unit", "m", "--max-plane-rms-m", "0.01"]), 1)
        result = json.loads(output.read_text(encoding="utf-8"))
        self.assertEqual(result["frames"][0]["valid_points"], 25)
        self.assertFalse(result["frames"][0]["engineering_plane_rms_screen"]["passed"])
        self.assertEqual(result["status"], "engineering_plane_rms_screen_failed")

    def test_output_existing_and_input_protected(self):
        path = self.write_pcd()
        original = path.read_bytes()
        argv = ["--input", str(path), "--output", str(path), "--xyz-unit", "m", "--force"]
        self.assertEqual(self.run_main(argv), 2)
        self.assertEqual(path.read_bytes(), original)
        output = self.root / "existing.json"
        output.write_text("keep", encoding="utf-8")
        self.assertEqual(self.run_main(["--input", str(path), "--output", str(output), "--xyz-unit", "m"]), 2)
        self.assertEqual(output.read_text(), "keep")

    def test_multi_frame_spread_and_no_threshold_claim(self):
        a = self.write_pcd("a.pcd")
        b = self.write_pcd("b.pcd", points=self.points(offset=2.1))
        output = self.root / "summary.json"
        self.assertEqual(self.run_main(["--input", str(a), str(b), "--output", str(output), "--xyz-unit", "m"]), 0)
        result = json.loads(output.read_text(encoding="utf-8"))
        self.assertEqual(result["frame_count"], 2)
        self.assertAlmostEqual(result["frame_summary"]["normal_distance_sample_std_m"], .1 / math.sqrt(1.13) / math.sqrt(2), places=7)
        self.assertIsNone(result["frames"][0]["engineering_plane_rms_screen"]["passed"])


if __name__ == "__main__":
    unittest.main()

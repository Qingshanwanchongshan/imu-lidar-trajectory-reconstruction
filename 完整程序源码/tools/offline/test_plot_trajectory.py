"""Behavior checks for offline plotting; synthetic poses are never experimental results."""
import importlib.util
import json
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tmp' / 'offline_deps'))
sys.dont_write_bytecode = True


class TrajectoryPlotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p = pathlib.Path(__file__).with_name('plot_trajectory.py')
        if not p.exists():
            raise AssertionError('plot_trajectory.py implementation is missing')
        spec = importlib.util.spec_from_file_location('offline_plot', p)
        cls.mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.mod)

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = pathlib.Path(self.temp.name)

    def write(self, text):
        p = self.root / 'poses.txt'
        p.write_text(text, encoding='utf-8')
        return p

    def test_comments_single_pose_and_real_timestamp(self):
        p = self.write('# TUM\n123.125 2 3 4 0 0 0 1\n')
        a = self.mod.read_tum(p)
        self.assertEqual(a.shape, (1, 8))
        self.assertEqual(float(a[0, 0]), 123.125)
        self.assertEqual(a[0, 1:4].tolist(), [2., 3., 4.])

    def test_reject_invalid_rows_without_silent_filtering(self):
        cases = ['', '1 2 3\n', '1 nan 0 0 0 0 0 1\n',
                 '1 0 0 0 0 0 0 0\n',
                 '2 0 0 0 0 0 0 1\n1 0 0 0 0 0 0 1\n',
                 '1 0 0 0 0 0 0 1\n1 1 0 0 0 0 0 1\n']
        for text in cases:
            with self.subTest(text=text), self.assertRaises(ValueError):
                self.mod.read_tum(self.write(text))

    def test_exports_hand_computed_metrics_and_real_images(self):
        p = self.write('10 2 3 4 0 0 0 1\n11 5 7 4 0 0 0 1\n13 5 7 16 0 0 0 1\n')
        out = self.root / 'result'
        summary = self.mod.plot_trajectory(p, out, label='Synthetic validation only')
        self.assertEqual(summary['poses'], 3)
        self.assertEqual(summary['duration_s'], 3.)
        self.assertAlmostEqual(summary['path_length_m'], 17.)
        self.assertAlmostEqual(summary['displacement_m'], 13.)
        for name in ['trajectory_xy.png', 'trajectory_3d.png', 'height_time.png']:
            self.assertTrue((out / name).read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))
        self.assertGreater((out / 'trajectory.html').stat().st_size, 10000)
        saved = json.loads((out / 'summary.json').read_text(encoding='utf-8'))
        self.assertEqual(saved['label'], 'Synthetic validation only')
        self.assertIn('input_sha256', saved)
        self.assertNotIn('accuracy_m', saved)
        with self.assertRaises((FileExistsError, ValueError)):
            self.mod.plot_trajectory(p, out)

    def test_single_pose_produces_finite_metrics(self):
        p = self.write('100 2 3 4 0 0 0 1\n')
        summary = self.mod.plot_trajectory(p, self.root / 'one')
        self.assertEqual(summary['duration_s'], 0.)
        self.assertEqual(summary['path_length_m'], 0.)
        self.assertEqual(summary['displacement_m'], 0.)


if __name__ == '__main__':
    unittest.main()

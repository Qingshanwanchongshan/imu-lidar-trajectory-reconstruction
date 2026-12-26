"""Full cumulative maps must keep initial spatial coverage beyond the old cap."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tmp/offline_deps'))
import numpy as np
from voxel_map import VoxelMap


class FullMapTests(unittest.TestCase):
    def test_more_than_eighty_thousand_cells_keeps_initial_regions(self):
        mapping = VoxelMap(voxel_size=1., max_points=None, max_frame_points=5)
        first = np.column_stack([np.arange(80000) + .25, np.zeros(80000), np.zeros(80000)])
        mapping.add(first)
        mapping.add(np.array([[90000.25,0,0],[90001.25,0,0]]))
        points, current = mapping.snapshot()
        self.assertEqual(len(points), 80002)
        self.assertIn(.25, points[:,0])
        self.assertIn(79999.25, points[:,0])
        self.assertEqual(len(current), 2)

    def test_reobserved_cell_updates_without_deleting_other_cells(self):
        mapping = VoxelMap(voxel_size=1., max_points=None)
        mapping.add(np.array([[.1,0,0],[-.1,0,0],[10.1,0,0]]))
        before, _ = mapping.snapshot()
        mapping.add(np.array([[.8,0,0]]))
        after, _ = mapping.snapshot()
        self.assertEqual(len(after), len(before))
        np.testing.assert_allclose(sorted(after[:,0]), [-.1,.8,10.1])

    def test_explicit_rolling_cap_remains_supported(self):
        mapping = VoxelMap(voxel_size=1., max_points=2)
        mapping.add(np.array([[.1,0,0],[1.1,0,0],[2.1,0,0]]))
        points, _ = mapping.snapshot()
        self.assertEqual(len(points), 2)
        self.assertFalse(np.any(np.isclose(points[:,0], .1)))


if __name__ == '__main__':
    unittest.main()

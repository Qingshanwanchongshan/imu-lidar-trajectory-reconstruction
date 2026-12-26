"""Sensor layout and bounded mapping checks using explicit synthetic fixtures."""
from pathlib import Path
from array import array
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'tmp/offline_deps'))
import numpy as np
from voxel_map import decode_xyz, VoxelMap


FIELDS = [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1)]


class CloudTests(unittest.TestCase):
    def test_ros_uint8_array_buffer(self):
        data = array('B', struct.pack('<3f', 1., 2., 3.))
        np.testing.assert_allclose(decode_xyz(data, 1, 1, 12, 12, FIELDS, False), [[1.,2.,3.]])

    def test_padded_rows_and_fields_are_respected(self):
        rows = b''.join(struct.pack('<4f', *p, 99.) for p in [(1., 2., 3.), (4., 5., 6.)]) + b'padding!'
        rows += b''.join(struct.pack('<4f', *p, 99.) for p in [(7., 8., 9.), (10., 11., 12.)]) + b'padding!'
        points = decode_xyz(rows, 2, 2, 16, 40, FIELDS, False)
        np.testing.assert_allclose(points, np.arange(1, 13).reshape(4, 3))

    def test_reordered_big_endian_float64_fields(self):
        fields = [('z', 0, 8, 1), ('x', 16, 8, 1), ('y', 8, 8, 1)]
        data = struct.pack('>3d', 3., 2., 1.)
        np.testing.assert_allclose(decode_xyz(data, 1, 1, 24, 24, fields, True), [[1., 2., 3.]])

    def test_invalid_layout_does_not_silently_scramble_xyz(self):
        cases = [(b'123', 1, 1, 12, 12, FIELDS),
                 (bytes(24), 2, 1, 12, 12, FIELDS),
                 (bytes(12), 1, 1, 12, 12, FIELDS[:2]),
                 (bytes(12), 1, 1, 12, 12, [('x',0,7,1), ('y',4,7,1), ('z',12,7,1)]),
                 (bytes(12), 1, 1, 12, 12, [('x',0,5,1), ('y',4,7,1), ('z',8,7,1)])]
        for args in cases:
            with self.subTest(args=args[1:5]), self.assertRaises(ValueError):
                decode_xyz(*args, False)

    def test_voxels_use_floor_for_negative_coordinates_and_update_latest_point(self):
        mapping = VoxelMap(voxel_size=1., max_points=10, max_frame_points=10)
        mapping.add(np.array([[-.1,0,0], [.1,0,0], [float('nan'),0,0], [float('inf'),0,0]]))
        mapping.add(np.array([[-.8,0,0], [.8,0,0]]))
        points, current = mapping.snapshot()
        self.assertEqual(len(points), 2)
        self.assertEqual(len(current), 2)
        self.assertEqual(set(np.round(points[:,0], 2)), set(np.array([-.8,.8],dtype=np.float32)))

    def test_map_and_frame_caps_are_bounded_without_mutating_input(self):
        mapping = VoxelMap(voxel_size=.1, max_points=3, max_frame_points=2)
        source = np.array([[i,0.,0.] for i in range(8)], dtype=np.float32)
        copy = source.copy()
        mapping.add(source)
        points, current = mapping.snapshot()
        self.assertLessEqual(len(points), 3)
        self.assertEqual(len(current), 2)
        self.assertEqual(points.dtype, np.dtype('<f4'))
        np.testing.assert_array_equal(source, copy)
        points[:] = 999
        again, _ = mapping.snapshot()
        self.assertFalse(np.any(again == 999))

    def test_invalid_configuration_and_point_shapes_fail(self):
        for kwargs in ({'voxel_size':0}, {'voxel_size':float('nan')}, {'max_points':0}, {'max_frame_points':-1}):
            with self.assertRaises(ValueError):
                VoxelMap(**kwargs)
        with self.assertRaises(ValueError):
            VoxelMap().add(np.zeros((2,4)))
        empty, current = VoxelMap().snapshot()
        self.assertEqual(empty.shape, (0,3))
        self.assertEqual(current.shape, (0,3))


if __name__ == '__main__':
    unittest.main()

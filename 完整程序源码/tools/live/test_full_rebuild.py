"""Check LiDAR-to-IMU extrinsic direction for full-cloud reprojection."""
import unittest
import numpy as np
from rebuild_full_history import world_points


class TransformTests(unittest.TestCase):
    def test_identity_with_world_translation(self):
        result = world_points([[1,2,3]], [10,20,30,0,0,0,1], [0,0,0,0,0,0,1])
        np.testing.assert_allclose(result, [[11,22,33]])

    def test_extrinsic_translation_is_inverted(self):
        result = world_points([[1,0,0]], [0,0,0,0,0,0,1], [1,0,0,0,0,0,1])
        np.testing.assert_allclose(result, [[0,0,0]])

    def test_world_rotation_and_inverse_lidar_rotation(self):
        s = np.sqrt(.5)
        result = world_points([[1,0,0]], [0,0,0,0,0,s,s], [0,0,0,0,0,0,1])
        np.testing.assert_allclose(result, [[0,1,0]], atol=1e-12)
        result = world_points([[1,0,0]], [0,0,0,0,0,0,1], [0,0,0,0,0,s,s])
        np.testing.assert_allclose(result, [[0,-1,0]], atol=1e-12)


if __name__ == '__main__':
    unittest.main()

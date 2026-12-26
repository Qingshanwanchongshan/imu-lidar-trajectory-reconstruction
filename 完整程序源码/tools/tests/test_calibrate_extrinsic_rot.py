import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

from tools.calibrate_extrinsic_rot import (
    REQUESTED_BOUNDS, CalibrationProblem, Cloud, GyroIntegral,
    mean_duplicate_timestamps, p2plane_icp, read_pcd,
)


class PointCloudTests(unittest.TestCase):
    def test_ascii_and_binary_pcd_preserve_raw_coordinates(self):
        header = (b"# .PCD v0.7\nFIELDS x intensity z y padding\nSIZE 4 2 4 4 1\n"
                  b"TYPE F U F F U\nCOUNT 1 1 1 1 2\nWIDTH 2\nHEIGHT 1\nPOINTS 2\n")
        dtype = [("x", "<f4"), ("i", "<u2"), ("z", "<f4"), ("y", "<f4"), ("extra", "u1", (2,))]
        records = np.array([(1., 12, -3., 2., [7, 8]), (4., 14, -6., 5., [8, 9])], dtype=dtype)
        with tempfile.TemporaryDirectory() as temporary:
            for mode, payload in (("ascii", b"1 12 -3 2 7 8\n4 14 -6 5 8 9\n"),
                                  ("binary", records.tobytes())):
                with self.subTest(mode=mode):
                    path = Path(temporary) / "synthetic.pcd"
                    path.write_bytes(header + f"DATA {mode}\n".encode() + payload)
                    points, parsed_mode = read_pcd(path)
                    self.assertEqual(parsed_mode, mode)
                    np.testing.assert_array_equal(points, [[1., 2., -3., 12.], [4., 5., -6., 14.]])

    def test_icp_maps_later_cloud_into_earlier_frame(self):
        rng = np.random.default_rng(42)
        surfaces = []
        for axis, distance in enumerate((2.4, -1.9, -1.3)):
            panel = rng.uniform(-.9, 1.4, (1800, 3))
            panel[:, axis] = distance
            surfaces.append(panel)
        earlier = np.vstack(surfaces)
        expected = Rotation.from_euler("xyz", [2.5, -1.8, 3.2], degrees=True)
        translation = np.array([.075, -.035, .064])
        later = expected.inv().apply(earlier - translation)
        fit = p2plane_icp(Cloud.prepare(earlier, .075), Cloud.prepare(later, .075))
        self.assertEqual(fit.status, "ok")
        recovered = Rotation.from_rotvec(fit.rotvec)
        self.assertLess(np.rad2deg((expected.inv() * recovered).magnitude()), .05)
        self.assertGreater(np.rad2deg((expected * recovered).magnitude()), 5.)
        np.testing.assert_allclose(fit.translation, translation, atol=.001)

    def test_icp_rejects_single_plane_geometry(self):
        x, y = np.meshgrid(np.linspace(-1., 1., 35), np.linspace(-1., 1., 35))
        cloud = Cloud.prepare(np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 1.2))), .06)
        self.assertEqual(p2plane_icp(cloud, cloud).status, "degenerate")


class IntegrationTests(unittest.TestCase):
    def test_exact_partial_bounds_and_last_sample(self):
        time = np.array([0., .06, .14, .2])
        gyro = np.column_stack((np.zeros((len(time), 2)), .6 + 2.3 * time))
        start = np.array([.003, .033, .14])
        end = np.array([.054, .185, .2])
        result = GyroIntegral(time, gyro).interval(start, end).as_rotvec()
        truth = .6 * (end - start) + 1.15 * (end ** 2 - start ** 2)
        np.testing.assert_allclose(result[:, 2], truth, atol=1e-13)
        np.testing.assert_allclose(result[:, :2], 0., atol=1e-13)
        with self.assertRaises(ValueError):
            GyroIntegral(time, gyro).interval(.05, .201)

    def test_host_timestamp_batches_keep_original_time(self):
        x = np.array([[1., 2., 3.], [9., 0., 3.], [3., 4., 3.]])
        time, gyro = mean_duplicate_timestamps(np.array([1., 2., 1.]), x)
        np.testing.assert_array_equal(time, [1., 2.])
        np.testing.assert_array_equal(gyro, [[2., 3., 3.], [9., 0., 3.]])


class JointFitTests(unittest.TestCase):
    def test_recovers_signed_offset_and_nontransposed_external_rotation(self):
        def angular_rate(time):
            return np.stack((.51 * np.sin(2.4 * time) + .37 * np.sin(6.2 * time),
                             .55 * np.cos(1.6 * time) - .21 * np.sin(5.2 * time),
                             .69 * np.sin(3.1 * time + .8) + .35 * np.cos(4.3 * time)), axis=-1)

        def quaternion_derivative(time, quaternion):
            rate = angular_rate(time)
            vector, scalar = quaternion[:3], quaternion[3]
            return .5 * np.r_[scalar * rate + np.cross(vector, rate), -np.dot(vector, rate)]

        # Independent continuous ODE reference deliberately avoids using GyroIntegral for the truth.
        reference = solve_ivp(quaternion_derivative, (0., 14.), [0., 0., 0., 1.],
                              rtol=1e-11, atol=1e-12, dense_output=True)
        rng = np.random.default_rng(24)
        time = np.r_[0., np.cumsum(rng.uniform(.0037, .0056, 3000))]
        gyro = GyroIntegral(time, angular_rate(time))
        start = np.arange(.3, 12., .1027)
        end = start + .1903
        angles = [2.5, -1.8, 3.2]
        truth = Rotation.from_euler("xyz", angles, degrees=True)
        for shift_ms, bounds in ((95., REQUESTED_BOUNDS), (-95., (-150., -40.))):
            with self.subTest(shift_ms=shift_ms):
                shift = shift_ms / 1000.
                imu_truth = (Rotation.from_quat(reference.sol(start + shift).T).inv()
                             * Rotation.from_quat(reference.sol(end + shift).T))
                lidar = truth * imu_truth * truth.inv()
                problem = CalibrationProblem(start, end, lidar.as_rotvec(), gyro, huber=np.deg2rad(.08))
                excited = np.flatnonzero(np.linalg.norm(problem.imu_log(0.), axis=1) > np.deg2rad(1.))
                fit = problem.fit(excited, bounds)
                recovered = fit.rotation
                np.testing.assert_allclose(recovered.as_euler("xyz", degrees=True), angles, atol=.05, rtol=0.)
                self.assertLess(abs(fit.dt_ms - shift_ms), 1.)
                self.assertLess(np.rad2deg((truth.inv() * recovered).magnitude()), .05)
                self.assertGreater(np.rad2deg((truth * recovered).magnitude()), 5.)


if __name__ == "__main__":
    unittest.main()

"""Synthetic snapshots test file integrity; these are not measured samples."""
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from xt_m60 import M60Adapter, car_connector_down_to_rig, snapshot_frame, write_frame


def frame(**changes):
    values = dict(width=2, height=1, frame_id=65535, hasPointcloud=True,
                  points=[SimpleNamespace(x=1., y=2., z=3., intensity=4.),
                          SimpleNamespace(x=float('nan'), y=float('nan'),
                                          z=float('nan'), intensity=0.)],
                  distData=[3742, 964001], rawdistData=[3742, 964001],
                  amplData=[80, 65535], frameData=b'\x7e\xff\xaa\x55' +
                  struct.pack('<I', 8) + b'12345678' + b'\xff\x7e\x55\xaa',
                  frame_version=3, timeStampS=12, timeStampNS=345000000,
                  timeStampType=0, timeStampState=0, temperature=3800,
                  vcseltemperature=4200, frame_label='synthetic')
    values.update(changes)
    return SimpleNamespace(**values)


class SnapshotTests(unittest.TestCase):
    def test_separate_integer_clocks_and_invalid_points_are_preserved(self):
        f = frame()
        result = snapshot_frame(f, 123456789012345678)
        self.assertEqual(result['t_host_ns'], 123456789012345678)
        self.assertEqual(result['t_device_ns'], 12345000000)
        self.assertEqual(result['valid_point_count'], 1)
        self.assertEqual(result['device_timestamp_state'], 0)
        self.assertEqual(result['ranges_mm'][1], 964001)
        self.assertTrue(np.isnan(result['points'][1, 2]))
        f.distData[0] = 99
        f.points[0].x = 99
        self.assertEqual(result['ranges_mm'][0], 3742)
        self.assertEqual(result['points'][0, 0], 1)

    def test_reject_inconsistent_frames(self):
        for change in (dict(width=0), dict(points=[]), dict(distData=[]),
                       dict(timeStampNS=1000000000), dict(hasPointcloud=False),
                       dict(frame_version=2), dict(frameData=b'bad')):
            with self.subTest(change=change), self.assertRaises(ValueError):
                snapshot_frame(frame(**change), 0)

    def test_lossless_files_and_no_overwrite(self):
        snapshot = snapshot_frame(frame(), 9)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            paths = write_frame(snapshot, root, '000001')
            self.assertEqual(set(paths), {'raw_path', 'pointcloud_path', 'range_path'})
            self.assertEqual((root / paths['raw_path']).read_bytes(),
                             struct.pack('<I', 3) + snapshot['raw_frame_bytes'])
            pcd = (root / paths['pointcloud_path']).read_bytes()
            header, payload = pcd.split(b'DATA binary\n', 1)
            self.assertIn(b'WIDTH 2\nHEIGHT 1\n', header)
            np.testing.assert_array_equal(np.frombuffer(payload, dtype='<f4').reshape(2, 4),
                                          snapshot['points'])
            with np.load(root / paths['range_path']) as ranges:
                np.testing.assert_array_equal(ranges['ranges_mm'], [[3742, 964001]])
                np.testing.assert_array_equal(ranges['valid_range'], [[True, False]])
            with self.assertRaises(FileExistsError):
                write_frame(snapshot, root, '000001')

    def test_path_stem_is_local(self):
        for stem in ('../escape', 'a/b', 'a\\b', ''):
            with self.subTest(stem=stem), self.assertRaises(ValueError):
                write_frame(snapshot_frame(frame(), 0), '.', stem)


class CallbackTests(unittest.TestCase):
    def adapter(self, on_frame):
        # Exercise the real callback boundary independently from native threads.
        adapter = M60Adapter.__new__(M60Adapter)
        adapter.clock_ns = lambda: 101
        adapter._closing, adapter.error, adapter._callbacks = False, None, 0
        adapter.on_frame, adapter.on_event = on_frame, None
        return adapter

    def test_callback_timestamps_before_snapshot_delivery(self):
        records = []
        adapter = self.adapter(records.append)
        adapter._frame_callback(frame())
        self.assertEqual(records[0]['t_host_ns'], 101)
        self.assertEqual(adapter._callbacks, 1)

    def test_callback_validation_and_consumer_errors_are_visible(self):
        adapter = self.adapter(lambda _: None)
        adapter._frame_callback(frame(points=[]))
        self.assertIn('ValueError', adapter.error)
        adapter = self.adapter(lambda _: (_ for _ in ()).throw(BufferError('queue full')))
        adapter._frame_callback(frame())
        self.assertIn('queue full', adapter.error)
        self.assertEqual(adapter._callbacks, 0)

    def test_car_connector_down_to_rig_negates_only_z_without_mutating_input(self):
        raw = np.array([[1.0, 2.0, -3.0, 40.0], [0.5, -1.5, 2.5, 80.0]], dtype='<f4')
        converted = car_connector_down_to_rig(raw)
        np.testing.assert_array_equal(converted, np.array([[1.0, 2.0, 3.0, 40.0], [0.5, -1.5, -2.5, 80.0]], dtype='<f4'))
        np.testing.assert_array_equal(raw[:, 2], np.array([-3.0, 2.5], dtype='<f4'))

    def test_start_selects_car_coordinate_mode(self):
        calls = []

        class FakeSdk:
            def __init__(self, *_): pass
            def setCallback(self, *_): pass
            def setConnectIpaddress(self, ip): calls.append(('ip', ip)); return True
            def clearAllSdkFilter(self): calls.append(('clear_filters',))
            def setTransMirror(self, h, v): calls.append(('mirror', h, v))
            def setPointsCornerCut(self, flag): calls.append(('corner_cut', flag))
            def setSdkCloudCoordType(self, mode): calls.append(('coord', mode))
            def startup(self): pass
            def isconnect(self): return True
            def stop(self): pass
            def getDevInfo(self): return True, SimpleNamespace(sn='test')
            def getDevConfig(self): return True, SimpleNamespace(fps=10)
            def getLensCalidata(self): return True, SimpleNamespace()
            def start(self, image_type, single): calls.append(('start', image_type, single)); return True

        fake_module = SimpleNamespace(
            XtSdk=FakeSdk,
            ClOUDCOORD_TYPE=SimpleNamespace(ClOUDCOORD_CAR='CAR', ClOUDCOORD_CAMERA='CAMERA'),
            ImageType=SimpleNamespace(IMG_POINTCLOUDAMP='POINTCLOUDAMP'),
        )
        with tempfile.TemporaryDirectory() as temporary:
            adapter = M60Adapter('192.168.0.101', lambda _: None, lambda: 0, sdk_module=fake_module, log_dir=temporary)
            adapter.start()
            self.assertIn(('coord', 'CAR'), calls)
            self.assertIn(('mirror', False, False), calls)
            self.assertEqual(adapter.metadata['coordinate_mode'], 'car')
            self.assertFalse(adapter.metadata['axis_transform_applied_on_disk'])


if __name__ == '__main__':
    unittest.main()

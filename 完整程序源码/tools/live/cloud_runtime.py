#!/usr/bin/env python3
"""Collect aligned GLIM clouds independently of pose monitoring."""
import json
from pathlib import Path
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

from cloud.voxel_map import decode_xyz, VoxelMap
from ros_runtime import atomic_binary, atomic_json

WORK = Path('/work')


class CloudMonitor(Node):
    def __init__(self):
        super().__init__('iire_cloud_monitor')
        settings = json.loads((WORK / 'session.json').read_text())
        self.map_mode = settings.get('cloud_mode', 'full')
        self.map_limit = None if self.map_mode == 'full' else 80000
        self.mapping = VoxelMap(voxel_size=.1, max_points=self.map_limit, max_frame_points=6000)
        self.frames = self.revision = 0
        self.stamp_ns = self.source_frame = None
        self.error = None
        self.dirty = False
        self.origin = None
        self.first_stamp_ns = None
        self.history_limit = settings.get('history_limit', 300)
        self.history = []
        (WORK / 'history').mkdir(exist_ok=True)
        self.create_subscription(PointCloud2, '/glim_ros/aligned_points_corrected', self.on_cloud, 50)
        self.create_timer(1., self.export)

    def on_cloud(self, message):
        try:
            fields = [(field.name, field.offset, field.datatype, field.count) for field in message.fields]
            points = decode_xyz(message.data, message.width, message.height, message.point_step,
                                message.row_step, fields, message.is_bigendian)
            self.mapping.add(points)
            self.frames += 1
            self.stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            self.source_frame = message.header.frame_id
            self.dirty = True
        except Exception as error:
            self.error = f'{type(error).__name__}: {error}'
            self.dirty = True

    def export(self):
        if not self.dirty:
            return
        # Use exactly the path monitor's origin even if topic discovery differs.
        if self.origin is None:
            try:
                status = json.loads((WORK / 'status.json').read_text())
                first = status.get('origin_xyz')
                if first is None:
                    return
                self.origin = first
                self.first_stamp_ns = status['first_stamp_ns']
            except (FileNotFoundError, json.JSONDecodeError, PermissionError):
                return
        points, current = self.mapping.snapshot()
        self.revision += 1
        payload = struct.pack('<4sIII', b'IIC1', self.revision, len(points), len(current))
        payload += points.tobytes() + current.tobytes()
        atomic_binary(WORK / 'cloud.bin', payload)
        relative_file = f'history/cloud_{self.revision:08d}.bin'
        atomic_binary(WORK / relative_file, payload)
        self.history.append({
            'id': self.revision, 't_s': (self.stamp_ns - self.first_stamp_ns) / 1e9,
            'stamp_ns': str(self.stamp_ns), 'map_count': len(points), 'current_count': len(current),
            'received_frames': self.frames, 'binary_file': relative_file,
            'map_mode': self.map_mode, 'max_map_points': self.map_limit, 'voxel_size_m': .1})
        expired = []
        while len(self.history) > self.history_limit:
            expired.append(self.history.pop(0))
        atomic_json(WORK / 'history.json', {
            'version': 1, 'origin': self.origin, 'retained_limit': self.history_limit,
            'sample_period_s': 1., 'truncated': self.history[0]['id'] > 1,
            'entries': self.history})
        for entry in expired:
            (WORK / entry['binary_file']).unlink(missing_ok=True)
        atomic_json(WORK / 'cloud_status.json', {
            'revision': self.revision, 'map_count': len(points), 'current_count': len(current),
            'received_frames': self.frames, 'last_stamp_ns': self.stamp_ns,
            'source_topic': '/glim_ros/aligned_points_corrected',
            # Aligned points and odom_corrected use T_world_sensor/T_world_imu.
            # Global mapping is disabled, so their numeric coordinate reference agrees.
            'source_frame_id': self.source_frame, 'coordinate_frame': 'odom',
            'global_mapping_enabled': False, 'origin': self.origin, 'voxel_size_m': .1,
            'map_mode': self.map_mode, 'max_map_points': self.map_limit, 'max_current_points': 6000,
            'bounds_min': points.min(axis=0).tolist() if len(points) else [0., 0., 0.],
            'bounds_max': points.max(axis=0).tolist() if len(points) else [0., 0., 0.],
            'error': self.error, 'binary_file': 'cloud.bin'})
        self.dirty = False


def main():
    rclpy.init()
    node = CloudMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.export()
        points, _ = node.mapping.snapshot()
        # Export the displayed voxel map for common point-cloud applications.
        header = ('ply\nformat binary_little_endian 1.0\n'
                  f'comment GLIM online odom; provisional calibration; voxel 0.1m; mode {node.map_mode}\n'
                  f'element vertex {len(points)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
        atomic_binary(WORK / 'cloud_display.ply', header.encode('ascii') + points.tobytes())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

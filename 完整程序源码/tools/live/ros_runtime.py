#!/usr/bin/env python3
"""ROS 2 online GLIM session, path publisher and acquisition bridge."""
import argparse
from array import array
from collections import deque
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import Imu, PointCloud2, PointField
from rosbag2_interfaces.srv import Resume


WORK = Path('/work')


def atomic_json(path, value):
    temporary = path.with_suffix('.pending')
    temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False), encoding='utf-8')
    for attempt in range(4):
        try:
            temporary.replace(path)
            return
        except PermissionError:
            if attempt == 3:
                raise
            time.sleep(.01)


def atomic_binary(path, data):
    temporary = path.with_suffix('.pending')
    temporary.write_bytes(data)
    for attempt in range(4):
        try:
            temporary.replace(path)
            return
        except PermissionError:
            if attempt == 3:
                raise
            time.sleep(.01)


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    lower = int(index)
    upper = min(lower + 1, len(ordered) - 1)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (index - lower)


class PathMonitor(Node):
    def __init__(self, settings):
        super().__init__('iire_path_monitor', parameter_overrides=[
            Parameter('use_sim_time', value=settings['mode'] == 'replay')])
        self.settings = settings
        self.arrival_delta_ns = 0
        self.state = 'starting'
        self.error = None
        self.started = time.monotonic()
        self.last_status = 0.
        self.source_started = None
        self.source_finished = None
        self.input_counts = {'imu': 0, 'points': 0}
        self.first_imu_ns = self.last_imu_ns = None
        self.last_points_ns = None
        self.first_stamp_ns = self.last_stamp_ns = None
        self.first_position = None
        self.frame_id = None
        self.pose_count = self.duplicate_poses = self.rewound_poses = 0
        self.latencies = deque(maxlen=10000)
        self.processing_latencies = deque(maxlen=10000)
        self.matched_input_poses = 0
        self.point_arrivals = {}
        self.arrivals = deque(maxlen=101)
        self.poses = deque(maxlen=5000)
        self.stop = threading.Event()
        self.input_finished = threading.Event()
        self.publisher = self.create_publisher(RosPath, '/iire/path', 1)
        # /odom is emitted before scan matching; use the fused estimate after optimization.
        self.create_subscription(Odometry, '/glim_ros/odom_corrected', self.on_odom, 100)
        input_qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/iire/imu', self.on_imu, input_qos)
        self.create_subscription(PointCloud2, '/iire/points', self.on_points, input_qos)
        self.csv_stream = (WORK / 'online_trajectory.csv').open('x', newline='', encoding='utf-8')
        self.csv = csv.writer(self.csv_stream)
        self.csv.writerow(['stamp_ns', 'received_ros_ns', 'received_monotonic_ns', 'latency_ms', 'ros_input_to_pose_ms',
                           'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw'])
        self.tum = (WORK / 'online_trajectory.txt').open('x', encoding='utf-8')
        self.tum.write('# Online GLIM local odometry; provisional calibration; t x y z qx qy qz qw\n')
        self.create_timer(.1, self.publish_path)

    def on_imu(self, message):
        self.input_counts['imu'] += 1
        self.last_imu_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.first_imu_ns is None:
            self.first_imu_ns = self.last_imu_ns

    def on_points(self, message):
        self.input_counts['points'] += 1
        self.last_points_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.point_arrivals[self.last_points_ns] = time.monotonic_ns()
        if len(self.point_arrivals) > 1000:
            del self.point_arrivals[next(iter(self.point_arrivals))]

    def on_odom(self, message):
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            if stamp_ns == self.last_stamp_ns:
                self.duplicate_poses += 1
            else:
                self.rewound_poses += 1
            return
        pose = message.pose.pose
        values = [pose.position.x, pose.position.y, pose.position.z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        if not all(math.isfinite(value) for value in values):
            raise ValueError('GLIM published a nonfinite pose')
        if self.frame_id is not None and self.frame_id != message.header.frame_id:
            raise ValueError('Online odometry reference frame changed within the session')
        self.frame_id = message.header.frame_id
        received_ros = self.get_clock().now().nanoseconds
        received_monotonic = time.monotonic_ns()
        latency_ms = (received_ros - stamp_ns - self.arrival_delta_ns) / 1_000_000
        self.latencies.append(latency_ms)
        # Epoch timestamps pass through GLIM's double seconds (sub-microsecond rounding).
        nearest = min(self.point_arrivals, key=lambda stamp: abs(stamp - stamp_ns), default=None)
        arrived = self.point_arrivals[nearest] if nearest is not None and abs(nearest - stamp_ns) <= 1000 else None
        processing_ms = (received_monotonic - arrived) / 1e6 if arrived is not None else None
        if processing_ms is not None:
            self.processing_latencies.append(processing_ms)
            self.matched_input_poses += 1
        self.arrivals.append(received_monotonic)
        self.csv.writerow([stamp_ns, received_ros, received_monotonic, latency_ms, processing_ms, *values])
        seconds, nanoseconds = divmod(stamp_ns, 1_000_000_000)
        self.tum.write(f'{seconds}.{nanoseconds:09d} ' + ' '.join(f'{value:.9f}' for value in values) + '\n')
        point = PoseStamped()
        point.header = message.header
        point.pose = pose
        self.poses.append(point)
        self.pose_count += 1
        if self.first_stamp_ns is None:
            self.first_stamp_ns = stamp_ns
            self.first_position = values[:3]
        self.last_stamp_ns = stamp_ns

    def publish_path(self):
        if self.poses:
            path = RosPath()
            path.header = self.poses[-1].header
            path.poses = list(self.poses)
            self.publisher.publish(path)

    def status(self):
        frequency = None
        if len(self.arrivals) > 1 and self.arrivals[-1] > self.arrivals[0]:
            frequency = (len(self.arrivals) - 1) * 1e9 / (self.arrivals[-1] - self.arrivals[0])
        origin = self.first_position or [0., 0., 0.]
        path = [[pose.pose.position.x - origin[0], pose.pose.position.y - origin[1],
                 pose.pose.position.z - origin[2]] for pose in self.poses]
        path_times = [(pose.header.stamp.sec * 1_000_000_000 + pose.header.stamp.nanosec - self.first_stamp_ns) / 1e9
                      for pose in self.poses] if self.first_stamp_ns is not None else []
        return {'state': self.state, 'error': self.error, 'mode': self.settings['mode'],
                'source_mode': self.settings['source_mode'],
                'calibration': 'provisional', 'input_counts': dict(self.input_counts),
                'origin_xyz': self.first_position,
                'pose_count': self.pose_count, 'frame_id': self.frame_id,
                'wall_elapsed_s': time.monotonic() - self.started,
                'first_stamp_ns': self.first_stamp_ns, 'last_stamp_ns': self.last_stamp_ns,
                'last_input_points_ns': self.last_points_ns,
                'first_input_imu_ns': self.first_imu_ns, 'last_input_imu_ns': self.last_imu_ns,
                'trajectory_duration_s': (self.last_stamp_ns - self.first_stamp_ns) / 1e9 if self.pose_count else 0.,
                'output_frequency_hz': frequency,
                'latency_clock': 'ROS simulated input clock' if self.settings['mode'] == 'replay' else 'mapped host receive clock',
                'latency_last_ms': self.latencies[-1] if self.latencies else None,
                'latency_p50_ms': percentile(self.latencies, .5),
                'latency_p95_ms': percentile(self.latencies, .95),
                'latency_max_ms': max(self.latencies) if self.latencies else None,
                'ros_input_to_pose_p50_ms': percentile(self.processing_latencies, .5),
                'ros_input_to_pose_p95_ms': percentile(self.processing_latencies, .95),
                'ros_input_to_pose_max_ms': max(self.processing_latencies) if self.processing_latencies else None,
                'matched_input_poses': self.matched_input_poses,
                'latency_retained_sample_limit': 10000,
                'odometry_topic': '/glim_ros/odom_corrected',
                'duplicate_odom_messages': self.duplicate_poses, 'rewound_odom_messages': self.rewound_poses,
                'path_xyz': path, 'path_t_s': path_times, 'path_topic': '/iire/path', 'retained_path_limit': 5000}

    def save_status(self):
        atomic_json(WORK / 'status.json', self.status())
        self.csv_stream.flush()
        self.tum.flush()

    def close(self):
        self.publish_path()
        self.save_status()
        summary = self.status()
        summary.pop('path_xyz')
        summary.pop('path_t_s')
        atomic_json(WORK / 'summary.json', summary)
        self.csv_stream.close()
        self.tum.close()


def receive_bridge(node):
    from protocol.stream import read_packet

    fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
              for index, name in enumerate(['x', 'y', 'z', 'intensity'])]
    imu_pub = node.create_publisher(Imu, '/iire/imu', 1000)
    points_pub = node.create_publisher(PointCloud2, '/iire/points', 10)
    last = {}
    clock_origin = None
    try:
        with socket.socket() as listener:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(('127.0.0.1', node.settings['port']))
            listener.listen(1)
            listener.settimeout(.5)
            deadline = time.monotonic() + 20.
            while imu_pub.get_subscription_count() < 2 or points_pub.get_subscription_count() < 2:
                if node.stop.wait(.05):
                    return
                if time.monotonic() > deadline:
                    raise TimeoutError('GLIM and path monitor did not subscribe to both bridge inputs')
            atomic_json(WORK / 'bridge_ready.json', {'port': node.settings['port'], 'host': '127.0.0.1'})
            while not node.stop.is_set():
                try:
                    connection, _ = listener.accept()
                    break
                except socket.timeout:
                    continue
            else:
                return
            with connection:
                connection.settimeout(10.)
                while not node.stop.is_set():
                    packet = read_packet(connection)
                    if packet is None:
                        break
                    if packet.kind in last and packet.stamp_ns < last[packet.kind]:
                        raise ValueError('Source time rewound within one sensor stream')
                    last[packet.kind] = packet.stamp_ns
                    if clock_origin is None:
                        clock_origin = packet.stamp_ns
                        arrival = node.get_clock().now().nanoseconds
                        ros_origin = arrival
                        reference = 'first packet arrival; transport delay uncalibrated'
                        if node.settings.get('fusion', {}).get('controlled_replay'):
                            # Preserve the source's nanosecond phase for both sensors. A common
                            # whole-second shift also preserves their relative timing.
                            seconds = (arrival - clock_origin + 500_000_000) // 1_000_000_000
                            ros_origin = clock_origin + seconds * 1_000_000_000
                            node.arrival_delta_ns = arrival - ros_origin
                            reference = 'whole-second translation of rebuilt packet time; latency referenced to first arrival'
                        atomic_json(WORK / 'clock_mapping.json', {
                            'host_origin_ns': clock_origin, 'ros_origin_ns': ros_origin,
                            'arrival_ns': arrival, 'arrival_delta_ns': node.arrival_delta_ns,
                            'model': 'ros_origin + original_host_ns - host_origin',
                            'reference': reference})
                    stamp = ros_origin + packet.stamp_ns - clock_origin
                    message = Imu() if packet.kind == 1 else PointCloud2()
                    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                    message.header.frame_id = 'imu' if packet.kind == 1 else 'lidar'
                    if packet.kind == 1:
                        values = struct.unpack('<6d', packet.payload)
                        message.orientation.w = 1.
                        message.orientation_covariance[0] = -1.
                        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = values[:3]
                        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = values[3:]
                        imu_pub.publish(message)
                    else:
                        message.height, message.width = 1, len(packet.payload) // 16
                        message.fields, message.is_bigendian = fields, False
                        message.point_step, message.row_step = 16, len(packet.payload)
                        message.data = array('B', packet.payload)
                        message.is_dense = True
                        points_pub.publish(message)
    except Exception as error:
        node.error = f'Acquisition bridge: {type(error).__name__}: {error}'
    finally:
        node.input_finished.set()


def stop_process(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=90)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=5)


def main():
    settings = json.loads((WORK / 'session.json').read_text())
    rclpy.init()
    node = PathMonitor(settings)
    processes = []
    logs = []
    bridge_thread = None
    success = False

    def launch(arguments, name):
        output = (WORK / name).open('w')
        logs.append(output)
        process = subprocess.Popen(arguments, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    try:
        cloud_worker = launch(['python3', '-B', '/work/code/cloud_runtime.py'], 'cloud.log')
        use_sim = 'true' if settings['mode'] == 'replay' else 'false'
        glim = launch(['ros2', 'run', 'glim_ros', 'glim_rosnode', '--ros-args',
                       '-p', 'config_path:=/work/config', '-p', 'dump_path:=/work/native_dump',
                       '-p', 'use_sim_time:=' + use_sim], 'glim.log')
        deadline = time.monotonic() + 25.
        while True:
            rclpy.spin_once(node, timeout_sec=.05)
            imu_subs = node.get_subscriptions_info_by_topic('/iire/imu')
            if any(item.node_name == 'glim_ros' for item in imu_subs) and node.count_publishers('/glim_ros/odom_corrected'):
                break
            if glim.poll() is not None:
                raise RuntimeError('GLIM exited during startup; see glim.log')
            if time.monotonic() > deadline:
                raise TimeoutError('GLIM input/output topics were not discovered within 25 seconds')
        atomic_json(WORK / 'ready.json', {'odom': '/glim_ros/odom_corrected', 'path': '/iire/path'})
        if settings['mode'] == 'replay':
            source = launch(['ros2', 'bag', 'play', '/work/bag', '--clock', '100', '--rate', '1.0',
                             '--start-paused', '--disable-keyboard-controls'], 'replay.log')
            resume = node.create_client(Resume, '/rosbag2_player/resume')
            deadline = time.monotonic() + 20.
            while not resume.service_is_ready() or not node.count_publishers('/iire/imu') or not node.count_publishers('/iire/points'):
                rclpy.spin_once(node, timeout_sec=.05)
                if source.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Paused bag player did not become ready; see replay.log')
            # Allow DDS endpoint matching before the first IMU sample, including GLIM's reader.
            match_until = time.monotonic() + 1.
            while time.monotonic() < match_until:
                rclpy.spin_once(node, timeout_sec=.05)
            future = resume.call_async(Resume.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
            if not future.done() or future.exception() is not None:
                raise RuntimeError('Could not resume the ready bag player')
            node.destroy_client(resume)
        else:
            source = None
            bridge_thread = threading.Thread(target=receive_bridge, args=(node,), daemon=True)
            bridge_thread.start()
        node.state = 'running'
        node.source_started = time.monotonic()
        finished = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.01)
            now = time.monotonic()
            if now - node.last_status > .5:
                node.save_status()
                node.last_status = now
            if node.error:
                raise RuntimeError(node.error)
            if (WORK / 'source_failure.json').exists():
                raise RuntimeError(json.loads((WORK / 'source_failure.json').read_text())['error'])
            if glim.poll() is not None:
                raise RuntimeError('GLIM exited before the source finished; see glim.log')
            if (WORK / 'stop.request').exists():
                if source:
                    stop_process(source)
                node.stop.set()
                finished = finished or now
            if settings['mode'] == 'replay':
                if settings['seconds'] and now - node.source_started > settings['seconds'] and source.poll() is None:
                    stop_process(source)
                if source.poll() is not None:
                    if source.returncode not in (0, 130, -signal.SIGINT):
                        raise RuntimeError('ROS bag player failed; see replay.log')
                    finished = finished or now
            elif node.input_finished.is_set():
                finished = finished or now
            if finished is not None:
                node.state = 'draining'
                caught_up = node.last_stamp_ns is not None and node.last_points_ns is not None and node.last_stamp_ns >= node.last_points_ns - 200_000_000
                if now - finished > 2. and caught_up:
                    break
                if now - finished > 2. and not node.pose_count and (WORK / 'stop.request').exists():
                    break
                if now - finished > 20.:
                    raise RuntimeError('Online output did not catch up with the final input frame')
        if not node.pose_count and not (WORK / 'stop.request').exists():
            raise RuntimeError('No online poses were produced')
        node.state = 'stopped' if (WORK / 'stop.request').exists() else 'complete'
        success = True
    except Exception as error:
        node.error = f'{type(error).__name__}: {error}'
        node.state = 'failed'
        print(node.error, flush=True)
    finally:
        node.stop.set()
        for process in reversed(processes):
            stop_process(process)
        if bridge_thread:
            bridge_thread.join(timeout=2.)
        node.close()
        node.destroy_node()
        rclpy.shutdown()
        for handle in logs:
            handle.close()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())

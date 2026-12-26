#!/usr/bin/env python3
"""Send source-timestamped H-30 and M60 data to the loopback ROS 2 bridge."""
import argparse
import csv
import importlib.util
import json
import math
import multiprocessing as mp
from pathlib import Path
import queue
import socket
import struct
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
sys.path.insert(0, str(PROJECT / 'tmp/offline_deps'))
sys.path.insert(0, str(HERE.parent))
if __package__:
    from .protocol.stream import encode_packet
else:
    from protocol.stream import encode_packet
from decode_h30 import checksum, decode_payload
from apply_imu_calibration import read_calibration


def apply_imu_calibration_sample(values, calibration):
    """Apply diagonal accelerometer bias/scale and gyroscope bias, preserving gravity."""
    sample = tuple(float(v) for v in values)
    if len(sample) != 6 or not all(math.isfinite(v) for v in sample):
        raise ValueError('IMU sample must contain six finite values')
    if calibration is None:
        return sample
    accel_bias = calibration['accelerometer_bias_m_s2']
    accel_scale = calibration['accelerometer_scale']
    gyro_bias = calibration['gyroscope_bias_rad_s']
    if any(not math.isfinite(float(s)) or float(s) <= 0.0 for s in accel_scale):
        raise ValueError('Accelerometer calibration scale must contain finite positive values')
    accel_fixed = tuple((v - float(b)) / float(s) for v, b, s in zip(sample[:3], accel_bias, accel_scale))
    gyro_fixed = tuple(v - float(b) for v, b in zip(sample[3:], gyro_bias))
    corrected = accel_fixed + gyro_fixed
    if not all(math.isfinite(v) for v in corrected):
        raise ValueError('Corrected IMU sample contains nonfinite values')
    return corrected


def parse_imu_chunk(buffer, data, stamp_ns, imu_calibration=None):
    """Emit complete frames at the receiving chunk's original host timestamp."""
    buffer.extend(data)
    frames = []
    while True:
        start = buffer.find(b'YS')
        if start < 0:
            if buffer[-1:] == b'Y':
                del buffer[:-1]
            else:
                buffer.clear()
            break
        if start:
            del buffer[:start]
        if len(buffer) < 7:
            break
        end = buffer[4] + 7
        if len(buffer) < end:
            break
        if checksum(buffer[2:end-2]) != buffer[end-2:end]:
            del buffer[0]
            continue
        values, _, errors = decode_payload(buffer[5:end-2])
        required = ['ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s']
        if errors or not all(key in values for key in required):
            raise ValueError('H-30 frame lacks valid six-axis data')
        seq = struct.unpack_from('<H', buffer, 2)[0]
        corrected = apply_imu_calibration_sample((values[key] for key in required), imu_calibration)
        frames.append((seq, stamp_ns, struct.pack('<6d', *corrected)))
        del buffer[:end]
    return frames


def check_hardware():
    sdk = PROJECT / 'vendor/xtsdk_py/lib/win32'
    names = ['xintan_sdk.cp312-win_amd64.pyd', 'xtsdk_shared.dll', 'opencv_world460.dll']
    issues = [f'Missing SDK file: {sdk / name}' for name in names if not (sdk / name).is_file()]
    if sys.platform != 'win32' or sys.version_info[:2] != (3, 12) or struct.calcsize('P') != 8:
        issues.append('The M60 SDK requires 64-bit Windows Python 3.12')
    wheel = PROJECT / 'vendor/wheels/pyserial-3.5-py2.py3-none-any.whl'
    if wheel.is_file() and wheel.stat().st_size > 1000:
        sys.path.insert(0, str(wheel))
    if importlib.util.find_spec('serial') is None:
        issues.append('pyserial is missing; install pyserial==3.5 into the sensor Python environment')
    return issues


def imu_worker(pending, errors, stop, directory, port, baud, imu_calibration=None):
    from capture_sync import QpcClock
    wheel = PROJECT / 'vendor/wheels/pyserial-3.5-py2.py3-none-any.whl'
    if wheel.exists():
        sys.path.insert(0, str(wheel))
    try:
        import serial
        calibration = read_calibration(imu_calibration)[0] if imu_calibration is not None else None
        clock = QpcClock()
        buffer = bytearray()
        device = serial.Serial(port=None, baudrate=baud, timeout=.025, dsrdtr=False, rtscts=False)
        device.dtr = device.rts = False
        device.port = port
        device.open()
        with device, \
                (directory / 'imu_raw.bin').open('xb') as raw, \
                (directory / 'imu_chunks.csv').open('x', newline='') as index:
            writer = csv.writer(index)
            writer.writerow(['offset', 'byte_count', 'host_receive_ns'])
            offset = 0
            while not stop.is_set():
                data = device.read(min(65536, max(1, device.in_waiting)))
                stamp = clock.ns()
                if not data:
                    continue
                raw.write(data)
                writer.writerow([offset, len(data), stamp])
                offset += len(data)
                for seq, stamp_ns, payload in parse_imu_chunk(buffer, data, stamp, imu_calibration=calibration):
                    pending.put_nowait((1, seq, stamp_ns, payload, None))
    except Exception as error:
        errors.put('IMU acquisition: ' + repr(error))
        stop.set()


def filter_lidar_points(points, valid_mask, min_intensity=0.0):
    """Filter valid XT-M60 points, apply optional intensity gating with empty-cloud fallback, and transform to rig axes."""
    import numpy as np
    from xt_m60 import car_connector_down_to_rig

    min_intensity = float(min_intensity)
    if not math.isfinite(min_intensity) or min_intensity < 0.0:
        raise ValueError('min_intensity must be finite and nonnegative')
    pts = np.asarray(points, dtype='<f4')
    if pts.ndim != 2 or pts.shape[1] < 4:
        raise ValueError('Expected LiDAR point cloud with shape (N, >=4)')
    base_valid = np.asarray(valid_mask, dtype=bool).reshape(-1).copy()
    if len(base_valid) != len(pts):
        raise ValueError('valid_mask length does not match points length')
    base_valid &= np.isfinite(pts).all(axis=1)
    base_valid &= np.linalg.norm(pts[:, :3], axis=1) > .15
    if not np.any(base_valid):
        raise ValueError('M60 frame has no valid points')
    valid = base_valid
    fallback_used = False
    if min_intensity > 0.0:
        gated = base_valid & (pts[:, 3] >= min_intensity)
        if np.any(gated):
            valid = gated
        else:
            fallback_used = True
    return car_connector_down_to_rig(pts[valid]), fallback_used


def lidar_worker(pending, errors, stop, directory, ip, min_intensity=0.0):
    from capture_sync import QpcClock
    from xt_m60 import M60Adapter
    adapter = None
    try:
        min_intensity = float(min_intensity)
        if not math.isfinite(min_intensity) or min_intensity < 0.0:
            raise ValueError('min_intensity must be finite and nonnegative')
        clock = QpcClock()

        def on_frame(snapshot):
            valid = (snapshot['ranges_mm'] > 0) & (snapshot['ranges_mm'] < 964000)
            filtered, _ = filter_lidar_points(snapshot['points'], valid, min_intensity=min_intensity)
            pending.put_nowait((2, int(snapshot['seq']), int(snapshot['t_host_ns']), filtered.tobytes(), snapshot))

        adapter = M60Adapter(ip, on_frame, clock.ns, log_dir=directory / 'sdk_logs')
        adapter.start()
        while not stop.wait(.05):
            if adapter.error:
                raise RuntimeError(adapter.error)
    except Exception as error:
        errors.put('LiDAR acquisition: ' + repr(error))
        stop.set()
    finally:
        if adapter:
            adapter.close()
            (directory / 'lidar_device_metadata.json').write_text(json.dumps(adapter.metadata, indent=2), encoding='utf-8')


def reconstruct_device_timestamps(rows, ref_host_ns, segments=12, quantile=10.0):
    """Map sensor device clock to the shared host clock using lower-envelope regression."""
    import numpy as np

    if len(rows) < 2:
        raise ValueError('At least two samples are required for device clock reconstruction')
    dev_ns = []
    host_ns = []
    for index, row in enumerate(rows):
        raw_dev = str(row.get('t_device_ns', '')).strip()
        if not raw_dev:
            raise ValueError(f'Row {index} is missing t_device_ns for device clock reconstruction')
        dev_ns.append(int(raw_dev))
        host_ns.append(int(row['t_host_ns']))
    dev_ns = np.asarray(dev_ns, dtype=np.int64)
    host_ns = np.asarray(host_ns, dtype=np.int64)
    if np.any(np.diff(dev_ns) < 0):
        raise ValueError('Device timestamps moved backwards')

    dev_s = (dev_ns - dev_ns[0]) * 1e-9
    host_s = (host_ns - int(ref_host_ns)) * 1e-9
    seg_count = max(2, min(int(segments), len(rows)))
    groups = [group for group in np.array_split(np.arange(len(rows)), seg_count) if len(group) > 0]
    xs = np.array([dev_s[group].mean() for group in groups], dtype=np.float64)
    ys = np.array([dev_s[group].mean() + np.percentile(host_s[group] - dev_s[group], quantile)
                   for group in groups], dtype=np.float64)
    slope, intercept = np.polyfit(xs, ys, 1)
    if not (math.isfinite(slope) and math.isfinite(intercept)) or slope <= 0.0:
        raise ValueError(f'Invalid reconstructed clock parameters: slope={slope}, intercept={intercept}')
    rebuilt_s = slope * dev_s + intercept
    rebuilt_ns = np.rint(int(ref_host_ns) + rebuilt_s * 1e9).astype(np.int64)
    if np.any(np.diff(rebuilt_ns) < 0):
        raise ValueError('Reconstructed timestamps moved backwards')
    env_resid_ms = (ys - (slope * xs + intercept)) * 1000.0
    info = {
        'samples': int(len(rows)),
        'segments': int(len(groups)),
        'quantile': float(quantile),
        'slope': float(slope),
        'clock_drift_ppm': float((slope - 1.0) * 1e6),
        'intercept_s': float(intercept),
        'env_fit_max_err_ms': float(np.max(np.abs(env_resid_ms))),
    }
    return rebuilt_ns.tolist(), info


def recover_lidar_tail(capture, lidar, stamps, fit, imu_end_ns):
    """Extend replay in memory only, using the XT-M60 v3 device clock, never a guessed receive time."""
    def read_device(index):
        raw = (capture / f'raw/lidar/{index:08d}.xbin').read_bytes()
        # This layout has only been checked for 160x60 v3 pointcloud+amplitude.
        if (len(raw) != 43430 or raw[:8] != b'\x03\x00\x00\x00\x7e\xff\xaa\x55'
                or raw[-4:] != b'\xff\x7e\x55\xaa' or struct.unpack_from('<HH', raw, 16) != (160, 60)):
            raise ValueError(f'Unsupported Xbin layout at frame {index}')
        return struct.unpack_from('<H', raw, 14)[0], struct.unpack_from('<Q', raw, -63)[0] * 1_000_000

    for index, row in enumerate(lidar):
        if int(row['frame_index']) != index or read_device(index) != (int(row['seq']), int(row['t_device_ns'])):
            raise ValueError(f'Xbin device fields differ from index at frame {index}')
    recovered = []
    while True:
        index = len(lidar)
        cloud, ranges = f'pointclouds/{index:08d}.pcd', f'ranges/{index:08d}.npz'
        if not (capture / cloud).is_file() or not (capture / ranges).is_file():
            break
        seq, device = read_device(index)
        delta = device - int(lidar[-1]['t_device_ns'])
        if seq != (int(lidar[-1]['seq']) + 1) % 65536 or not 0 < delta <= 200_000_000:
            raise ValueError(f'Discontinuous device tail at frame {index}')
        stamp = stamps[0] + round((device - int(lidar[0]['t_device_ns'])) * fit['slope'])
        if stamp > imu_end_ns:
            break
        lidar.append(dict(seq=seq, frame_index=index, t_device_ns=device, pointcloud_path=cloud, range_path=ranges))
        stamps.append(stamp)
        recovered.append(dict(frame_index=index, seq=seq, t_device_ns=device, rebuilt_ns=stamp))
    return recovered


def replay_events(capture, timestamp_mode='host', imu_time_offset_ms=0.0, imu_csv=None, metadata=None,
                  min_intensity=0.0, imu_calibration=None, recover_tail=False):
    import numpy as np
    min_intensity = float(min_intensity)
    if not math.isfinite(min_intensity) or min_intensity < 0.0:
        raise ValueError('min_intensity must be finite and nonnegative')
    if imu_calibration is not None:
        calibration_path = str(Path(imu_calibration).resolve())
        calibration_params, calibration_sha256 = read_calibration(imu_calibration)
    else:
        calibration_path = None
        calibration_params = None
        calibration_sha256 = None
    imu_path = Path(imu_csv) if imu_csv is not None else (capture / 'imu/decoded.csv')
    with imu_path.open(encoding='utf-8-sig', newline='') as stream:
        imu = list(csv.DictReader(stream))
    with (capture / 'lidar_index.csv').open(encoding='utf-8-sig', newline='') as stream:
        lidar = list(csv.DictReader(stream))
    offset_ns = int(round(float(imu_time_offset_ms) * 1e6))
    if timestamp_mode == 'host':
        if recover_tail:
            raise ValueError('Tail recovery requires device_rebuilt timestamps')
        imu_stamps = [int(row['t_host_ns']) + offset_ns for row in imu]
        lidar_stamps = [int(row['t_host_ns']) for row in lidar]
        clock_info = None
    elif timestamp_mode == 'device_rebuilt':
        if not lidar or not imu:
            raise ValueError('Both IMU and LiDAR streams are required for device_rebuilt mode')
        ref_host_ns = int(lidar[0]['t_host_ns'])
        imu_rebuilt, imu_info = reconstruct_device_timestamps(imu, ref_host_ns)
        lidar_rebuilt, lidar_info = reconstruct_device_timestamps(lidar, ref_host_ns)
        imu_stamps = [stamp + offset_ns for stamp in imu_rebuilt]
        lidar_stamps = lidar_rebuilt
        clock_info = {'ref_host_ns': ref_host_ns, 'imu': imu_info, 'lidar': lidar_info}
        if recover_tail:
            clock_info['device_only_tail'] = recover_lidar_tail(capture, lidar, lidar_stamps, lidar_info, imu_stamps[-1])
    else:
        raise ValueError(f'Unsupported timestamp_mode: {timestamp_mode}')
    if metadata is not None:
        metadata.update({
            'imu_csv': str(imu_path.resolve()),
            'timestamp_mode': timestamp_mode,
            'imu_time_offset_ms': float(imu_time_offset_ms),
            'imu_time_offset_ns': offset_ns,
            'min_intensity': min_intensity,
            'intensity_filter_fallback_frames': 0,
            'imu_calibration': calibration_path,
            'imu_calibration_sha256': calibration_sha256,
            'imu_calibration_parameters': calibration_params,
            'clock_reconstruction': clock_info,
        })
    events = [(stamp, 1, row) for stamp, row in zip(imu_stamps, imu)]
    events += [(stamp, 2, row) for stamp, row in zip(lidar_stamps, lidar)]
    for stamp, kind, row in sorted(events, key=lambda item: (item[0], item[1])):
        if kind == 1:
            keys = ['ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s']
            if row['tlv_valid'] != 'True':
                raise ValueError('Invalid source IMU frame')
            corrected = apply_imu_calibration_sample((float(row[key]) for key in keys), calibration_params)
            payload = struct.pack('<6d', *corrected)
        else:
            path = capture / row['pointcloud_path']
            raw = path.read_bytes()
            marker = b'DATA binary\n'
            start = raw.index(marker) + len(marker)
            if b'FIELDS x y z intensity\n' not in raw[:start]:
                raise ValueError('Unexpected PCD layout')
            points = np.frombuffer(raw, dtype='<f4', offset=start).reshape(-1, 4)
            with np.load(capture / row['range_path']) as ranges:
                valid = ranges['valid_range'].reshape(-1).astype(bool)
            filtered, fallback_used = filter_lidar_points(points, valid, min_intensity=min_intensity)
            if fallback_used and metadata is not None:
                metadata['intensity_filter_fallback_frames'] = int(metadata.get('intensity_filter_fallback_frames', 0)) + 1
            payload = filtered.tobytes()
        yield kind, int(row['seq']), stamp, payload, None


def send(args):
    if args.mode == 'hardware':
        issues = check_hardware()
        if issues:
            raise RuntimeError('\n'.join(issues))
    if args.imu_calibration is not None:
        calibration_path = str(args.imu_calibration.resolve())
        calibration_params, calibration_sha256 = read_calibration(args.imu_calibration)
    else:
        calibration_path = None
        calibration_params = None
        calibration_sha256 = None
    args.record_dir.mkdir(parents=True, exist_ok=False)
    raw_dir = args.raw_data_dir if (args.mode == 'hardware' and args.raw_data_dir is not None) else args.record_dir
    if raw_dir != args.record_dir:
        raw_dir.mkdir(parents=True, exist_ok=False)
    counts = {'imu': 0, 'points': 0}
    workers = []
    stop = mp.Event()
    errors = mp.Queue()
    recording = queue.Queue(maxsize=32)
    record_errors = []

    def record_frames():
        try:
            from xt_m60 import write_frame
            with (raw_dir / 'lidar_index.csv').open('x', newline='') as index_stream:
                writer = csv.writer(index_stream)
                writer.writerow(['seq', 't_host_ns', 't_device_ns', 'width', 'height',
                                 'raw_path', 'pointcloud_path', 'range_path'])
                index = 0
                while True:
                    snapshot = recording.get()
                    if snapshot is None:
                        return
                    paths = write_frame(snapshot, raw_dir, f'{index:08d}')
                    writer.writerow([snapshot[key] for key in ['seq', 't_host_ns', 't_device_ns', 'width', 'height']]
                                    + [paths[key] for key in ['raw_path', 'pointcloud_path', 'range_path']])
                    index_stream.flush()
                    index += 1
        except Exception as error:
            record_errors.append(repr(error))
            stop.set()

    record_thread = None
    failure = None
    replay_metadata = {}
    started = time.monotonic()
    try:
        with socket.create_connection((args.host, args.port), timeout=10.) as connection, \
                (args.record_dir / 'sent_packets.bin').open('xb') as archive:
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            if args.mode == 'replay':
                events = replay_events(
                    args.capture,
                    timestamp_mode=args.timestamp_mode,
                    imu_time_offset_ms=args.imu_time_offset_ms,
                    imu_csv=args.imu_csv,
                    metadata=replay_metadata,
                    recover_tail=args.recover_lidar_tail,
                    min_intensity=args.min_intensity,
                    imu_calibration=args.imu_calibration,
                )
            else:
                pending = mp.Queue(maxsize=256)
                specifications = [(imu_worker, (args.imu_port, args.baud, args.imu_calibration)),
                                  (lidar_worker, (args.lidar_ip, args.min_intensity))]
                for target, extra in specifications:
                    worker = mp.Process(target=target, args=(pending, errors, stop, raw_dir, *extra))
                    worker.start()
                    workers.append(worker)
                record_thread = threading.Thread(target=record_frames, daemon=True)
                record_thread.start()

                def hardware_events():
                    while not stop.is_set():
                        if args.stop_file is not None and args.stop_file.exists():
                            return
                        if args.seconds and time.monotonic() - started >= args.seconds:
                            return
                        try:
                            yield pending.get(timeout=.2)
                        except queue.Empty:
                            continue
                events = hardware_events()
            first_stamp = None
            for kind, seq, stamp, payload, snapshot in events:
                if args.stop_file is not None and args.stop_file.exists():
                    break
                if args.mode == 'replay':
                    if first_stamp is None:
                        first_stamp = stamp
                        started = time.monotonic()
                    elapsed = (stamp - first_stamp) / 1e9
                    if args.seconds and elapsed > args.seconds:
                        break
                    wait = started + elapsed - time.monotonic()
                    if wait > 0:
                        time.sleep(wait)
                packet = encode_packet(kind, seq, stamp, payload)
                connection.sendall(packet)
                archive.write(packet)
                counts['imu' if kind == 1 else 'points'] += 1
                if snapshot is not None:
                    recording.put_nowait(snapshot)
            connection.shutdown(socket.SHUT_WR)
    except BaseException as error:
        failure = f'{type(error).__name__}: {error}'
    finally:
        stop.set()
        for worker in workers:
            worker.join(timeout=5.)
            if worker.is_alive():
                worker.terminate()
                worker.join()
                failure = failure or 'Acquisition worker exceeded shutdown timeout'
        if record_thread:
            try:
                recording.put(None, timeout=3.)
            except queue.Full:
                failure = failure or 'LiDAR recorder stopped with a full queue'
            record_thread.join(timeout=10.)
            if record_thread.is_alive():
                failure = failure or 'LiDAR recorder exceeded shutdown timeout'
        while True:
            try:
                worker_error = errors.get_nowait()
                failure = f'{worker_error}; {failure}' if failure else str(worker_error)
            except queue.Empty:
                break
        for worker in workers:
            if worker.exitcode:
                failure = failure or f'Acquisition worker failed: exit {worker.exitcode}'
        if record_errors:
            failure = failure or record_errors[0]
        timestamp_ref = ('original host receive time preserved in each packet'
                         if args.mode != 'replay' or args.timestamp_mode == 'host'
                         else 'lower-envelope device clock reconstruction on shared host axis')
        summary = {'mode': args.mode, 'counts': counts, 'error': failure,
                   'wall_elapsed_s': time.monotonic() - started,
                   'lidar_axis_transform': 'car_connector_down_to_rig: (x, y, -z)',
                   'min_intensity': float(args.min_intensity),
                   'imu_calibration': calibration_path,
                   'imu_calibration_sha256': calibration_sha256,
                   'imu_calibration_parameters': calibration_params,
                   'timestamp_reference': timestamp_ref,
                   'clock_mapping_performed_in_ros_bridge': True}
        if args.mode == 'replay' and replay_metadata:
            summary['replay_timestamp_config'] = replay_metadata
        if args.mode == 'hardware':
            summary['raw_data_dir'] = str(raw_dir.resolve())
        (args.record_dir / 'sender_summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        print(json.dumps(summary), flush=True)
    return 1 if failure else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['replay', 'hardware', 'check'])
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=9876)
    parser.add_argument('--seconds', type=float, default=0.)
    parser.add_argument('--capture', type=Path)
    parser.add_argument('--record-dir', type=Path)
    parser.add_argument('--raw-data-dir', type=Path,
                        help='Directory for raw hardware capture files (defaults to --record-dir)')
    parser.add_argument('--stop-file', type=Path)
    parser.add_argument('--imu-port', default='COM5')
    parser.add_argument('--baud', type=int, default=460800)
    parser.add_argument('--lidar-ip', default='192.168.0.101')
    parser.add_argument('--timestamp-mode', choices=['host', 'device_rebuilt'], default='host',
                        help='Replay timestamp source: host receive time or device-clock lower-envelope reconstruction')
    parser.add_argument('--imu-time-offset-ms', type=float, default=0.0,
                        help='Constant offset in milliseconds added once to replay IMU timestamps')
    parser.add_argument('--recover-lidar-tail', action='store_true')
    parser.add_argument('--imu-csv', type=Path, default=None,
                        help='Optional decoded IMU CSV path overriding <capture>/imu/decoded.csv during replay')
    parser.add_argument('--min-intensity', type=float, default=0.0,
                        help='Optional minimum LiDAR point intensity to retain (0.0 disables filtering)')
    parser.add_argument('--imu-calibration', type=Path, default=None,
                        help='Optional imu-six-face calibration JSON applied to 6-axis IMU samples')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds must be finite and nonnegative')
    if not math.isfinite(args.imu_time_offset_ms):
        parser.error('--imu-time-offset-ms must be finite')
    if not math.isfinite(args.min_intensity) or args.min_intensity < 0:
        parser.error('--min-intensity must be finite and nonnegative')
    if args.mode == 'check':
        issues = check_hardware()
        print(json.dumps({'hardware_dependencies_ready': not issues, 'issues': issues}, ensure_ascii=False))
        return int(bool(issues))
    if args.record_dir is None:
        parser.error('--record-dir is required')
    if args.mode == 'replay' and args.capture is None:
        parser.error('--capture is required for replay')
    try:
        return send(args)
    except Exception as error:
        print(f'{type(error).__name__}: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    mp.freeze_support()
    raise SystemExit(main())

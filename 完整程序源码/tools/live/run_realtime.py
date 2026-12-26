#!/usr/bin/env python3
"""Start online GLIM replay/live acquisition from Windows with a local path viewer."""
import argparse
from datetime import datetime
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import threading
import time
from urllib.parse import urlsplit

if __package__:
    from . import fusion_runtime
    from .viewer_assets import ASSETS, copy_viewer
else:
    import fusion_runtime
    from viewer_assets import ASSETS, copy_viewer

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
WORKSPACE = PROJECT.parent
DEFAULT_RESULTS_DIR = PROJECT / 'results'
DEFAULT_RAW_DATA_ROOT = PROJECT / 'data'
DEFAULT_RUNTIME = '/var/tmp/iire-glim-rootfs-c94b84fe0eb2'


def _prefer_project_path(project_rel, workspace_rel, required_file=None):
    project_path = PROJECT / project_rel
    if required_file is None:
        if project_path.exists():
            return project_path
    elif (project_path / required_file).is_file():
        return project_path
    return WORKSPACE / workspace_rel


DEFAULT_BAG = _prefer_project_path(
    'tmp/offline_glim/experiment/rosbag2_host_receive',
    'tmp/offline_glim/experiment/rosbag2_host_receive',
    required_file='metadata.yaml',
)
DEFAULT_CONFIG = PROJECT / 'config/glim_cpu'
DEFAULT_CAPTURE = _prefer_project_path(
    'data/20261026_step3_motion04',
    '20261026_step3_motion04/20261026_step3_motion04',
    required_file='imu/decoded.csv',
)
LEGACY_PYTHON = Path.home() / '.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'


def sensor_python(args):
    if args.sensor_python is not None:
        if not args.sensor_python.is_file():
            raise FileNotFoundError(args.sensor_python)
        return str(args.sensor_python.resolve())
    return str(LEGACY_PYTHON) if LEGACY_PYTHON.is_file() else sys.executable


class QuietHandler(SimpleHTTPRequestHandler):
    def translate_path(self, path):
        # Serve the current UI for old recordings without replacing the archived files.
        name = urlsplit(path).path.removeprefix('/') or 'index.html'
        if name in ASSETS:
            return str(ASSETS[name])
        return super().translate_path(path)

    def log_message(self, *args):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def copyfile(self, source, outputfile):
        try:
            super().copyfile(source, outputfile)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            # Scrubbing cancels obsolete point-cloud downloads by design.
            pass


def linux_path(path):
    path = Path(path).resolve()
    if not path.drive or len(path.drive) != 2:
        raise ValueError('The WSL launcher requires an absolute local Windows drive path')
    return '/mnt/' + path.drive[0].lower() + path.as_posix()[2:]


def prepare(output, args, raw_data_dir=None):
    if output.exists():
        raise FileExistsError(f'Output directory already exists: {output}')
    if raw_data_dir is not None and raw_data_dir.exists():
        raise FileExistsError(f'Raw data directory already exists: {raw_data_dir}')
    config_source = args.config.resolve()
    if not (config_source / 'config.json').is_file():
        raise FileNotFoundError(f'GLIM base configuration not found: {config_source}')
    if args.mode == 'replay' and not (args.bag / 'metadata.yaml').is_file():
        raise FileNotFoundError(f'ROS 2 bag metadata not found: {args.bag}')
    if args.imu_calibration is not None and not args.imu_calibration.is_file():
        raise FileNotFoundError(f'IMU calibration JSON not found: {args.imu_calibration}')
    output.mkdir(parents=True)
    shutil.copytree(config_source, output / 'config')
    code = output / 'code'
    code.mkdir()
    fusion = fusion_runtime.prepare_overlay(args, code, linux_path)
    (code / 'protocol').mkdir()
    (code / 'cloud').mkdir()
    for name in ['ros_runtime.py', 'cloud_runtime.py', 'sender.py']:
        shutil.copy2(HERE / name, code / name)
    shutil.copy2(HERE / 'protocol/stream.py', code / 'protocol/stream.py')
    shutil.copy2(HERE / 'cloud/voxel_map.py', code / 'cloud/voxel_map.py')
    copy_viewer(output)
    (output / 'bag').mkdir()
    (output / 'ros_logs').mkdir()
    ros_config_path = output / 'config/config_ros.json'
    ros_config = json.loads(ros_config_path.read_text(encoding='utf-8'))
    if fusion and 'B' in fusion['modules']:
        ros_config['glim_ros']['keep_raw_points'] = True
    ros_config['glim_ros'].update({
        'imu_topic': '/iire/imu', 'points_topic': '/iire/points',
        'enable_local_mapping': bool(args.enable_global_mapping),
        'enable_global_mapping': bool(args.enable_global_mapping),
        'extension_modules': ['librviz_viewer.so'],
        'imu_frame_id': 'imu', 'lidar_frame_id': 'lidar', 'base_frame_id': 'imu',
        'acc_scale': 1.0, 'ang_scale': 1.0})
    ros_config_path.write_text(json.dumps(ros_config, indent=2), encoding='utf-8')
    sensor_path = output / 'config/config_sensors.json'
    sensor_config = json.loads(sensor_path.read_text(encoding='utf-8'))
    sensors = sensor_config['sensors']
    sensors['global_shutter_lidar'] = True
    sensor_path.write_text(json.dumps(sensor_config, indent=2), encoding='utf-8')
    settings = {'mode': 'replay' if args.mode == 'replay' else 'bridge', 'source_mode': args.mode,
                'seconds': args.seconds, 'port': args.port,
                'calibration_status': 'extrinsic_from_glim_sensor_config' if 'T_lidar_imu' in sensors else 'extrinsic_unspecified',
                'T_lidar_imu': sensors.get('T_lidar_imu'),
                'lidar_axis_transform': 'car_connector_down_to_rig: (x, y, -z)',
                'base_configuration': str(config_source), 'bag': str(args.bag.resolve()),
                'original_input': str(args.capture.resolve()),
                'imu_csv': str(args.imu_csv.resolve()) if args.imu_csv is not None else None,
                'imu_calibration': str(args.imu_calibration.resolve()) if args.imu_calibration is not None else None,
                'timestamp_mode': args.timestamp_mode,
                'recover_lidar_tail': args.recover_lidar_tail,
                'imu_time_offset_ms': float(args.imu_time_offset_ms),
                'min_intensity': float(args.min_intensity),
                'enable_global_mapping': bool(args.enable_global_mapping),
                'raw_data_dir': str(raw_data_dir) if raw_data_dir is not None else None,
                'path_topic': '/iire/path',
                'cloud_topic': '/glim_ros/aligned_points_corrected',
                'cloud_voxel_m': .1, 'cloud_mode': args.cloud_mode,
                'cloud_max_points': None if args.cloud_mode == 'full' else 80000,
                'history_limit': args.history_limit}
    if fusion:
        settings['fusion'] = fusion
    (output / 'session.json').write_text(json.dumps(settings, indent=2), encoding='utf-8')


def verify_counts(output, args):
    """Compare observed ROS inputs with the completed sender or complete bag."""
    summary_path = output / 'summary.json'
    if not summary_path.is_file():
        return False
    summary = json.loads(summary_path.read_text(encoding='utf-8'))
    expected = None
    if args.mode != 'replay':
        sender_summary = output / 'acquisition/sender_summary.json'
        if sender_summary.is_file():
            sent = json.loads(sender_summary.read_text(encoding='utf-8'))
            expected = sent['counts']
    elif not args.seconds and not (output / 'stop.request').exists():
        databases = list(args.bag.glob('*.db3'))
        if len(databases) == 1:
            with sqlite3.connect(databases[0].resolve().as_uri() + '?mode=ro', uri=True) as database:
                rows = database.execute('SELECT topics.name, count(*) FROM messages JOIN topics ON topics.id = messages.topic_id GROUP BY topics.name')
                counts = dict(rows)
            expected = {'imu': counts['/iire/imu'], 'points': counts['/iire/points']}
    passed = summary['state'] in ('complete', 'stopped') and (expected is None or expected == summary['input_counts'])
    result = {'passed': passed, 'expected_source_counts': expected,
              'observed_ros_counts': summary['input_counts'],
              'count_check_scope': 'ROS monitor input subscriptions; GLIM internal IMU count is not instrumented'}
    (output / 'input_verification.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    return passed


def serve(output, port=0):
    handler = partial(QuietHandler, directory=str(output))
    server = ThreadingHTTPServer(('127.0.0.1', port), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f'http://127.0.0.1:{server.server_port}/'
    (output / 'viewer_url.txt').write_text(url, encoding='utf-8')
    print('VIEWER_URL=' + url, flush=True)
    return server


def export_figures(output, python=None):
    plotter = PROJECT / 'tools/offline/plot_trajectory.py'
    poses = output / 'online_trajectory.txt'
    if not plotter.exists() or not poses.exists():
        return
    python = python or (str(LEGACY_PYTHON) if LEGACY_PYTHON.is_file() else sys.executable)
    command = [python, '-B', str(plotter), '--trajectory', str(poses),
               '--output-dir', str(output / 'figures'), '--label', 'LiDAR + IMU']
    result = subprocess.run(command, capture_output=True, text=True)
    (output / 'figure_export.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    if result.returncode:
        print('Figure export failed; online CSV/TUM and viewer data are available. See figure_export.log.', flush=True)


def default_output_dir(mode, stamp=None):
    stamp = stamp or datetime.now().strftime('%Y%m%d_%H%M%S')
    return DEFAULT_RESULTS_DIR / f'live_{stamp}_{mode}'


def default_raw_data_dir(stamp=None):
    stamp = stamp or datetime.now().strftime('%Y%m%d_%H%M%S')
    return DEFAULT_RAW_DATA_ROOT / f'{stamp}_live'


def run(args):
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    output = args.output.resolve() if args.output else default_output_dir(args.mode, stamp)
    raw_data_dir = None
    if args.mode == 'live':
        raw_data_dir = args.raw_data_dir.resolve() if args.raw_data_dir else default_raw_data_dir(stamp)
    if args.mode == 'stop':
        if not (output / 'session.json').is_file():
            raise FileNotFoundError('Select a running output directory with --output')
        (output / 'stop.request').touch()
        print('Stop requested: ' + str(output), flush=True)
        return 0
    if args.mode == 'serve':
        if not (output / 'status.json').is_file():
            raise FileNotFoundError('Select a completed or running output directory with --output')
        server = serve(output, args.viewer_port)
        try:
            while True:
                time.sleep(1.)
        except KeyboardInterrupt:
            return 0
        finally:
            server.shutdown()
    if args.mode == 'live':
        python = sensor_python(args)
        preflight = subprocess.run([python, '-B', str(HERE / 'sender.py'), 'check'])
        if preflight.returncode:
            raise RuntimeError('Sensor dependencies are incomplete; see the preflight details above')
    prepare(output, args, raw_data_dir=raw_data_dir)
    server = serve(output, args.viewer_port)
    print('RESULT_DIRECTORY=' + str(output), flush=True)
    if raw_data_dir is not None:
        print('RAW_DATA_DIRECTORY=' + str(raw_data_dir), flush=True)
    command = ['wsl.exe', '-d', args.distro, '--exec', 'bash', linux_path(HERE / 'runtime.sh'),
               linux_path(output), linux_path(args.bag) if args.mode == 'replay' else '-', args.rootfs]
    if args.ablation_group is not None or args.fusion_modules:
        command.extend([args.fusion_modules or 'none', str(args.fusion_seed), args.a_mode])
        if args.loop_gate:
            command.append(args.loop_gate)
    sender = process = sender_log = None
    try:
        with (output / 'runtime.log').open('w', encoding='utf-8') as log:
            process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                       creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
            last_progress = 0.
            while process.poll() is None:
                if args.mode != 'replay' and sender is None and (output / 'bridge_ready.json').is_file():
                    python = sensor_python(args)
                    sender_mode = 'hardware' if args.mode == 'live' else 'replay'
                    sender_command = [python, '-B', str(HERE / 'sender.py'), sender_mode,
                        '--host', '127.0.0.1', '--port', str(args.port), '--seconds', str(args.seconds),
                        '--capture', str(args.capture), '--imu-port', args.imu_port,
                        '--baud', str(args.baud), '--lidar-ip', args.lidar_ip,
                        '--timestamp-mode', args.timestamp_mode,
                        '--imu-time-offset-ms', str(args.imu_time_offset_ms),
                        '--min-intensity', str(args.min_intensity),
                        '--record-dir', str(output / 'acquisition')]
                    if args.imu_csv is not None:
                        sender_command += ['--imu-csv', str(args.imu_csv)]
                    if args.recover_lidar_tail:
                        sender_command.append('--recover-lidar-tail')
                    if args.imu_calibration is not None:
                        sender_command += ['--imu-calibration', str(args.imu_calibration.resolve())]
                    if raw_data_dir is not None:
                        sender_command += ['--raw-data-dir', str(raw_data_dir)]
                    sender_command += ['--stop-file', str(output / 'stop.request')]
                    sender_log = (output / 'sender.log').open('w', encoding='utf-8')
                    sender = subprocess.Popen(sender_command, stdin=subprocess.DEVNULL, stdout=sender_log, stderr=subprocess.STDOUT,
                                              creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
                if sender is not None and sender.poll() is not None and sender.returncode:
                    (output / 'source_failure.json').write_text(json.dumps({
                        'error': 'Sensor sender failed; see acquisition/sender_summary.json or runtime.log'}), encoding='utf-8')
                    (output / 'stop.request').touch()
                if time.monotonic() - last_progress > 5.:
                    try:
                        status = json.loads((output / 'status.json').read_text(encoding='utf-8'))
                        print(json.dumps({key: status.get(key) for key in
                            ['state', 'input_counts', 'pose_count', 'output_frequency_hz', 'latency_p95_ms']}), flush=True)
                    except (FileNotFoundError, json.JSONDecodeError, PermissionError):
                        print('Waiting for ROS 2 startup...', flush=True)
                    last_progress = time.monotonic()
                time.sleep(.2)
        result = process.returncode
        if sender is not None:
            sender.wait(timeout=15)
            result = result or sender.returncode
        if not verify_counts(output, args):
            print('Input verification failed; see input_verification.json and source logs.', flush=True)
            result = result or 1
        if not fusion_runtime.summarize(output):
            print('Fusion telemetry missing or inconsistent; see fusion_summary.json.', flush=True)
            result = result or 1
        export_figures(output, sensor_python(args))
        print('RESULT_DIRECTORY=' + str(output), flush=True)
        if raw_data_dir is not None:
            print('RAW_DATA_DIRECTORY=' + str(raw_data_dir), flush=True)
        if (output / 'summary.json').exists():
            print((output / 'summary.json').read_text(encoding='utf-8'), flush=True)
        return result
    except KeyboardInterrupt:
        (output / 'stop.request').touch()
        if sender is not None and sender.poll() is None:
            try:
                sender.wait(timeout=15)
            except subprocess.TimeoutExpired:
                sender.terminate()
        if process is not None:
            try:
                process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                process.terminate()
        export_figures(output, sensor_python(args))
        return 130
    finally:
        if sender_log is not None:
            sender_log.close()
        server.shutdown()


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['replay', 'bridge-replay', 'live', 'serve', 'stop'], default='bridge-replay', nargs='?')
    parser.add_argument('--seconds', type=float, default=0., help='0 means full replay or until live acquisition is stopped')
    parser.add_argument('--output', type=Path, help='Result directory (defaults to results/live_<timestamp>_<mode>)')
    parser.add_argument('--raw-data-dir', type=Path, help='Raw capture directory for live mode (defaults to data/<timestamp>_live)')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--bag', type=Path, default=DEFAULT_BAG)
    parser.add_argument('--capture', type=Path, default=DEFAULT_CAPTURE)
    parser.add_argument('--rootfs', default=DEFAULT_RUNTIME)
    parser.add_argument('--distro', default='Ubuntu')
    parser.add_argument('--port', type=int, default=9876)
    parser.add_argument('--viewer-port', type=int, default=0)
    parser.add_argument('--imu-port', default='COM5')
    parser.add_argument('--baud', type=int, default=460800)
    parser.add_argument('--lidar-ip', default='192.168.0.101')
    parser.add_argument('--sensor-python', type=Path, help='64-bit Windows Python 3.12 for vendor SDK and plotting dependencies')
    parser.add_argument('--history-limit', type=int, default=300, help='Retained point-cloud snapshots, about one per second')
    parser.add_argument('--cloud-mode', choices=['full', 'rolling'], default='full',
                        help='full keeps all observed voxels; rolling retains at most 80000')
    parser.add_argument('--timestamp-mode', choices=['host', 'device_rebuilt'], default='host',
                        help='bridge-replay timestamp source: host receive time or device-clock reconstruction')
    parser.add_argument('--imu-time-offset-ms', type=float, default=0.0,
                        help='Constant offset in ms added once to bridge-replay IMU timestamps')
    parser.add_argument('--imu-csv', type=Path, default=None,
                        help='Optional decoded IMU CSV path overriding <capture>/imu/decoded.csv')
    parser.add_argument('--imu-calibration', type=Path, default=None,
                        help='Optional imu-six-face calibration JSON applied to 6-axis IMU samples in bridge-replay/live')
    parser.add_argument('--min-intensity', type=float, default=0.0,
                        help='Optional minimum LiDAR point intensity to retain in bridge-replay/live (0.0 disables filtering)')
    parser.add_argument('--enable-global-mapping', action='store_true',
                        help='Enable GLIM local sub-mapping and pose-graph global loop closure optimization')
    parser.add_argument('--recover-lidar-tail', action='store_true',
                        help='Replay complete unindexed XT-M60 v3 tail frames using verified device times')
    fusion_runtime.add_arguments(parser)
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    try:
        fusion_runtime.configure(args, DEFAULT_CONFIG)
    except (ValueError, OSError, KeyError) as error:
        parser.error(str(error))
    if args.recover_lidar_tail and (args.mode != 'bridge-replay' or args.timestamp_mode != 'device_rebuilt'):
        parser.error('--recover-lidar-tail requires bridge-replay --timestamp-mode device_rebuilt')
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds must be finite and nonnegative')
    if not math.isfinite(args.imu_time_offset_ms):
        parser.error('--imu-time-offset-ms must be finite')
    if not math.isfinite(args.min_intensity) or args.min_intensity < 0:
        parser.error('--min-intensity must be finite and nonnegative')
    if args.history_limit < 1:
        parser.error('--history-limit must be positive')
    if args.mode in ('serve', 'stop') and args.output is None:
        parser.error('--output is required for serve/stop')
    try:
        return run(args)
    except Exception as error:
        print(f'{type(error).__name__}: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())

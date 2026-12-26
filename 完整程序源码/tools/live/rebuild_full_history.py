#!/usr/bin/env python3
"""Rebuild non-evicting point-cloud history from raw capture and saved IMU poses.

Does not rerun localization or modify the source experiment. Uninitialized frames
without a matching pose are excluded rather than assigned invented transforms.
"""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import shutil
import struct
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
sys.path.insert(0, str(PROJECT / 'tmp/offline_deps'))
import numpy as np
from cloud.voxel_map import VoxelMap
from sender import replay_events
from viewer_assets import copy_viewer


def rotation(quaternion):
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) == 0:
        raise ValueError('Invalid xyzw quaternion')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def world_points(points, pose, extrinsic):
    r_wi = rotation(pose[3:])
    r_wl = r_wi @ rotation(extrinsic[3:]).T
    t_wl = np.asarray(pose[:3]) - r_wl @ np.asarray(extrinsic[:3])
    return np.asarray(points) @ r_wl.T + t_wl


def rebuild(args):
    source, output = args.source.resolve(), args.output.resolve()
    if output.exists():
        raise FileExistsError(output)
    clock = json.loads((source / 'clock_mapping.json').read_text(encoding='utf-8'))
    original_status = json.loads((source / 'status.json').read_text(encoding='utf-8'))
    extrinsic = json.loads((source / 'config/config_sensors.json').read_text(encoding='utf-8'))['sensors']['T_lidar_imu']
    with (source / 'online_trajectory.csv').open(encoding='utf-8', newline='') as stream:
        poses = list(csv.DictReader(stream))
    stamps = np.array([int(row['stamp_ns']) for row in poses], dtype=np.int64)
    if not len(stamps) or np.any(np.diff(stamps) <= 0):
        raise ValueError('Saved trajectory must have increasing integer times')
    output.mkdir(parents=True)
    (output / 'history').mkdir()
    shutil.copytree(source / 'config', output / 'config')
    for name in ['status.json','summary.json','session.json','online_trajectory.csv','online_trajectory.txt']:
        shutil.copy2(source / name, output / name)
    copy_viewer(output)
    mapping = VoxelMap(voxel_size=.1, max_points=None, max_frame_points=6000)
    entries, matched, excluded = [], 0, 0
    origin = original_status['origin_xyz']
    previous_count = 0
    for kind, seq, host_ns, payload, _ in replay_events(args.capture):
        if kind != 2:
            continue
        target = clock['ros_origin_ns'] + host_ns - clock['host_origin_ns']
        insertion = int(np.searchsorted(stamps, target))
        choices = [index for index in (insertion-1,insertion) if 0 <= index < len(stamps)]
        index = min(choices, key=lambda candidate: abs(int(stamps[candidate])-target))
        if abs(int(stamps[index])-target) > 1000:
            excluded += 1
            continue
        if index != matched:
            raise ValueError('Missing or repeated pose association')
        row = poses[index]
        pose = [float(row[key]) for key in ['x_m','y_m','z_m','qx','qy','qz','qw']]
        points = np.frombuffer(payload,dtype='<f4').reshape(-1,4)[:,:3]
        mapping.add(world_points(points, pose, extrinsic))
        matched += 1
        if matched != 1 and matched % args.snapshot_frames and matched != len(poses):
            continue
        accumulated, current = mapping.snapshot()
        assert len(accumulated) >= previous_count
        previous_count = len(accumulated)
        revision = len(entries)+1
        binary_file = f'history/cloud_{revision:08d}.bin'
        binary = struct.pack('<4sIII',b'IIC1',revision,len(accumulated),len(current)) + accumulated.tobytes() + current.tobytes()
        (output / binary_file).write_bytes(binary)
        entry = {'id':revision,'t_s':(int(stamps[index])-int(stamps[0]))/1e9,'stamp_ns':str(int(stamps[index])),
                 'map_count':len(accumulated),'current_count':len(current),'received_frames':matched,
                 'binary_file':binary_file,'map_mode':'full','max_map_points':None,'voxel_size_m':.1}
        entries.append(entry)
        print(f'frames={matched}/{len(poses)} cumulative_voxels={len(accumulated)}',flush=True)
    if matched != len(poses):
        raise ValueError(f'Only {matched}/{len(poses)} poses matched raw clouds')
    (output / 'cloud.bin').write_bytes(binary)
    history = {'version':1,'origin':origin,'retained_limit':len(entries),'sample_period_s':args.snapshot_frames/10,
               'truncated':False,'entries':entries}
    (output / 'history.json').write_text(json.dumps(history),encoding='utf-8')
    cloud = {**entries[-1],'revision':revision,'origin':origin,'last_stamp_ns':int(stamps[-1]),
             'binary_file':'cloud.bin','error':None,'coordinate_frame':'odom','source_frame_id':'raw lidar transformed by saved IMU pose',
             'source_topic':'raw_capture + saved_glim_odom','max_current_points':6000,
             'bounds_min':accumulated.min(axis=0).tolist(),'bounds_max':accumulated.max(axis=0).tolist()}
    (output / 'cloud_status.json').write_text(json.dumps(cloud),encoding='utf-8')
    header = ('ply\nformat binary_little_endian 1.0\ncomment full cumulative raw cloud transformed by saved provisional poses\n'
              f'element vertex {len(accumulated)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
    (output / 'cloud_display.ply').write_bytes(header.encode('ascii')+accumulated.tobytes())
    for name in ['status.json','summary.json','session.json']:
        value = json.loads((output / name).read_text(encoding='utf-8'))
        value.update(source_mode='reconstructed-full-cloud',cloud_mode='full',cloud_max_points=None,
                     reconstruction_source=str(source),capture_source=str(args.capture.resolve()))
        if name == 'status.json':
            value['path_t_s'] = [(int(stamp)-int(stamps[0]))/1e9 for stamp in stamps]
            value['path_xyz'] = [[float(row[key])-origin[axis] for axis,key in enumerate(['x_m','y_m','z_m'])]
                                 for row in poses]
        (output / name).write_text(json.dumps(value,ensure_ascii=False),encoding='utf-8')
    result = {'matched_pose_clouds':matched,'unposed_source_frames_excluded':excluded,'snapshots':len(entries),
              'map_mode':'full','map_voxels':len(accumulated),'voxel_size_m':.1,'no_eviction':True,
              'history_map_counts_monotonic':True,'pose_tolerance_ns':1000,
              'point_source':'valid raw XYZI transformed using T_world_imu @ inverse(T_lidar_imu)',
              'localization_rerun':False,'position_accuracy_verified':False}
    (output / 'full_map_verification.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result),flush=True)


def default_capture_dir():
    repo_capture = PROJECT / 'data/20261026_step3_motion04'
    if (repo_capture / 'imu/decoded.csv').is_file():
        return repo_capture
    return PROJECT.parent / '20261026_step3_motion04/20261026_step3_motion04'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',required=True,type=Path)
    parser.add_argument('--output',type=Path,help='New output directory (defaults to results/full_cloud_<timestamp>)')
    parser.add_argument('--capture',type=Path,default=default_capture_dir())
    parser.add_argument('--snapshot-frames',type=int,default=10)
    args = parser.parse_args()
    if args.output is None:
        args.output = PROJECT / 'results' / ('full_cloud_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    if args.snapshot_frames < 1:
        parser.error('--snapshot-frames must be positive')
    rebuild(args)

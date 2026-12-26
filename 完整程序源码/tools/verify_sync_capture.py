"""Read saved PCD/NPZ/Xbin files; verify shapes, units and SHA256 offline."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct
import numpy as np


def verify(directory, output):
    directory, output = Path(directory).resolve(), Path(output).resolve()
    if output.exists():
        raise ValueError('Verification output already exists')
    with (directory / 'lidar_index.csv').open(newline='', encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('No saved lidar frames')
    checks, hashes = [], []
    for row in rows:
        frame_hashes = {'frame_index': int(row['frame_index'])}
        for key in ('raw_path', 'pointcloud_path', 'range_path'):
            path = (directory / row[key]).resolve()
            if not path.is_relative_to(directory):
                raise ValueError('Index path escapes capture directory')
            frame_hashes[key] = hashlib.sha256(path.read_bytes()).hexdigest()
        hashes.append(frame_hashes)
    for index in sorted({0, len(rows) // 2, len(rows) - 1}):
        row = rows[index]
        raw = (directory / row['raw_path']).read_bytes()
        if (len(raw) < 24 or struct.unpack_from('<I', raw)[0] != 3 or
                raw[4:8] != b'\x7e\xff\xaa\x55' or raw[-4:] != b'\xff\x7e\x55\xaa'):
            raise ValueError('Invalid v3 Xbin framing')
        header, payload = (directory / row['pointcloud_path']).read_bytes().split(b'DATA binary\n', 1)
        width, height = int(row['width']), int(row['height'])
        if f'WIDTH {width}\nHEIGHT {height}\n'.encode() not in header:
            raise ValueError('PCD dimensions differ from index')
        xyz = np.frombuffer(payload, dtype='<f4').reshape(height, width, 4)[:, :, :3]
        with np.load(directory / row['range_path']) as ranges:
            for key in ('ranges_mm', 'raw_ranges_mm', 'amplitude', 'valid_range'):
                if ranges[key].shape != (height, width):
                    raise ValueError(f'NPZ shape mismatch: {key}')
            valid = np.isfinite(xyz).all(axis=2) & np.any(xyz != 0, axis=2) & ranges['valid_range']
            if not valid.any():
                raise ValueError('No finite XYZ/range pair in sampled frame')
            residual = abs(np.linalg.norm(xyz[valid].astype(float), axis=1) * 1000 - ranges['ranges_mm'][valid])
            if residual.max() > 1:
                raise ValueError('XYZ metres / range millimetres inconsistent by more than 1 mm')
            checks.append({'frame_index': index, 'points': width * height,
                           'finite_xyz_range_pairs': int(valid.sum()),
                           'max_xyz_norm_minus_range_abs_mm': float(residual.max())})
    meta = json.loads((directory / 'raw/imu/capture.json').read_text(encoding='utf-8'))
    imu_hash = hashlib.sha256((directory / 'raw/imu/imu_raw.bin').read_bytes()).hexdigest()
    if imu_hash != meta['raw_sha256']:
        raise ValueError('IMU SHA256 mismatch')
    report = {'status': 'pass', 'frames': len(rows), 'sampled_frame_checks': checks,
              'imu_sha256_verified': imu_hash, 'file_sha256': hashes,
              'sensor_connections_opened': 0, 'manufacturer_gui_replay_verified': False}
    with output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-dir', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = verify(args.capture_dir, args.output)
    print(f"Offline verification {result['status']}: {result['frames']} frames")

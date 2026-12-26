#!/usr/bin/env python3
"""Apply a six-face IMU fit to decoded inertial CSV data, offline only.

Raw columns, including integer timestamp strings and device-produced attitudes,
are retained. Only new corrected acceleration and angular-rate columns are added.
No device is opened, no sampling times are invented, and gravity is retained.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import statistics
import sys
import tempfile


ACCEL_COLUMNS = ('ax_m_s2', 'ay_m_s2', 'az_m_s2')
GYRO_COLUMNS = ('gx_rad_s', 'gy_rad_s', 'gz_rad_s')
CORRECTED_ACCEL_COLUMNS = ('ax_corrected_m_s2', 'ay_corrected_m_s2', 'az_corrected_m_s2')
CORRECTED_GYRO_COLUMNS = ('gx_corrected_rad_s', 'gy_corrected_rad_s', 'gz_corrected_rad_s')
ADDED_COLUMNS = CORRECTED_ACCEL_COLUMNS + CORRECTED_GYRO_COLUMNS


class CalibrationApplyError(ValueError):
    """The input cannot safely be corrected with the supplied fit."""


def _reject_constant(value):
    raise CalibrationApplyError(f'Calibration JSON contains a nonfinite number: {value}')


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise CalibrationApplyError(f'Calibration JSON has duplicate key: {key}')
        result[key] = value
    return result


def _vector(value, description, positive=False):
    if not isinstance(value, list) or len(value) != 3:
        raise CalibrationApplyError(f'{description} must be a three-element list in x,y,z order')
    result = []
    for number in value:
        if isinstance(number, bool) or not isinstance(number, (int, float)):
            raise CalibrationApplyError(f'{description} must contain finite JSON numbers')
        try:
            number = float(number)
        except (OverflowError, ValueError) as error:
            raise CalibrationApplyError(f'{description} must contain finite JSON numbers') from error
        if not math.isfinite(number) or (positive and number <= 0):
            qualifier = 'finite positive' if positive else 'finite'
            raise CalibrationApplyError(f'{description} must contain {qualifier} numbers')
        result.append(number)
    return result


def read_calibration(path):
    encoded = Path(path).read_bytes()
    fit = json.loads(encoded.decode('utf-8-sig'), parse_constant=_reject_constant,
                     object_pairs_hook=_unique_object)
    if not isinstance(fit, dict):
        raise CalibrationApplyError('Calibration JSON must contain an object')
    if type(fit.get('schema_version')) is not int or fit['schema_version'] != 1:
        raise CalibrationApplyError('Unsupported calibration schema_version; expected 1')
    if fit.get('calibration') != 'imu-six-face' or fit.get('status') != 'offline_fit_passed':
        raise CalibrationApplyError('Expected an imu-six-face fit with status offline_fit_passed')
    if fit.get('axis_order') != ['x', 'y', 'z']:
        raise CalibrationApplyError('Calibration axis_order must be x,y,z')
    accel = fit.get('accelerometer')
    gyro = fit.get('gyroscope')
    if not isinstance(accel, dict) or not isinstance(gyro, dict):
        raise CalibrationApplyError('Calibration requires accelerometer and gyroscope objects')
    if accel.get('preserves_gravity') is not True:
        raise CalibrationApplyError('Calibration must explicitly preserve accelerometer gravity')
    if 'scale' in gyro:
        raise CalibrationApplyError('Gyroscope scale correction is unsupported; this tool applies gyro bias only')
    return {
        'accelerometer_bias_m_s2': _vector(accel.get('bias_m_s2'), 'accelerometer.bias_m_s2'),
        'accelerometer_scale': _vector(accel.get('scale'), 'accelerometer.scale', positive=True),
        'gyroscope_bias_rad_s': _vector(gyro.get('bias_rad_s'), 'gyroscope.bias_rad_s'),
    }, hashlib.sha256(encoded).hexdigest()


def _same_path(first, second):
    if first.resolve() == second.resolve():
        return True
    if first.exists() and second.exists():
        return first.samefile(second)
    return False


def _check_paths(input_path, calibration_path, output_path, report_path, force):
    for target in (output_path, report_path):
        for protected in (input_path, calibration_path):
            if _same_path(target, protected):
                raise CalibrationApplyError('Output/report must not replace input CSV or calibration JSON')
        if target.exists() and not target.is_file():
            raise CalibrationApplyError(f'Output target is not a regular file: {target}')
        if target.exists() and not force:
            raise CalibrationApplyError(f'Output already exists: {target}; use another path or --force')
        if not target.parent.is_dir():
            raise CalibrationApplyError(f'Output parent directory does not exist: {target.parent}')
    if _same_path(output_path, report_path):
        raise CalibrationApplyError('Corrected CSV and report must use different paths')


def _finite_csv_value(row, key, line):
    value = row.get(key)
    if value is None or not value.strip():
        raise CalibrationApplyError(f'CSV line {line}: missing {key}')
    try:
        number = float(value)
    except ValueError as error:
        raise CalibrationApplyError(f'CSV line {line}: {key} is not numeric') from error
    if not math.isfinite(number):
        raise CalibrationApplyError(f'CSV line {line}: {key} must be finite')
    return number


def _summary(values):
    return {
        'count': len(values), 'mean': statistics.mean(values),
        'sample_std': statistics.stdev(values) if len(values) > 1 else None,
        'min': min(values), 'max': max(values),
    }


def _correct_csv(path, parameters):
    encoded = path.read_bytes()
    source = io.StringIO(encoded.decode('utf-8-sig'), newline='')
    reader = csv.DictReader(source)
    headers = reader.fieldnames or []
    if not headers or any(not header for header in headers) or len(set(headers)) != len(headers):
        raise CalibrationApplyError('CSV has missing, empty or duplicate column names')
    missing = set(ACCEL_COLUMNS + GYRO_COLUMNS).difference(headers)
    if missing:
        raise CalibrationApplyError('Missing CSV columns: ' + ', '.join(sorted(missing)))
    if set(ADDED_COLUMNS).intersection(headers):
        raise CalibrationApplyError('CSV already contains corrected output columns; refusing a second correction')
    output = io.StringIO(newline='')
    writer = csv.DictWriter(output, fieldnames=headers + list(ADDED_COLUMNS), lineterminator='\n')
    writer.writeheader()
    original_accel, corrected_accel, original_gyro, corrected_gyro = [], [], [], []
    rows = 0
    for row in reader:
        line = reader.line_num
        if None in row or any(value is None for value in row.values()):
            raise CalibrationApplyError(f'CSV line {line}: field count does not match header')
        accel = [_finite_csv_value(row, key, line) for key in ACCEL_COLUMNS]
        gyro = [_finite_csv_value(row, key, line) for key in GYRO_COLUMNS]
        accel_fixed = [(value - bias) / scale for value, bias, scale in
                       zip(accel, parameters['accelerometer_bias_m_s2'], parameters['accelerometer_scale'])]
        gyro_fixed = [value - bias for value, bias in zip(gyro, parameters['gyroscope_bias_rad_s'])]
        if not all(math.isfinite(value) for value in accel_fixed + gyro_fixed):
            raise CalibrationApplyError(f'CSV line {line}: corrected values overflow; check calibration parameters')
        for key, value in zip(ADDED_COLUMNS, accel_fixed + gyro_fixed):
            row[key] = format(value, '.17g')
        writer.writerow(row)
        original_accel.append(accel)
        corrected_accel.append(accel_fixed)
        original_gyro.append(gyro)
        corrected_gyro.append(gyro_fixed)
        rows += 1
    if not rows:
        raise CalibrationApplyError('CSV contains no data rows')
    statistics_result = {}
    for label, accel, gyro in (('before', original_accel, original_gyro),
                               ('after', corrected_accel, corrected_gyro)):
        statistics_result[label] = {
            'acceleration_norm_m_s2': _summary([math.hypot(*vector) for vector in accel]),
            'angular_velocity_rad_s_by_axis': {
                axis: _summary([vector[index] for vector in gyro]) for index, axis in enumerate('xyz')
            },
        }
    return output.getvalue().encode('utf-8'), rows, statistics_result, hashlib.sha256(encoded).hexdigest()


def _publish(payloads, force):
    """Stage both files first; roll back normal write/replace errors as a pair.

    A process/system crash between renames cannot make a multi-file transaction
    atomic. Normal validation errors occur before this function and write nothing.
    """
    stages, backups, reservations = {}, {}, set()
    try:
        for target, data in payloads:
            descriptor, temporary = tempfile.mkstemp(prefix='.imu_correct_', suffix='.tmp', dir=target.parent)
            temporary = Path(temporary)
            stages[target] = temporary
            with os.fdopen(descriptor, 'wb') as stream:
                stream.write(data)
        for target, _ in payloads:
            if target.exists() and force:
                descriptor, backup = tempfile.mkstemp(prefix='.imu_before_', suffix='.tmp', dir=target.parent)
                os.close(descriptor)
                backup = Path(backup)
                os.replace(target, backup)
                backups[target] = backup
            else:
                descriptor = os.open(target, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
                os.close(descriptor)
                reservations.add(target)
        for target, _ in payloads:
            os.replace(stages[target], target)
            del stages[target]
    except Exception:
        # Keep a backup if restoration itself fails; never delete the only saved
        # original file just to tidy temporary files after an I/O failure.
        for target, backup in list(backups.items()):
            try:
                os.replace(backup, target)
                del backups[target]
            except OSError:
                pass
        for target in reservations:
            try:
                target.unlink(missing_ok=True)
            except OSError:
                pass
        raise
    else:
        for backup in backups.values():
            backup.unlink(missing_ok=True)
    finally:
        for stage in stages.values():
            stage.unlink(missing_ok=True)


def apply_calibration(input_path, calibration_path, output_path, report_path, force=False):
    input_path, calibration_path = Path(input_path), Path(calibration_path)
    output_path, report_path = Path(output_path), Path(report_path)
    _check_paths(input_path, calibration_path, output_path, report_path, force)
    parameters, calibration_digest = read_calibration(calibration_path)
    corrected, rows, observations, input_digest = _correct_csv(input_path, parameters)
    report = {
        'schema_version': 1, 'operation': 'apply_imu_six_face_calibration', 'status': 'applied',
        'input_csv': str(input_path.resolve()), 'input_sha256': input_digest,
        'calibration_json': str(calibration_path.resolve()), 'calibration_sha256': calibration_digest,
        'corrected_csv': str(output_path.resolve()), 'corrected_csv_sha256': hashlib.sha256(corrected).hexdigest(),
        'rows': rows, 'axis_order': ['x', 'y', 'z'], 'parameters': parameters,
        'accelerometer_model': 'specific_force_i = (measured_i - bias_i) / scale_i',
        'gyroscope_model': 'angular_rate_i = measured_i - bias_i',
        'accelerometer_gravity_preserved': True, 'gyroscope_scale_corrected': False,
        'euler_and_quaternion_recomputed': False, 'raw_columns_and_timestamps_preserved': True,
        'statistics_are_observations_not_independent_accuracy_validation': True,
        'observations': observations,
        'limitations': [
            'Applies only per-axis accelerometer bias/scale and gyroscope constant bias.',
            'Does not correct gyroscope scale, cross-axis misalignment, temperature effects, time alignment or extrinsics.',
            'Retains gravity; downstream navigation must rotate specific force and account for gravity separately.',
            'Device-produced Euler angles and quaternions remain unchanged; corrected inertial data do not imply corrected device attitude.',
            'Before/after statistics do not establish stillness, independent accuracy or a successful hardware calibration.',
        ],
    }
    encoded_report = (json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode('utf-8')
    _publish(((output_path, corrected), (report_path, encoded_report)), force)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--force', action='store_true')
    args = parser.parse_args(argv)
    try:
        result = apply_calibration(args.input, args.calibration, args.output, args.report, args.force)
    except (OSError, ValueError, csv.Error, OverflowError) as error:
        print(f'IMU correction failed: {error}', file=sys.stderr)
        return 2
    print(f"Corrected {result['rows']} IMU rows: {args.output.resolve()}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Export Silver data into simple CSV Gold subsets for IL and 3D detection."""

import argparse
import csv
import json
from pathlib import Path

import pyarrow.parquet as parquet


RGB_TOPIC = 'rgb_camera_image_raw'
IMU_TOPIC = 'imu_data'
ODOM_TOPIC = 'wheel_odom'
GNSS_TOPIC = 'gnss'
ACTUATOR_TOPIC = 'avros_actuator_command'
LIDAR_TOPIC = 'velodyne_points'


def _read_rows(silver_dir: Path):
    path = silver_dir / 'synchronized.parquet'
    if not path.is_file():
        raise FileNotFoundError(f'Missing Silver file: {path}')
    table = parquet.read_table(path)
    return table.column_names, table.to_pylist()


def _is_true(row, field):
    return row.get(field) is True


def _write_csv(path: Path, columns, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=columns, extrasaction='ignore')
        writer.writeheader()
        for row in rows:
            writer.writerow({
                column: '' if row.get(column) is None else row.get(column)
                for column in columns
            })


def _add_common_fields(rows, task):
    result = []
    for index, row in enumerate(rows):
        item = dict(row)
        item['gold_task'] = task
        item['sample_id'] = f'{task}_{index:08d}'
        item['source_silver_row'] = row.get('frame_index', index)
        result.append(item)
    return result


def _add_image_paths(silver_dir: Path, rows):
    manifest_path = silver_dir / 'images' / 'images.csv'
    if not manifest_path.is_file():
        return rows

    image_paths = {}
    with manifest_path.open(newline='', encoding='utf-8') as file:
        for image in csv.DictReader(file):
            path = str(Path('images') / image['path'])
            image_paths[(image['topic'], int(image['frame_index']))] = path
            image_paths[(image['topic'], int(image['timestamp_ns']))] = path

    for row in rows:
        for prefix, topic in (
                (RGB_TOPIC, '/rgb_camera/image_raw'),
                ('thermal_camera_image_raw', '/thermal_camera/image_raw')):
            timestamp = row.get(f'{prefix}_timestamp_ns')
            source_row = row.get(f'{prefix}_source_row_index')
            path = ''
            if source_row is not None:
                path = image_paths.get((topic, int(source_row)), '')
            if not path and timestamp is not None:
                path = image_paths.get((topic, int(timestamp)), '')
            row[f'{prefix}_path'] = path
    return rows


def _calibration_available(silver_dir: Path):
    report_path = silver_dir / 'quality_report.json'
    if not report_path.is_file():
        return False
    report = json.loads(report_path.read_text(encoding='utf-8'))
    calibration = report.get('calibration', {})
    return bool(calibration) and all(
        item.get('exists', False) for item in calibration.values())


def _subset(rows, required_topics):
    return [
        row for row in rows
        if all(_is_true(row, f'{topic}_matched') for topic in required_topics)
    ]


def build_gold(silver_dir: Path, output_dir: Path):
    columns, rows = _read_rows(silver_dir)
    rows = _add_image_paths(silver_dir, rows)
    calibration_available = _calibration_available(silver_dir)
    for row in rows:
        row['calibration_available'] = calibration_available

    extra_columns = [
        'gold_task', 'sample_id', 'source_silver_row',
        f'{RGB_TOPIC}_path', 'thermal_camera_image_raw_path',
        'calibration_available',
    ]
    columns = list(dict.fromkeys(columns + extra_columns))

    il_rows = _add_common_fields(_subset(
        rows, [IMU_TOPIC, ODOM_TOPIC, GNSS_TOPIC, ACTUATOR_TOPIC]), 'il')
    detection_rows = _add_common_fields([
        row for row in _subset(rows, [RGB_TOPIC, LIDAR_TOPIC])
        if row['calibration_available']
    ], 'detection_3d')

    _write_csv(output_dir / 'synchronized.csv', columns, rows)
    _write_csv(output_dir / 'il' / 'il_samples.csv', columns, il_rows)
    _write_csv(
        output_dir / 'detection_3d' / 'detection_samples.csv',
        columns, detection_rows)

    manifest = {
        'source_silver': str(silver_dir),
        'outputs': {
            'synchronized_rows': len(rows),
            'il_rows': len(il_rows),
            'detection_3d_rows': len(detection_rows),
        },
        'calibration_available': calibration_available,
        'filters': {
            'il': [IMU_TOPIC, ODOM_TOPIC, GNSS_TOPIC, ACTUATOR_TOPIC],
            'detection_3d': [RGB_TOPIC, LIDAR_TOPIC],
        },
        'note': 'Images are referenced by path; image bytes are not copied into CSV.',
    }
    (output_dir / 'gold_manifest.json').write_text(
        json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--silver-dir', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()

    silver_dir = args.silver_dir.expanduser().resolve()
    if not silver_dir.is_dir():
        parser.error(f'Silver directory does not exist: {silver_dir}')
    output_dir = args.output_dir or silver_dir.parent.parent / 'gold' / silver_dir.name
    manifest = build_gold(silver_dir, output_dir.expanduser().resolve())
    print('Wrote Gold CSVs: '
          f"IL={manifest['outputs']['il_rows']}, "
          f"3D detection={manifest['outputs']['detection_3d_rows']}")


if __name__ == '__main__':
    main()

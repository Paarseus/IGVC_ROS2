#!/usr/bin/env python3
"""Build a camera-aligned Silver dataset from one completed ROS 2 bag.

The pipeline keeps the source MCAP untouched. It writes one table per topic,
then creates ``synchronized.parquet`` with one row per RGB frame. The
index contains references and matched values; large image and point-cloud
payloads remain in the Bronze bag.

Example:
    python3 scripts/silver_pipeline.py \\
        --run-dir data_logger/data/bronze/<run_id> \\
        --config config/silver.yaml
"""

import argparse
import bisect
import json
import math
import re
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


MAX_INLINE_SEQUENCE_LENGTH = 64
RGB_TOPIC = '/rgb_camera/image_raw'
THERMAL_TOPIC = '/thermal_camera/image_raw'
THERMAL_FIELDS = [
    'bag_timestamp_ns', 'header_timestamp_ns', 'height', 'width',
    'encoding', 'is_bigendian', 'step', 'data_bytes',
    'source_timestamp_ns', 'source_row_index',
]


def _safe_topic_name(topic: str) -> str:
    name = topic.strip('/').replace('/', '_') or 'root'
    return re.sub(r'[^A-Za-z0-9_.-]+', '_', name)


def _clean_scalar(value):
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return str(value)


def _flatten(value, prefix, output, include_binary=False):
    """Flatten ROS fields and record only metadata for binary payloads."""
    is_payload_field = prefix == 'data' or prefix.endswith('_data')
    if value is None:
        if prefix:
            output[prefix] = None
        return
    if isinstance(value, (bytes, bytearray, memoryview)):
        if include_binary and is_payload_field:
            output[prefix] = bytes(value)
        else:
            output[f'{prefix}_bytes'] = len(value)
        return
    if hasattr(value, 'tobytes') and callable(value.tobytes):
        binary = value.tobytes()
        if include_binary and is_payload_field:
            output[prefix] = binary
        else:
            output[f'{prefix}_bytes'] = len(binary)
        return
    if isinstance(value, (bool, int, float, str)):
        output[prefix] = _clean_scalar(value)
        return
    if isinstance(value, (list, tuple)):
        output[f'{prefix}_count'] = len(value)
        if include_binary and is_payload_field:
            output[prefix] = bytes(value)
            return
        if len(value) <= MAX_INLINE_SEQUENCE_LENGTH and all(
                isinstance(item, (bool, int, float, str)) for item in value):
            output[prefix] = json.dumps(
                [_clean_scalar(item) for item in value], separators=(',', ':'))
        return

    fields = getattr(value, 'get_fields_and_field_types', None)
    if callable(fields):
        for field_name in fields():
            child = f'{prefix}_{field_name}' if prefix else field_name
            _flatten(getattr(value, field_name), child, output, include_binary)
        return
    if prefix:
        output[prefix] = str(value)


def _header_timestamp_ns(message):
    header = getattr(message, 'header', None)
    stamp = getattr(header, 'stamp', None)
    if stamp is None:
        return None
    value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return value if value > 0 else None


def _message_row(topic, bag_timestamp_ns, message, include_binary=False):
    row = {
        'topic': topic,
        'bag_timestamp_ns': int(bag_timestamp_ns),
        'header_timestamp_ns': _header_timestamp_ns(message),
    }
    _flatten(message, '', row, include_binary)
    return row


def _load_config(config_path: Path):
    document = yaml.safe_load(config_path.read_text(encoding='utf-8')) or {}
    settings = document.get('silver', {}).get('ros__parameters', {})
    if not settings:
        raise ValueError(f'No silver.ros__parameters in {config_path}')
    return settings


def _read_messages(run_dir: Path, storage_id: str, selected_topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(run_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions('', ''),
    )
    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()
    }
    if selected_topics:
        missing = sorted(set(selected_topics) - set(topic_types))
        if missing:
            raise ValueError(f'Topics not found in bag: {", ".join(missing)}')
        topic_types = {topic: topic_types[topic] for topic in selected_topics}

    messages = {topic: [] for topic in topic_types}
    message_classes = {
        topic: get_message(type_name)
        for topic, type_name in topic_types.items()
    }
    while reader.has_next():
        topic, raw_data, bag_timestamp_ns = reader.read_next()
        if topic not in message_classes:
            continue
        message = deserialize_message(raw_data, message_classes[topic])
        messages[topic].append(_message_row(topic, bag_timestamp_ns, message))
    return topic_types, messages


def _annotate_rows(messages, settings):
    offsets = settings.get('offsets_ms', {})
    for topic, rows in messages.items():
        offset_ns = int(float(offsets.get(topic, 0.0)) * 1_000_000)
        for row_index, row in enumerate(rows):
            source = row['header_timestamp_ns'] or row['bag_timestamp_ns']
            row['source_timestamp_ns'] = int(source)
            row['corrected_timestamp_ns'] = int(source) + offset_ns
            row['source_row_index'] = row_index
    return messages


def _topic_fields(rows):
    fields = set()
    for row in rows:
        fields.update(row.keys())
    return sorted(fields - {'topic'})


def _nearest(rows, timestamps, target_ns):
    if not rows:
        return None, None
    index = bisect.bisect_left(timestamps, target_ns)
    candidates = []
    if index < len(rows):
        candidates.append(index)
    if index > 0:
        candidates.append(index - 1)
    best = min(candidates, key=lambda item: abs(timestamps[item] - target_ns))
    return rows[best], abs(timestamps[best] - target_ns)


def _synchronize(messages, settings):
    master_topic = settings['master_topic']
    if master_topic not in messages:
        raise ValueError(f'Master topic is not in the bag: {master_topic}')
    tolerances = settings.get('tolerances_ms', {})
    default_tolerance_ns = float(settings.get('default_tolerance_ms', 50.0)) * 1e6
    ordered = {
        topic: sorted(rows, key=lambda row: row['corrected_timestamp_ns'])
        for topic, rows in messages.items()
    }
    timestamps = {
        topic: [row['corrected_timestamp_ns'] for row in rows]
        for topic, rows in ordered.items()
    }
    fields = {topic: _topic_fields(rows) for topic, rows in ordered.items()}
    master_rows = ordered[master_topic]
    thermal_available = bool(ordered.get(THERMAL_TOPIC))
    if THERMAL_TOPIC not in ordered:
        ordered[THERMAL_TOPIC] = []
        timestamps[THERMAL_TOPIC] = []
        fields[THERMAL_TOPIC] = THERMAL_FIELDS
    synchronized = []
    quality = {topic: {'total': len(rows), 'matched': 0, 'missing': 0,
                      'max_match_error_ms': 0.0}
               for topic, rows in ordered.items()}

    for frame_index, master in enumerate(master_rows):
        target = master['corrected_timestamp_ns']
        output = {
            'frame_index': frame_index,
            'master_topic': master_topic,
            'master_timestamp_ns': target,
            'thermal_available': thermal_available,
        }
        for topic, topic_rows in ordered.items():
            alias = _safe_topic_name(topic)
            tolerance_ns = float(
                tolerances.get(topic, default_tolerance_ns / 1e6)) * 1e6
            if topic == master_topic:
                match, error_ns = master, 0
            else:
                match, error_ns = _nearest(topic_rows, timestamps[topic], target)
            matched = match is not None and error_ns <= tolerance_ns
            output[f'{alias}_matched'] = matched
            output[f'{alias}_match_error_ms'] = (
                error_ns / 1e6 if matched else None)
            output[f'{alias}_source_row_index'] = (
                match['source_row_index'] if matched else None)
            output[f'{alias}_timestamp_ns'] = (
                match['corrected_timestamp_ns'] if matched else None)
            for field in fields[topic]:
                if field in {'source_timestamp_ns', 'corrected_timestamp_ns'}:
                    continue
                if field.endswith('_data') or field == 'data':
                    continue
                output[f'{alias}_{field}'] = match.get(field) if matched else None
            if matched:
                quality[topic]['matched'] += 1
                quality[topic]['max_match_error_ms'] = max(
                    quality[topic]['max_match_error_ms'], error_ns / 1e6)
            else:
                quality[topic]['missing'] += 1
        synchronized.append(output)
    return synchronized, quality


def _master_gap_report(messages, settings):
    master_rows = sorted(
        messages[settings['master_topic']],
        key=lambda row: row['corrected_timestamp_ns'])
    expected_fps = float(settings.get('expected_master_fps', 0.0))
    if expected_fps <= 0.0 or len(master_rows) < 2:
        return {'expected_fps': None, 'gap_count': 0, 'largest_gap_ms': None}
    threshold_ns = 1.5 * (1e9 / expected_fps)
    gaps = [
        master_rows[index]['corrected_timestamp_ns'] -
        master_rows[index - 1]['corrected_timestamp_ns']
        for index in range(1, len(master_rows))
    ]
    bad_gaps = [gap for gap in gaps if gap > threshold_ns]
    return {
        'expected_fps': expected_fps,
        'gap_count': len(bad_gaps),
        'largest_gap_ms': max(gaps, default=0) / 1e6,
    }


def _calibration_report(config_path: Path, settings):
    calibration = settings.get('calibration', {})
    result = {}
    for name, configured_path in calibration.items():
        if name == 'version' or not configured_path:
            continue
        path = Path(str(configured_path))
        if not path.is_absolute():
            path = config_path.parent / path
        result[name] = {'path': str(path), 'exists': path.exists()}
    return result


def _write_table(path: Path, rows):
    if rows:
        table = pa.Table.from_pylist(rows)
    else:
        table = pa.table({
            'topic': pa.array([], type=pa.string()),
            'bag_timestamp_ns': pa.array([], type=pa.int64()),
        })
    pq.write_table(table, path, compression='zstd')


def _write_outputs(output_dir, run_dir, master_topic, topic_types, messages,
                   synchronized, quality, gap_report, calibration_report):
    output_dir.mkdir(parents=True, exist_ok=True)
    topic_manifest = []
    for topic, rows in messages.items():
        if topic in {RGB_TOPIC, THERMAL_TOPIC}:
            continue
        path = output_dir / f'{_safe_topic_name(topic)}.parquet'
        _write_table(path, rows)
        topic_manifest.append({
            'topic': topic, 'type': topic_types[topic],
            'rows': len(rows), 'file': path.name,
        })
    _write_table(output_dir / 'synchronized.parquet', synchronized)
    report = {
        'silver_schema_version': 2,
        'source_run': str(run_dir),
        'master_topic': master_topic,
        'thermal_available': bool(messages.get(THERMAL_TOPIC)),
        'topics': topic_manifest,
        'matching': quality,
        'master_timing': gap_report,
        'calibration': calibration_report,
    }
    (output_dir / 'quality_report.json').write_text(
        json.dumps(report, indent=2) + '\n', encoding='utf-8')
    (output_dir / 'silver_manifest.json').write_text(
        json.dumps({
            'silver_schema_version': 2,
            'source_run': str(run_dir),
            'master_topic': master_topic,
            'thermal_available': bool(messages.get(THERMAL_TOPIC)),
            'synchronized': 'synchronized.parquet',
            'topic_tables': topic_manifest,
            'large_binary_payloads': 'remain in the source MCAP',
        }, indent=2) + '\n', encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--config', type=Path,
                        default=Path(__file__).parents[1] / 'config' / 'silver.yaml')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--storage-id', default='mcap', choices=('mcap', 'sqlite3'))
    parser.add_argument('--topic', dest='topics', action='append')
    args = parser.parse_args()

    run_dir = args.run_dir.expanduser().resolve()
    config_path = args.config.expanduser().resolve()
    if not run_dir.is_dir():
        parser.error(f'Run directory does not exist: {run_dir}')
    if not config_path.is_file():
        parser.error(f'Config file does not exist: {config_path}')
    settings = _load_config(config_path)
    output_dir = args.output_dir or run_dir.parent.parent / 'silver' / run_dir.name
    output_dir = output_dir.expanduser().resolve()

    topic_types, messages = _read_messages(run_dir, args.storage_id, args.topics)
    _annotate_rows(messages, settings)
    synchronized, quality = _synchronize(messages, settings)
    _write_outputs(
        output_dir, run_dir, settings['master_topic'], topic_types, messages,
        synchronized, quality,
        _master_gap_report(messages, settings),
        _calibration_report(config_path, settings),
    )
    print(f'Wrote Silver dataset with {len(synchronized)} master frames to '
          f'{output_dir}')


if __name__ == '__main__':
    main()

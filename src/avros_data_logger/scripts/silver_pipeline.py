#!/usr/bin/env python3
"""Extract a completed ROS 2 bag into simple Silver Parquet tables.

This first Silver layer preserves bag timestamps, extracts message header
timestamps when present, and flattens message fields into columns. Large image
and point-cloud payloads remain in the source MCAP.

Example:
    python3 scripts/silver_pipeline.py \\
        --run-dir data_logger/data/bronze/<run_id>
"""

import argparse
import json
import math
import re
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


MAX_INLINE_SEQUENCE_LENGTH = 64


def _safe_topic_name(topic: str) -> str:
    """Turn /rgb_camera/image_raw into rgb_camera_image_raw."""
    name = topic.strip('/').replace('/', '_') or 'root'
    return re.sub(r'[^A-Za-z0-9_.-]+', '_', name)


def _clean_scalar(value):
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return str(value)


def _flatten(value, prefix, output):
    """Flatten a ROS message without copying large binary payloads."""
    if value is None:
        output[prefix] = None
        return
    if isinstance(value, (bytes, bytearray, memoryview)):
        output[f'{prefix}_bytes'] = len(value)
        return
    if isinstance(value, (bool, int, float, str)):
        output[prefix] = _clean_scalar(value)
        return
    if isinstance(value, (list, tuple)):
        output[f'{prefix}_count'] = len(value)
        if len(value) <= MAX_INLINE_SEQUENCE_LENGTH and all(
                isinstance(item, (bool, int, float, str)) for item in value):
            output[prefix] = json.dumps(
                [_clean_scalar(item) for item in value], separators=(',', ':'))
        return

    fields = getattr(value, 'get_fields_and_field_types', None)
    if callable(fields):
        for field_name in fields():
            child_prefix = f'{prefix}_{field_name}' if prefix else field_name
            _flatten(getattr(value, field_name), child_prefix, output)
        return
    if prefix:
        output[prefix] = str(value)


def _header_timestamp_ns(message):
    header = getattr(message, 'header', None)
    stamp = getattr(header, 'stamp', None)
    if stamp is None:
        return None
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _message_row(topic, bag_timestamp_ns, message):
    row = {
        'topic': topic,
        'bag_timestamp_ns': int(bag_timestamp_ns),
        'header_timestamp_ns': _header_timestamp_ns(message),
    }
    _flatten(message, '', row)
    return row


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


def _write_parquet_tables(output_dir: Path, source_run: Path, topic_types, messages):
    output_dir.mkdir(parents=True, exist_ok=True)
    manifest_topics = []
    for topic, rows in messages.items():
        path = output_dir / f'{_safe_topic_name(topic)}.parquet'
        if rows:
            table = pa.Table.from_pylist(rows)
        else:
            table = pa.table({
                'topic': pa.array([], type=pa.string()),
                'bag_timestamp_ns': pa.array([], type=pa.int64()),
                'header_timestamp_ns': pa.array([], type=pa.int64()),
            })
        pq.write_table(table, path, compression='zstd')
        manifest_topics.append({
            'topic': topic,
            'type': topic_types[topic],
            'rows': len(rows),
            'file': path.name,
        })

    manifest = {
        'silver_schema_version': 1,
        'source_run': str(source_run),
        'topics': manifest_topics,
        'notes': [
            'bag_timestamp_ns is the rosbag record timestamp',
            'header_timestamp_ns is the message header timestamp when present',
            'large binary payloads remain in the source MCAP',
        ],
    }
    (output_dir / 'silver_manifest.json').write_text(
        json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True,
                        help='Completed bag directory')
    parser.add_argument(
        '--output-dir', type=Path,
        help='Default: RUN_DIR/../silver/RUN_ID')
    parser.add_argument('--storage-id', default='mcap',
                        choices=('mcap', 'sqlite3'))
    parser.add_argument('--topic', dest='topics', action='append',
                        help='Extract only this topic; may be repeated')
    args = parser.parse_args()

    run_dir = args.run_dir.expanduser().resolve()
    if not run_dir.is_dir():
        parser.error(f'Run directory does not exist: {run_dir}')
    output_dir = args.output_dir or run_dir.parent.parent / 'silver' / run_dir.name
    output_dir = output_dir.expanduser().resolve()

    topic_types, messages = _read_messages(run_dir, args.storage_id, args.topics)
    manifest = _write_parquet_tables(output_dir, run_dir, topic_types, messages)
    total_rows = sum(item['rows'] for item in manifest['topics'])
    print(f'Wrote {total_rows} rows across {len(manifest["topics"])} topics '
          f'to {output_dir}')


if __name__ == '__main__':
    main()

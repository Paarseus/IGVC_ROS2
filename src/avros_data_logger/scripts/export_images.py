#!/usr/bin/env python3
"""Export camera images from a completed ROS 2 bag.

RGB images are written as JPEG. Thermal images are written as PNG so 16-bit
thermal values are not lost.
"""

import argparse
import csv
from pathlib import Path

import cv2
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


RGB_TOPIC = '/rgb_camera/image_raw'
THERMAL_TOPIC = '/thermal_camera/image_raw'
IMAGE_TYPE = 'sensor_msgs/msg/Image'


def _timestamp_ns(message, bag_timestamp_ns):
    stamp = message.header.stamp
    value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return value if value > 0 else int(bag_timestamp_ns)


def _thermal_image(image):
    """Prepare a thermal image for PNG while preserving uint16 values."""
    if image.dtype in ("uint8", "uint16"):
        return image
    scaled = cv2.normalize(image, None, 0, 65535, cv2.NORM_MINMAX)
    return scaled.astype('uint16')


def export_images(run_dir: Path, output_dir: Path, storage_id: str):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(run_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions('', ''),
    )
    topics = {item.name: item.type for item in reader.get_all_topics_and_types()}
    image_topics = [topic for topic in (RGB_TOPIC, THERMAL_TOPIC)
                    if topics.get(topic) == IMAGE_TYPE]
    if not image_topics:
        raise RuntimeError('No RGB or thermal Image topics were found')

    message_type = get_message(IMAGE_TYPE)
    bridge = CvBridge()
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / 'rgb').mkdir(exist_ok=True)
    (output_dir / 'thermal').mkdir(exist_ok=True)
    manifest_rows = []
    counters = {topic: 0 for topic in image_topics}

    while reader.has_next():
        topic, raw_data, bag_timestamp_ns = reader.read_next()
        if topic not in image_topics:
            continue
        message = deserialize_message(raw_data, message_type)
        image = bridge.imgmsg_to_cv2(message, desired_encoding='passthrough')
        timestamp_ns = _timestamp_ns(message, bag_timestamp_ns)
        frame_id = counters[topic]
        counters[topic] += 1

        if topic == RGB_TOPIC:
            image = bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            relative_path = Path('rgb') / f'{frame_id:08d}_{timestamp_ns}.jpg'
            params = [cv2.IMWRITE_JPEG_QUALITY, 95]
        else:
            image = _thermal_image(image)
            relative_path = Path('thermal') / f'{frame_id:08d}_{timestamp_ns}.png'
            params = [cv2.IMWRITE_PNG_COMPRESSION, 3]

        path = output_dir / relative_path
        if not cv2.imwrite(str(path), image, params):
            raise RuntimeError(f'Could not write image: {path}')
        manifest_rows.append({
            'topic': topic,
            'frame_index': frame_id,
            'timestamp_ns': timestamp_ns,
            'path': str(relative_path),
            'encoding': message.encoding,
            'width': message.width,
            'height': message.height,
        })

    with (output_dir / 'images.csv').open('w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=manifest_rows[0].keys()
                                if manifest_rows else [
                                    'topic', 'frame_index', 'timestamp_ns',
                                    'path', 'encoding', 'width', 'height'])
        writer.writeheader()
        writer.writerows(manifest_rows)
    print(f'Exported {len(manifest_rows)} images to {output_dir}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--storage-id', default='mcap', choices=('mcap', 'sqlite3'))
    args = parser.parse_args()
    run_dir = args.run_dir.expanduser().resolve()
    if not run_dir.is_dir():
        parser.error(f'Run directory does not exist: {run_dir}')
    output_dir = args.output_dir or run_dir.parent.parent / 'silver' / run_dir.name / 'images'
    export_images(run_dir, output_dir.expanduser().resolve(), args.storage_id)


if __name__ == '__main__':
    main()

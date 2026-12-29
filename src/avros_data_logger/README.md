# AVROS Data Logger

This package provides two Bronze-layer components:

- `avros_camera_bridge`: captures the RGB and thermal UVC cameras with OpenCV
  and publishes ROS 2 `sensor_msgs/Image` topics.
- `avros_bronze_recorder`: provides a local Web UI and records raw ROS 2 topics
  to MCAP using `rosbag2`.

The Bronze recorder does not synchronize, resize, normalize, or otherwise
preprocess sensor data. Synchronization, Parquet conversion, quality checks,
and ML dataset creation belong to later Silver and Gold pipelines.

## Start the camera bridge

Set the devices in `config/cameras.yaml`. Stable `/dev/v4l/by-id/...` paths are
preferred over numeric camera indexes.

```bash
ros2 launch avros_data_logger cameras.launch.py
```

The default camera topics are:

```text
/rgb_camera/image_raw
/thermal_camera/image_raw
```

The bridge requests 30 Hz. Verify the actual device rate with:

```bash
ros2 topic hz /rgb_camera/image_raw
ros2 topic hz /thermal_camera/image_raw
```

## Start Bronze recording

Build and source the workspace:

```bash
colcon build --packages-select avros_data_logger --symlink-install
source install/setup.bash
```

Start the Web UI recorder:

```bash
ros2 launch avros_data_logger bronze_recorder.launch.py
```

Open this address in a browser:

```text
http://127.0.0.1:8080/
```

Use **Start recording** and **Stop recording**. Each run is saved below:

The Web UI also shows live readiness for the RGB camera, thermal camera, IMU,
wheel odometry, GNSS, and LiDAR. A sensor is ready when a message was received
within the configured timeout. GNSS additionally requires a valid fix; a GNSS
topic that is publishing `NO_FIX` is shown as not ready.

```text
data_logger/data/bronze/<run_id>/
  recording_0.mcap
  metadata.yaml
  manifest.json
```

By default, the path is `data_logger/data/bronze/<run_id>/` relative to the
directory from which the launch command is run. Override it with the launch
argument `output_directory:=/absolute/path` when needed.

## Recorded topics

The default raw topic set is:

```text
/rgb_camera/image_raw
/thermal_camera/image_raw
/imu/data
/gnss
/wheel_odom
/avros/actuator_command
/navigation/command
/velodyne_packets
/velodyne_points
/tf
/tf_static
/diagnostics
```

The navigation command is recorded for Conditional IL and ACT. The recorder
does not interpret the command value; that happens in the Silver/Gold pipeline.

## Important usage rule

Do not run another logger that opens the cameras directly. The intended flow is:

```text
camera_bridge_node
  -> ROS image topics
  -> avros_bronze_recorder
  -> raw MCAP Bronze recording
```

The old CSV/image logger was removed because it paired images and wrote
processed recording outputs during capture. The new Bronze recorder preserves
the original ROS messages for later reprocessing.

The Web UI also shows live RGB and thermal previews. These previews are created
in memory from the ROS image topics and are not written into the Bronze data.
The camera is still opened only once by `avros_camera_bridge`.

## Silver extraction

After a recording is complete, extract message metadata and scalar fields into
Parquet tables:

```bash
python3 scripts/silver_pipeline.py \
  --run-dir data_logger/data/bronze/<run_id>
```

The pipeline writes `data_logger/data/silver/<run_id>/`, with one Parquet file
per topic, a camera-aligned `synchronized.parquet`, a
`quality_report.json`, and a `silver_manifest.json`. Install `pyarrow` and
`pyyaml` if they are not already available. Large image and point-cloud
payloads stay in the Bronze MCAP; Silver records their timestamps and
metadata. If `/thermal_camera/image_raw` is present, the output also includes
thermal matches in `synchronized.parquet`. If thermal data is unavailable,
the thermal fields remain in the schema with null values.

**Keep in mind: the recorded camera images are raw ROS `sensor_msgs/Image`
messages, not JPEG images.**

Export image files after recording with:

```bash
python3 scripts/export_images.py \
  --run-dir data_logger/data/bronze/<run_id>
```

RGB frames are written as JPEGs, thermal frames as PNGs, and `images.csv`
contains the frame timestamps and file paths.

## Automatic Silver pipeline

Automatic processing is disabled by default in `config/auto.yaml`:

```yaml
automate_pipeline: false
```

Set it to `true` and rebuild the package. After each recording stops, the
recorder runs Silver first and then exports the camera files. Gold is not run.
Progress and errors are saved in:

```text
data_logger/data/bronze/<run_id>/automation.log
```

## Gold CSV export

Gold is currently run manually from the completed Silver output:

```bash
python3 src/avros_data_logger/scripts/gold_pipeline.py \
  --silver-dir data_logger/data/silver/<run_id>
```

The script writes:

```text
data_logger/data/gold/<run_id>/
  synchronized.csv
  il/il_samples.csv
  detection_3d/detection_samples.csv
  gold_manifest.json
```

The IL CSV keeps rows with IMU, wheel odometry, GNSS, and actuator data. The
3D-detection CSV keeps rows with RGB and LiDAR matches. All Silver columns are
kept so users can add or edit fields. Image columns contain file paths, not
image bytes.

## Silver Architecture

Silver is built around the RGB camera timeline. Each RGB frame becomes one row
in `synchronized.parquet`; other sensor messages are matched to that row using
the configured timestamp tolerances.

### Output files

- `synchronized.parquet` is the main camera-aligned dataset.
- `<topic_name>.parquet` stores extracted rows for non-camera topics.
- RGB camera metadata is included in `synchronized.parquet`; its image bytes
  remain in the Bronze MCAP.
- Thermal fields are included in `synchronized.parquet` and are null when no
  thermal camera messages are available.
- `quality_report.json` records missing messages, timing errors, frame gaps,
  and calibration-file status.
- `silver_manifest.json` records the source run, topic types, and output files.

### Fields in each topic table

- `topic` identifies the original ROS topic.
- `bag_timestamp_ns` is the rosbag record timestamp.
- `header_timestamp_ns` is the timestamp from the ROS message header, when it
  exists.
- `source_timestamp_ns` is the timestamp selected for synchronization.
- `corrected_timestamp_ns` includes the configured time offset.
- `source_row_index` points to the original row in that topic table.
- ROS message fields are flattened into simple columns.

### Fields in `synchronized.parquet`

- `frame_index` is the sequential RGB-frame number.
- `master_topic` identifies the synchronization topic.
- `master_timestamp_ns` is the corrected RGB timestamp.
- `thermal_available` shows whether thermal data was found in the run.
- `<topic>_matched` shows whether a topic was found within tolerance.
- `<topic>_match_error_ms` shows the time difference from the RGB frame.
- `<topic>_source_row_index` links to the matching topic-table row.
- `<topic>_timestamp_ns` stores the matched corrected timestamp.
- `<topic>_<field>` contains the matched ROS field value.

For example, IMU fields use names such as `imu_data_linear_acceleration_x`,
and LiDAR fields use names such as `velodyne_points_timestamp_ns`.

### Example synchronized row

One row represents one RGB frame and its closest valid sensor messages:

```json
{
  "frame_index": 128,
  "master_topic": "/rgb_camera/image_raw",
  "master_timestamp_ns": 1735438123456789000,
  "thermal_available": true,

  "rgb_camera_image_raw_matched": true,
  "rgb_camera_image_raw_match_error_ms": 0.0,
  "rgb_camera_image_raw_source_row_index": 128,
  "rgb_camera_image_raw_timestamp_ns": 1735438123456789000,
  "rgb_camera_image_raw_width": 640,
  "rgb_camera_image_raw_height": 480,

  "thermal_camera_image_raw_matched": true,
  "thermal_camera_image_raw_match_error_ms": 12.4,
  "thermal_camera_image_raw_source_row_index": 127,
  "thermal_camera_image_raw_timestamp_ns": 1735438123444389000,

  "imu_data_matched": true,
  "imu_data_match_error_ms": 3.1,
  "imu_data_linear_acceleration_x": 0.12,
  "imu_data_linear_acceleration_y": -0.04,
  "imu_data_angular_velocity_z": 0.01,

  "velodyne_points_matched": true,
  "velodyne_points_match_error_ms": 8.7,
  "velodyne_points_source_row_index": 64,

  "gnss_matched": false,
  "gnss_match_error_ms": null,
  "gnss_source_row_index": null
}
```

If a sensor is missing or outside its time tolerance, its match flag is
`false` and its matched values are `null`. The original message remains in the
topic Parquet table or Bronze MCAP.

## How to run Silver

Run Silver after the Bronze MCAP recording has stopped:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 src/avros_data_logger/scripts/silver_pipeline.py \
  --run-dir data_logger/data/bronze/<run_id>
```

The synchronized dataset is written to:

```text
data_logger/data/silver/<run_id>/synchronized.parquet
```

To also export camera files, run:

```bash
python3 src/avros_data_logger/scripts/export_images.py \
  --run-dir data_logger/data/bronze/<run_id>
```

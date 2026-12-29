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
`thermal_camera_image_raw.parquet` and thermal matches in
`synchronized.parquet`. The thermal Parquet table retains the raw image byte
payload; other large binary payloads remain in the Bronze MCAP.

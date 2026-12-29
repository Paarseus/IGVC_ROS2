"""Small Web UI and process manager for Bronze MCAP recordings.

This node deliberately does not synchronize, resize, or otherwise transform
sensor data.  It starts rosbag2 and stores the ROS messages exactly as they are
published on the selected topics.
"""

import json
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import cv2
from ament_index_python.packages import get_package_share_directory
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2


DEFAULT_TOPICS = [
    '/rgb_camera/image_raw',
    '/thermal_camera/image_raw',
    '/imu/data',
    '/gnss',
    '/wheel_odom',
    '/avros/actuator_command',
    '/navigation/command',
    '/velodyne_packets',
    '/velodyne_points',
    '/tf',
    '/tf_static',
    '/diagnostics',
]


_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>AVROS Bronze Recorder</title>
  <style>
    body { font-family: sans-serif; max-width: 900px; margin: 2rem auto;
           padding: 0 1rem; background: #181818; color: #eee; }
    button { font-size: 1rem; padding: .7rem 1.2rem; margin-right: .5rem; }
    .recording { color: #ffcc66; } .idle { color: #8ee28e; }
    pre { background: #252525; padding: 1rem; overflow: auto; }
    .warning { color: #ff9d9d; }
    .preview-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 1rem; }
    .preview { background: #000; min-height: 180px; text-align: center; }
    .preview img { max-width: 100%; max-height: 360px; }
    table { border-collapse: collapse; width: 100%; background: #252525; }
    th, td { padding: .5rem; border-bottom: 1px solid #444; text-align: left; }
    .ready { color: #8ee28e; } .not-ready { color: #ff9d9d; }
  </style>
</head>
<body>
  <h1>AVROS Bronze Recorder</h1>
  <p>Status: <strong id="status">loading...</strong></p>
  <p>Run: <code id="run">-</code></p>
  <p>Duration: <span id="duration">0 s</span></p>
  <button id="start" onclick="startRecording()">Start recording</button>
  <button id="stop" onclick="stopRecording()">Stop recording</button>
  <p id="message"></p>
  <div class="preview-grid">
    <div class="preview"><h2>RGB</h2>
      <img id="rgb" alt="RGB preview"><p id="rgb-empty">No RGB frame</p>
    </div>
    <div class="preview"><h2>Thermal</h2>
      <img id="thermal" alt="Thermal preview"><p id="thermal-empty">No thermal frame</p>
    </div>
  </div>
  <h2>Sensor readiness</h2>
  <table>
    <thead><tr><th>Sensor</th><th>Status</th><th>Age</th><th>Details</th></tr></thead>
    <tbody id="health"><tr><td colspan="4">loading...</td></tr></tbody>
  </table>
  <h2>Topics</h2>
  <pre id="topics">loading...</pre>
  <script>
    async function request(path) {
      const response = await fetch(path, {method: 'POST'});
      const body = await response.json();
      document.getElementById('message').textContent = body.message || '';
      refresh();
    }
    function startRecording() { request('/record/start'); }
    function stopRecording() { request('/record/stop'); }
    async function refresh() {
      const response = await fetch('/status?t=' + Date.now());
      const s = await response.json();
      const status = document.getElementById('status');
      status.textContent = s.recording ? 'RECORDING' : s.state;
      status.className = s.recording ? 'recording' : 'idle';
      document.getElementById('run').textContent = s.run_id || '-';
      document.getElementById('duration').textContent = s.duration_seconds + ' s';
      document.getElementById('start').disabled = s.recording;
      document.getElementById('stop').disabled = !s.recording;
      document.getElementById('topics').textContent = s.topics.join('\\n');
      updatePreview('rgb', s.rgb_available);
      updatePreview('thermal', s.thermal_available);
      const health = document.getElementById('health');
      health.innerHTML = Object.entries(s.sensors).map(([name, value]) => {
        const state = value.ready ? 'READY' : 'NOT READY';
        const cls = value.ready ? 'ready' : 'not-ready';
        return `<tr><td>${name}</td><td class="${cls}">${state}</td>` +
          `<td>${value.age_ms === null ? '-' : value.age_ms + ' ms'}</td>` +
          `<td>${value.details}</td></tr>`;
      }).join('');
    }
    function updatePreview(name, available) {
      const image = document.getElementById(name);
      const empty = document.getElementById(name + '-empty');
      image.style.display = available ? 'block' : 'none';
      empty.style.display = available ? 'none' : 'block';
      if (available) image.src = '/frame/' + name + '.jpg?t=' + Date.now();
    }
    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>"""


class _WebServer(ThreadingHTTPServer):
    allow_reuse_address = True

    def __init__(self, address, handler, manager):
        self.manager = manager
        super().__init__(address, handler)


class _WebHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/':
            self._send(200, 'text/html; charset=utf-8', _HTML.encode())
        elif path == '/status':
            body = json.dumps(self.server.manager.status()).encode()
            self._send(200, 'application/json', body)
        elif path == '/frame/rgb.jpg':
            self._send_frame(self.server.manager.preview('rgb'))
        elif path == '/frame/thermal.jpg':
            self._send_frame(self.server.manager.preview('thermal'))
        else:
            self._send(404, 'text/plain', b'Not found')

    def _send_frame(self, body):
        if body is None:
            self._send(404, 'text/plain', b'No frame available')
        else:
            self._send(200, 'image/jpeg', body)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            if path == '/record/start':
                message = self.server.manager.start_recording()
                self._json(200, {'message': message})
            elif path == '/record/stop':
                message = self.server.manager.stop_recording()
                self._json(200, {'message': message})
            else:
                self._json(404, {'message': 'Not found'})
        except Exception as exc:
            self._json(500, {'message': str(exc)})

    def _json(self, status, body):
        self._send(status, 'application/json', json.dumps(body).encode())

    def _send(self, status, content_type, body):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args):
        return


class RecordingManagerNode(Node):
    """Start and stop a raw rosbag2 MCAP Bronze recording from a Web UI."""

    def __init__(self):
        super().__init__('avros_bronze_recorder')
        self.declare_parameter('output_directory', 'data_logger/data/bronze')
        self.declare_parameter('web_bind_address', '127.0.0.1')
        self.declare_parameter('web_port', 8080)
        self.declare_parameter('topics', DEFAULT_TOPICS)
        self.declare_parameter('automate_pipeline', False)

        output = Path(str(self.get_parameter('output_directory').value)).expanduser()
        self._output = output if output.is_absolute() else Path.cwd() / output
        self._bind = str(self.get_parameter('web_bind_address').value)
        self._port = int(self.get_parameter('web_port').value)
        self._topics = [str(topic) for topic in self.get_parameter('topics').value]
        self._automate_pipeline = bool(
            self.get_parameter('automate_pipeline').value)
        self._lock = threading.Lock()
        self._preview_lock = threading.Lock()
        self._bridge = CvBridge()
        self._preview_frames = {'rgb': None, 'thermal': None}
        self._health_lock = threading.Lock()
        self._sensor_timeout_ns = int(
            float(self.declare_parameter('sensor_timeout_seconds', 2.0).value)
            * 1e9)
        self._sensor_last_seen = {
            'RGB camera': None,
            'Thermal camera': None,
            'IMU': None,
            'Wheel odometry': None,
            'GNSS': None,
            'LiDAR': None,
        }
        self._gnss_fix_status = None
        self._process = None
        self._run_id = None
        self._run_dir = None
        self._started_ns = None
        self._server = _WebServer((self._bind, self._port), _WebHandler, self)
        self._server_thread = threading.Thread(
            target=self._server.serve_forever, daemon=True)
        self._server_thread.start()
        self.create_subscription(
            Image, '/rgb_camera/image_raw',
            lambda msg: self._on_image('rgb', msg), qos_profile_sensor_data)
        self.create_subscription(
            Image, '/thermal_camera/image_raw',
            lambda msg: self._on_image('thermal', msg), qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu/data', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/wheel_odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(
            NavSatFix, '/gnss', self._on_gnss, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, '/velodyne_points', self._on_lidar,
            qos_profile_sensor_data)
        self.get_logger().info(
            f'Bronze Web UI: http://{self._bind}:{self._port}/')

    def _on_image(self, name, msg):
        """Create an in-memory preview; the original ROS image is untouched."""
        try:
            sensor_name = 'RGB camera' if name == 'rgb' else 'Thermal camera'
            self._mark_sensor(sensor_name)
            image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if name == 'thermal' and image.dtype != 'uint8':
                image = cv2.normalize(image, None, 0, 255, cv2.NORM_MINMAX)
                image = image.astype('uint8')
            if image.ndim == 2:
                preview = image
            elif image.shape[2] == 4:
                preview = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
            else:
                preview = image
            ok, encoded = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                with self._preview_lock:
                    self._preview_frames[name] = encoded.tobytes()
        except Exception as exc:
            self.get_logger().warning(
                f'Could not create {name} preview: {exc}',
                throttle_duration_sec=5.0)

    def _mark_sensor(self, name):
        with self._health_lock:
            self._sensor_last_seen[name] = time.monotonic_ns()

    def _on_imu(self, _msg):
        self._mark_sensor('IMU')

    def _on_odom(self, _msg):
        self._mark_sensor('Wheel odometry')

    def _on_gnss(self, msg):
        self._mark_sensor('GNSS')
        with self._health_lock:
            self._gnss_fix_status = int(msg.status.status)

    def _on_lidar(self, _msg):
        self._mark_sensor('LiDAR')

    def _sensor_status(self):
        now = time.monotonic_ns()
        with self._health_lock:
            last_seen = dict(self._sensor_last_seen)
            gnss_fix_status = self._gnss_fix_status

        result = {}
        for name, timestamp in last_seen.items():
            age_ms = None if timestamp is None else int((now - timestamp) / 1e6)
            recent = timestamp is not None and now - timestamp <= self._sensor_timeout_ns
            details = 'message received recently' if recent else 'no recent message'
            ready = recent
            if name == 'GNSS':
                if not recent:
                    details = 'no recent GNSS message'
                elif gnss_fix_status is None or gnss_fix_status < 0:
                    ready = False
                    details = f'no valid fix (status={gnss_fix_status})'
                else:
                    details = f'valid fix (status={gnss_fix_status})'
            result[name] = {
                'ready': ready,
                'age_ms': age_ms,
                'details': details,
            }
        return result

    def preview(self, name):
        with self._preview_lock:
            return self._preview_frames.get(name)

    @staticmethod
    def _utc_now():
        return datetime.now(timezone.utc).isoformat()

    def _new_run(self):
        timestamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S')
        run_id = f'{timestamp}_{int(time.time() * 1000) % 1000:03d}'
        run_dir = self._output / run_id
        self._output.mkdir(parents=True, exist_ok=True)
        if run_dir.exists():
            raise RuntimeError(f'Run directory already exists: {run_dir}')
        return run_id, run_dir

    def _write_manifest(self, completed=False):
        manifest = {
            'run_id': self._run_id,
            'storage_format': 'rosbag2_mcap',
            'completed': completed,
            'software_synchronization': True,
            'started_at_utc': self._started_at,
            'ended_at_utc': self._utc_now() if completed else None,
            'topics': self._topics,
        }
        path = self._run_dir / 'manifest.json'
        path.write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')

    def start_recording(self):
        with self._lock:
            if self._process is not None and self._process.poll() is None:
                return 'A recording is already active.'
            self._run_id, self._run_dir = self._new_run()
            self._started_ns = time.monotonic_ns()
            self._started_at = self._utc_now()
            command = [
                'ros2', 'bag', 'record', '--storage', 'mcap',
                '-o', str(self._run_dir), *self._topics,
            ]
            self._process = subprocess.Popen(
                command,
                start_new_session=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.STDOUT,
            )
            deadline = time.monotonic() + 5.0
            while not self._run_dir.exists() and time.monotonic() < deadline:
                if self._process.poll() is not None:
                    raise RuntimeError(
                        f'rosbag2 exited with code {self._process.returncode}')
                time.sleep(0.05)
            if not self._run_dir.exists():
                raise RuntimeError('rosbag2 did not create the run directory')
            self._write_manifest(completed=False)
            self.get_logger().info(f'Started Bronze recording {self._run_id}')
            return f'Started {self._run_id}.'

    def stop_recording(self):
        with self._lock:
            if self._process is None or self._process.poll() is not None:
                return 'No recording is active.'
            process = self._process
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
            self._write_manifest(completed=True)
            run_id = self._run_id
            run_dir = self._run_dir
            self._process = None
            self.get_logger().info(f'Finished Bronze recording {run_id}')
            if self._automate_pipeline:
                threading.Thread(
                    target=self._run_automation,
                    args=(run_dir,),
                    daemon=True,
                ).start()
                return f'Finished {run_id}; Silver processing started.'
            return f'Finished {run_id}.'

    def _run_automation(self, run_dir):
        try:
            script = Path(get_package_share_directory('avros_data_logger')) \
                / 'scripts' / 'automate.py'
            result = subprocess.run(
                [sys.executable, str(script), '--run-dir', str(run_dir)],
                cwd=str(run_dir),
                check=False,
            )
            if result.returncode == 0:
                self.get_logger().info(
                    f'Silver processing completed for {run_dir.name}')
            else:
                self.get_logger().error(
                    f'Silver processing failed for {run_dir.name} '
                    f'with code {result.returncode}')
        except Exception as exc:
            self.get_logger().error(f'Could not start Silver processing: {exc}')

    def status(self):
        with self._lock:
            recording = self._process is not None and self._process.poll() is None
            duration = 0
            if recording and self._started_ns is not None:
                duration = int((time.monotonic_ns() - self._started_ns) / 1e9)
            return {
                'recording': recording,
                'state': 'RECORDING' if recording else 'IDLE',
                'run_id': self._run_id if recording else None,
                'duration_seconds': duration,
                'topics': self._topics,
                'rgb_available': self.preview('rgb') is not None,
                'thermal_available': self.preview('thermal') is not None,
                'sensors': self._sensor_status(),
            }

    def destroy_node(self):
        try:
            self.stop_recording()
        finally:
            self._server.shutdown()
            self._server.server_close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RecordingManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


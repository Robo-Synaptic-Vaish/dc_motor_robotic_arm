import csv
import json
import math
import os
import re
import threading
import time
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import Parameter as RosParameter
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String


CSV_HEADERS = [
    'sim_time_s',
    'elapsed_time_s',
    'shoulder_pos_rad',
    'shoulder_pos_deg',
    'shoulder_vel_rads',
    'target_speed_rads',
    'speed_error_rads',
    'voltage_V',
    'current_A',
    'back_emf_V',
    'motor_torque_Nm',
    'load_torque_Nm',
    'net_torque_Nm',
    'applied_effort_Nm',
    'disturbance_active',
    'at_limit',
    'base_yaw_rad',
    'elbow_pitch_rad',
    'wrist_pitch_rad',
    'gripper_left_m',
    'gripper_right_m',
]


class DashboardNode(Node):
    """ROS 2 bridge node serving live HTTP/SSE telemetry and CSV recording."""

    def __init__(self):
        super().__init__('dc_motor_dashboard')

        self.declare_parameter('port', 8090)
        self.declare_parameter('data_dir', '/mnt/c/Users/reena/amr-fleet-sim/data/dc_motor_arm')
        self.port = int(self.get_parameter('port').value)
        self.data_dir = str(self.get_parameter('data_dir').value)
        os.makedirs(self.data_dir, exist_ok=True)

        self.web_dir = self._resolve_web_dir()

        # Shared state protected by lock
        self.lock = threading.Lock()
        self.joint_positions = {}
        self.joint_velocities = {}
        self.joint_stamp_sec = None
        self.last_joint_rx_wall = 0.0

        self.motor_data = None
        self.last_motor_rx_wall = 0.0

        # Recording state
        self.recording = False
        self.csv_file = None
        self.csv_writer = None
        self.current_csv_path = None
        self.current_csv_name = None
        self.last_recorded_csv_name = None
        self.record_sample_count = 0
        self.record_start_sim_time = None
        self.last_recorded_sim_time = None
        self.record_duration_s = 0.0

        # ROS 2 Subscriptions (read-only telemetry)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_callback, 10
        )
        self.telemetry_sub = self.create_subscription(
            String, '/motor/telemetry', self.telemetry_callback, 10
        )

        # Target speed publisher (commands dc_motor_model, NEVER effort directly)
        self.target_speed_pub = self.create_publisher(
            Float64, '/motor/target_speed', 10
        )
        self.param_client = self.create_client(
            SetParameters, '/dc_motor_model/set_parameters'
        )

        self.get_logger().info(
            f'Dashboard node ready. Web dir: {self.web_dir}, Data dir: {self.data_dir}'
        )

    def _resolve_web_dir(self) -> str:
        try:
            share_dir = get_package_share_directory('dc_motor_arm')
            candidate = os.path.join(share_dir, 'web')
            if os.path.isdir(candidate):
                return candidate
        except Exception:
            pass
        return os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'web'))

    def joint_callback(self, msg: JointState):
        now_wall = time.monotonic()
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    self.joint_positions[name] = float(msg.position[i])
                if i < len(msg.velocity):
                    self.joint_velocities[name] = float(msg.velocity[i])
            self.joint_stamp_sec = stamp_sec
            self.last_joint_rx_wall = now_wall

    def telemetry_callback(self, msg: String):
        now_wall = time.monotonic()
        try:
            parsed = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        with self.lock:
            self.motor_data = parsed
            self.last_motor_rx_wall = now_wall
            if self.recording and self.csv_writer is not None:
                self._record_sample_locked(parsed)

    def _record_sample_locked(self, m: dict):
        sim_time = m.get('sim_time')
        if sim_time is None:
            return

        # Prevent duplicate samples on paused Gazebo or duplicate callbacks
        if self.last_recorded_sim_time is not None:
            if sim_time == self.last_recorded_sim_time:
                return
            if sim_time < self.last_recorded_sim_time:
                # Simulation reset detected: reset monotonic baseline cleanly
                self.record_start_sim_time = sim_time

        if self.record_start_sim_time is None:
            self.record_start_sim_time = sim_time

        self.last_recorded_sim_time = sim_time
        self.record_duration_s = max(0.0, sim_time - self.record_start_sim_time)

        pos_rad = m.get('position')
        pos_deg = math.degrees(pos_rad) if pos_rad is not None else ''

        def fmt(val):
            return '' if val is None else val

        row = [
            fmt(sim_time),
            fmt(m.get('elapsed_time')),
            fmt(pos_rad),
            fmt(round(pos_deg, 4) if pos_deg != '' else ''),
            fmt(m.get('velocity')),
            fmt(m.get('target_speed')),
            fmt(m.get('speed_error')),
            fmt(m.get('voltage')),
            fmt(m.get('current')),
            fmt(m.get('back_emf')),
            fmt(m.get('motor_torque')),
            fmt(m.get('load_torque')),
            fmt(m.get('net_torque')),
            fmt(m.get('applied_effort')),
            fmt(m.get('disturbance_active')),
            fmt(m.get('at_limit')),
            fmt(self.joint_positions.get('base_yaw_joint')),
            fmt(self.joint_positions.get('elbow_pitch_joint')),
            fmt(self.joint_positions.get('wrist_pitch_joint')),
            fmt(self.joint_positions.get('gripper_left_joint')),
            fmt(self.joint_positions.get('gripper_right_joint')),
        ]
        self.csv_writer.writerow(row)
        self.csv_file.flush()
        self.record_sample_count += 1

    def start_recording(self, experiment_name: str) -> dict:
        safe_name = re.sub(r'[^a-zA-Z0-9_-]+', '_', experiment_name.strip() or 'experiment')
        safe_name = safe_name.strip('_') or 'experiment'
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f'{safe_name}_{stamp}.csv'
        path = os.path.join(self.data_dir, filename)

        with self.lock:
            if self.recording:
                self._stop_recording_locked()
            self.csv_file = open(path, 'w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(CSV_HEADERS)
            self.csv_file.flush()
            self.recording = True
            self.current_csv_path = path
            self.current_csv_name = filename
            self.last_recorded_csv_name = filename
            self.record_sample_count = 0
            self.record_start_sim_time = None
            self.last_recorded_sim_time = None
            self.record_duration_s = 0.0

        return {'recording': True, 'filename': filename, 'path': path}

    def _stop_recording_locked(self) -> dict:
        if self.csv_file is not None:
            try:
                self.csv_file.flush()
                self.csv_file.close()
            except Exception:
                pass
        res = {
            'recording': False,
            'filename': self.current_csv_name,
            'sample_count': self.record_sample_count,
            'duration_s': round(self.record_duration_s, 3),
        }
        self.recording = False
        self.csv_file = None
        self.csv_writer = None
        return res

    def stop_recording(self) -> dict:
        with self.lock:
            return self._stop_recording_locked()

    def set_target_speed(self, speed: float):
        msg = Float64()
        msg.data = max(-5.0, min(5.0, float(speed)))
        self.target_speed_pub.publish(msg)

    def set_load_disturbance(self, enabled: bool) -> bool:
        if not self.param_client.wait_for_service(timeout_sec=0.5):
            return False
        req = SetParameters.Request()
        param = RosParameter()
        param.name = 'enable_load_disturbance'
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_BOOL,
            bool_value=bool(enabled),
        )
        req.parameters = [param]
        self.param_client.call_async(req)
        return True

    def get_snapshot(self) -> dict:
        now_wall = time.monotonic()
        with self.lock:
            gazebo_connected = (now_wall - self.last_joint_rx_wall) < 2.0
            motor_connected = (now_wall - self.last_motor_rx_wall) < 2.0

            motor = self.motor_data if motor_connected else None
            joints = dict(self.joint_positions) if gazebo_connected else {}
            joint_vels = dict(self.joint_velocities) if gazebo_connected else {}

            sim_time = None
            if motor is not None and motor.get('sim_time') is not None:
                sim_time = motor['sim_time']
            elif gazebo_connected and self.joint_stamp_sec is not None:
                sim_time = round(self.joint_stamp_sec, 4)

            return {
                'status': {
                    'ros_connected': rclpy.ok(),
                    'gazebo_connected': gazebo_connected,
                    'motor_connected': motor_connected,
                    'sim_time': sim_time,
                },
                'motor': motor,
                'joints': joints,
                'joint_velocities': joint_vels,
                'recording': {
                    'active': self.recording,
                    'filename': self.current_csv_name or self.last_recorded_csv_name,
                    'sample_count': self.record_sample_count,
                    'duration_s': round(self.record_duration_s, 3),
                },
            }


def make_handler(node: DashboardNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _send_json(self, status_code: int, payload: dict):
            body = json.dumps(payload).encode('utf-8')
            self.send_response(status_code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _send_file(self, filepath: str, content_type: str):
            if not os.path.isfile(filepath):
                self.send_error(HTTPStatus.NOT_FOUND, 'File not found')
                return
            with open(filepath, 'rb') as f:
                data = f.read()
            self.send_response(HTTPStatus.OK)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path

            if path == '/' or path == '/index.html':
                self._send_file(
                    os.path.join(node.web_dir, 'index.html'), 'text/html; charset=utf-8'
                )
            elif path == '/style.css':
                self._send_file(
                    os.path.join(node.web_dir, 'style.css'), 'text/css; charset=utf-8'
                )
            elif path == '/app.js':
                self._send_file(
                    os.path.join(node.web_dir, 'app.js'),
                    'application/javascript; charset=utf-8',
                )
            elif path == '/api/snapshot':
                self._send_json(HTTPStatus.OK, node.get_snapshot())
            elif path == '/api/stream':
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                try:
                    while rclpy.ok():
                        snap = node.get_snapshot()
                        chunk = f"data: {json.dumps(snap)}\n\n".encode('utf-8')
                        self.wfile.write(chunk)
                        self.wfile.flush()
                        time.sleep(0.1)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            elif path == '/api/record/download':
                qs = parse_qs(parsed.query)
                req_name = qs.get('file', [None])[0]
                with node.lock:
                    target_name = req_name or node.last_recorded_csv_name
                if not target_name:
                    self._send_json(HTTPStatus.NOT_FOUND, {'error': 'No recording available'})
                    return
                safe_base = os.path.basename(target_name)
                csv_path = os.path.join(node.data_dir, safe_base)
                if not os.path.isfile(csv_path):
                    self._send_json(HTTPStatus.NOT_FOUND, {'error': 'CSV file not found'})
                    return
                with open(csv_path, 'rb') as f:
                    data = f.read()
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/csv; charset=utf-8')
                self.send_header(
                    'Content-Disposition', f'attachment; filename="{safe_base}"'
                )
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(HTTPStatus.NOT_FOUND, 'Not found')

        def do_POST(self):
            length = int(self.headers.get('Content-Length', 0))
            raw = self.rfile.read(length) if length > 0 else b'{}'
            try:
                body = json.loads(raw.decode('utf-8'))
            except json.JSONDecodeError:
                body = {}

            if self.path == '/api/record/start':
                exp = str(body.get('experiment', 'experiment'))
                res = node.start_recording(exp)
                self._send_json(HTTPStatus.OK, res)
            elif self.path == '/api/record/stop':
                res = node.stop_recording()
                self._send_json(HTTPStatus.OK, res)
            elif self.path == '/api/motor/target_speed':
                try:
                    speed = float(body.get('speed', 0.0))
                except (TypeError, ValueError):
                    self._send_json(HTTPStatus.BAD_REQUEST, {'error': 'Invalid speed'})
                    return
                node.set_target_speed(speed)
                self._send_json(HTTPStatus.OK, {'target_speed': speed})
            elif self.path == '/api/motor/disturbance':
                enabled = bool(body.get('enabled', True))
                ok = node.set_load_disturbance(enabled)
                self._send_json(HTTPStatus.OK, {'enabled': enabled, 'applied': ok})
            else:
                self.send_error(HTTPStatus.NOT_FOUND, 'Not found')

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()

    server = ThreadingHTTPServer(('0.0.0.0', node.port), make_handler(node))
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    node.get_logger().info(f'Dashboard HTTP/SSE server listening on http://localhost:{node.port}')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_recording()
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

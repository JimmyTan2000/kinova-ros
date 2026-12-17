#!/usr/bin/env python3
import json
import threading
from collections import deque
from datetime import datetime, timezone
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, String

from api.robot_events_bridge import RobotEventsBridge


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def utc_date_key() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%d")


class ApiBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__('api_bridge')

        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.host = self.get_parameter('host').value
        self.port = int(self.get_parameter('port').value)

        self.command_pub = self.create_publisher(String, '/api/robot_commands', 10)
        self.reset_pub = self.create_publisher(Bool, '/kitchen/reset', 10)

        self.create_subscription(String, '/api/robot_events', self.robot_event_cb, 10)
        self.create_subscription(Bool, '/kitchen/human_present', self.human_cb, 10)
        self.create_subscription(Point, '/kitchen/spice_location_xyz', self.spice_cb, 10)

        self._lock = threading.Lock()
        self._events = deque(maxlen=500)
        self._task_status = {}
        self._idempotency = {}
        self._human_detected = False
        self._last_spice = None
        self._machine_status = "idle"
        self._fault_code = None
        self._last_heartbeat_at = utc_now_iso()
        self._cycle_count_today = 0
        self._cycle_count_date = utc_date_key()
        self._current_step = None

        self._http_server = None
        self._http_thread = None

        self._robot_events_bridge = RobotEventsBridge(self)

        self.get_logger().info(f'API bridge configured for {self.host}:{self.port}')

    def start_http(self) -> None:
        handler = self._make_handler()
        self._http_server = ThreadingHTTPServer((self.host, self.port), handler)
        self._http_thread = threading.Thread(target=self._http_server.serve_forever, daemon=True)
        self._http_thread.start()
        self.get_logger().info(f'HTTP server listening on {self.host}:{self.port}')

    def stop_http(self) -> None:
        if self._http_server is not None:
            self._http_server.shutdown()
            self._http_server.server_close()
            self.get_logger().info('HTTP server stopped')

    def robot_event_cb(self, msg: String) -> None:
        event = {
            'source': 'ros_topic',
            'raw': msg.data,
            'received_at': utc_now_iso(),
        }

        parsed = None
        try:
            parsed = json.loads(msg.data)
            event['parsed'] = parsed
        except json.JSONDecodeError:
            pass
        if not isinstance(parsed, dict):
            parsed = None

        with self._lock:
            self._events.append(event)
            self._last_heartbeat_at = utc_now_iso()
            if parsed is not None:
                task_id = parsed.get('task_id')
                event_type = parsed.get('event_type')
                status = parsed.get('status')
                fault_code = parsed.get('fault_code')
                phase = parsed.get('phase')
                step = parsed.get('step')

                # A rejected command says nothing about what the robot is doing.
                if event_type != "rejected":
                    if status:
                        self._machine_status = str(status).lower()
                    self._fault_code = str(fault_code) if fault_code else None
                if step:
                    self._current_step = str(step)
                if phase == "sequence.complete":
                    self._current_step = None
                if event_type in {"fault", "error", "failed"}:
                    self._machine_status = "error"
                    self._current_step = None

                if event_type in {"succeeded", "success", "completed"}:
                    current_key = utc_date_key()
                    if self._cycle_count_date != current_key:
                        self._cycle_count_date = current_key
                        self._cycle_count_today = 0
                    self._cycle_count_today += 1
                    self._current_step = None

                if task_id and event_type:
                    if task_id in self._task_status:
                        self._task_status[task_id]['status'] = event_type
                        self._task_status[task_id]['updated_at'] = utc_now_iso()

    def human_cb(self, msg: Bool) -> None:
        with self._lock:
            self._human_detected = bool(msg.data)
            self._last_heartbeat_at = utc_now_iso()

    def spice_cb(self, msg: Point) -> None:
        with self._lock:
            self._last_spice = {'x': msg.x, 'y': msg.y, 'z': msg.z, 'updated_at': utc_now_iso()}
            self._last_heartbeat_at = utc_now_iso()

    def publish_command(self, payload: dict) -> dict:
        if not isinstance(payload, dict):
            raise ValueError('JSON body must be an object')

        task_id = payload.get('task_id')
        if not task_id:
            raise ValueError('task_id is required')

        idempotency_key = payload.get('idempotency_key')
        if idempotency_key:
            with self._lock:
                existing_task_id = self._idempotency.get(idempotency_key)
                if existing_task_id:
                    return {
                        'accepted': True,
                        'task_id': existing_task_id,
                        'status': self._task_status.get(existing_task_id, {}).get('status', 'accepted'),
                        'idempotent_replay': True,
                    }

        envelope = dict(payload)
        envelope['received_at'] = utc_now_iso()
        message = String()
        message.data = json.dumps(envelope)

        # Register the task before publishing so that a fast reply is not lost.
        with self._lock:
            self._last_heartbeat_at = utc_now_iso()
            self._task_status[task_id] = {
                'task_id': task_id,
                'brew_job_id': payload.get('brew_job_id'),
                'task_type': payload.get('task_type'),
                'status': 'accepted',
                'received_at': envelope['received_at'],
                'updated_at': envelope['received_at'],
            }
            if idempotency_key:
                self._idempotency[idempotency_key] = task_id

        self.command_pub.publish(message)

        return {
            'accepted': True,
            'task_id': task_id,
            'status': 'accepted',
            'idempotent_replay': False,
        }

    def publish_reset(self) -> dict:
        message = Bool()
        message.data = True
        self.reset_pub.publish(message)
        with self._lock:
            self._last_heartbeat_at = utc_now_iso()
        return {'accepted': True, 'published_at': utc_now_iso()}

    def get_state(self) -> dict:
        with self._lock:
            current_key = utc_date_key()
            if self._cycle_count_date != current_key:
                self._cycle_count_date = current_key
                self._cycle_count_today = 0
            return {
                'status': self._machine_status,
                'cycle_count_today': self._cycle_count_today,
                'fault_code': self._fault_code,
                'human_detected': self._human_detected,
                'last_spice_location': self._last_spice,
                'current_step': self._current_step,
                'last_heartbeat_at': self._last_heartbeat_at,
                'time': utc_now_iso(),
                'source': 'ros',
            }

    def get_events(self, limit: int) -> list:
        with self._lock:
            return list(self._events)[-limit:]

    def get_task(self, task_id: str):
        with self._lock:
            return self._task_status.get(task_id)

    def _make_handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def _send_json(self, code: int, body: dict) -> None:
                data = json.dumps(body).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def _parse_json_body(self):
                length = int(self.headers.get('Content-Length', '0'))
                if length == 0:
                    return {}
                raw = self.rfile.read(length)
                return json.loads(raw.decode('utf-8'))

            def log_message(self, fmt, *args):
                node.get_logger().info('HTTP: ' + fmt % args)

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path

                if path == '/health':
                    self._send_json(HTTPStatus.OK, {
                        'ok': True,
                        'node': node.get_name(),
                        'time': utc_now_iso(),
                    })
                    return

                if path == '/state':
                    self._send_json(HTTPStatus.OK, node.get_state())
                    return

                if path == '/events':
                    query = parse_qs(parsed.query)
                    try:
                        limit = int(query.get('limit', ['50'])[0])
                    except ValueError:
                        limit = 50
                    limit = max(1, min(limit, 500))
                    self._send_json(HTTPStatus.OK, {'events': node.get_events(limit)})
                    return

                if path.startswith('/robot-commands/'):
                    task_id = path.rsplit('/', 1)[-1]
                    status = node.get_task(task_id)
                    if status is None:
                        self._send_json(HTTPStatus.NOT_FOUND, {'error': 'task_id not found'})
                    else:
                        self._send_json(HTTPStatus.OK, status)
                    return

                self._send_json(HTTPStatus.NOT_FOUND, {'error': 'not found'})

            def do_POST(self):
                parsed = urlparse(self.path)

                try:
                    body = self._parse_json_body()
                except json.JSONDecodeError:
                    self._send_json(HTTPStatus.BAD_REQUEST, {'error': 'invalid JSON body'})
                    return

                if parsed.path == '/robot-commands':
                    try:
                        out = node.publish_command(body)
                    except ValueError as exc:
                        self._send_json(HTTPStatus.BAD_REQUEST, {'error': str(exc)})
                        return
                    self._send_json(HTTPStatus.ACCEPTED, out)
                    return

                if parsed.path == '/reset':
                    out = node.publish_reset()
                    self._send_json(HTTPStatus.ACCEPTED, out)
                    return

                self._send_json(HTTPStatus.NOT_FOUND, {'error': 'not found'})

        return Handler


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ApiBridgeNode()
    node.start_http()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_http()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Local ROS feedback view with explicit, per-device driver lifecycle.

Source ~/G-Robot/setup.bash, then run python3 studio_bridge.py [--ros-args
-p image_topic:=/camera/color/image_raw]. Default: /camera/camera/color/image_raw.
Open http://127.0.0.1:8765/. The image topic must be the mounted D435i's raw
colour stream. There is no fixed camera topic in real_robot.launch.py. Image
source, TF and robot calibration must be verified on site. No RGB/depth fusion,
perception, measured quality assessment or motion commands are provided.

Scan points and current pose are independent samples, not a time-aligned map.
Use /scan_stationary as scan_topic if that is the mapping input. The project
can provide nominal or axis-constrained odom. The ROS domain may include mocks.
"""

import json
import re
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from devices import Devices, NODES, PRIVATE
from telemetry import Telemetry, as_jpeg, binding, grid, joints, sample_age, scan_xy, xyz_yaw

HOST, PORT = '127.0.0.1', 8765
ROOT = Path(__file__).resolve().parent
ASSETS = {'/': 'ui/index.html', '/ui/index.html': 'ui/index.html',
          '/resources/model.js': 'resources/model.js',
          '/src/slab.js': 'src/slab.js',
          '/src/studio.js': 'src/studio.js', '/src/renderer.js': 'src/renderer.js'}
for file in ('studio.css', 'controls.js', 'live.js', 'radar.js'):
    ASSETS['/' + file] = ASSETS['/ui/' + file] = 'ui/' + file


def response_for(url, cache, headers=None):
    """Resolve exact paths only. No file browsing, user-specified paths or proxy."""
    path, _, query = url.partition('?')
    if path in ASSETS:
        file = ROOT / ASSETS[path]
        if file.is_file() and file.resolve().is_relative_to(ROOT):
            mime = {'.html': 'text/html', '.css': 'text/css', '.js': 'text/javascript'}
            return 200, mime[file.suffix] + '; charset=utf-8', file.read_bytes()
    elif path in ('/api/state', '/api/map', '/api/frame.jpg'):
        if path == '/api/frame.jpg':
            if query and not re.fullmatch(r'seq=[1-9][0-9]{0,18}', query):
                return 400, 'application/json', b'{"error":"Invalid frame sequence"}'
            item = cache.frame_sample(int(query[4:]) if query else None)
            if item:
                if headers is not None:
                    headers['X-Frame-Seq'] = str(item['seq'])
                    if item.get('stamp_ns') is not None:
                        headers['X-ROS-Stamp-Ns'] = item['stamp_ns']
                return 200, 'image/jpeg', item['jpeg']
        else:
            obj = cache.state() if path == '/api/state' else cache.map()
            if obj is not None:
                return 200, 'application/json', json.dumps(
                    obj, allow_nan=False, separators=(',', ':')).encode()
        return 503, 'application/json', b'{"fresh":false}'
    return 404, 'text/plain', b'Not found'


class Handler(BaseHTTPRequestHandler):
    timeout = 5

    def do_GET(self):
        if self.headers.get('Host') not in (f'{HOST}:{PORT}', f'localhost:{PORT}'):
            self.send_error(403)
            return
        headers = {}
        self.reply(*response_for(self.path, self.server.cache, headers), headers=headers)

    def reply(self, status, mime, data, headers=None):
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        self.send_header('X-Frame-Options', 'DENY')
        for name, value in (headers or {}).items():
            self.send_header(name, value)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *args):
        pass  # Polling requests do not need per-frame access logs.


class StudioHandler(Handler):
    """Loopback device lifecycle only. No arbitrary ROS calls or parameters."""

    def report(self, code=200, message=None):
        obj = {'error': message} if message else self.server.devices.view()
        self.reply(code, 'application/json', json.dumps(obj).encode())

    def do_GET(self):
        if self.path != '/api/devices':
            return super().do_GET()
        if self.headers.get('Host') not in (f'{HOST}:{PORT}', f'localhost:{PORT}'):
            return self.report(403, '仅限本机访问')
        self.report()

    def do_POST(self):
        if self.path != '/api/devices':
            return self.report(404, '未知接口')
        host = self.headers.get('Host')
        if (host not in (f'{HOST}:{PORT}', f'localhost:{PORT}')
                or self.headers.get('Origin') != 'http://' + host
                or self.headers.get('X-Studio-Request') != 'devices'):
            return self.report(403, '请从本机 Studio 页面连接设备')
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if (not 0 < size <= 256 or 'Transfer-Encoding' in self.headers
                    or self.headers.get_content_type() != 'application/json'):
                raise ValueError
            request = json.loads(self.rfile.read(size))
            if (not isinstance(request, dict) or set(request) != {'device', 'action'}
                    or not isinstance(request['device'], str) or request['device'] not in NODES
                    or request['action'] not in ('connect', 'disconnect')):
                raise ValueError
        except ValueError:
            return self.report(400, '设备请求无效')
        try:
            self.server.devices.change(request['device'], request['action'])
        except ValueError as error:
            return self.report(409, str(error))
        self.report()


def subscribe(node, manage_devices=False):
    # ROS imports are isolated so the data contract and HTTP routes can be
    # unit tested without ROS, DDS discovery, connected hardware or a socket.
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import Image, JointState, LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    base = node.declare_parameter('base_frame', 'base_footprint').value
    image_topic = node.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
    scan_topic = node.declare_parameter('scan_topic', '/scan').value
    map_topic = node.declare_parameter('map_topic', '/map').value
    cache = Telemetry(image_topic, base)
    if manage_devices:
        cache.devices = Devices(node, cache)
        node.create_timer(.4, cache.devices.tick)
    tf = Buffer()
    listener = TransformListener(tf, node, spin_thread=False)
    sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    log = node.get_logger()

    def age(stamp, key):
        return sample_age(stamp, node.get_clock().now().nanoseconds, key)

    def listen(key, cls, topic, convert, qos=1):
        # Invalid data must immediately replace a formerly healthy sample.
        def receive(msg):
            if manage_devices and key in PRIVATE:
                # Private sensor topics never replace external data unless
                # Studio owns the corresponding driver session.
                if cache.devices.owned(key) != (topic == PRIVATE[key]):
                    return
            try:
                if node.count_publishers(topic) != 1:
                    raise ValueError('Missing or ambiguous publisher')
                fields = convert(msg)
                elapsed = age(msg.header.stamp, key) if hasattr(msg, 'header') else 0.
                cache.put(key, elapsed, **fields)
            except (ValueError, TypeError, OverflowError, TransformException) as error:
                cache.invalidate(key)
                log.warning(f'{topic}: {error}', throttle_duration_sec=5.)
        node.create_subscription(cls, topic, receive, qos)

    def camera(msg):
        # Decimal string preserves all 64-bit ROS time digits in JavaScript.
        stamp = msg.header.stamp
        return dict(width=msg.width, height=msg.height, jpeg=as_jpeg(msg),
                    stamp_ns=str(stamp.sec * 1_000_000_000 + stamp.nanosec))

    def scan(msg):
        frame = msg.header.frame_id
        if not frame:
            raise ValueError('Scan frame missing')
        mount = (0., 0., 0.)
        if frame != base:
            try:
                tx = tf.lookup_transform(base, frame, Time.from_msg(msg.header.stamp)).transform
                mount = xyz_yaw(tx.translation, tx.rotation)
            except TransformException:
                if not (manage_devices and cache.devices.owned('scan') and
                        base == 'base_footprint' and frame == cache.devices.frame):
                    raise
                mount = cache.devices.mount
        return dict(points=scan_xy(msg, mount), raw=manage_devices and cache.devices.owned('scan'))

    def pose():
        # A repeated lookup does not refresh the original TF sample timestamp.
        for frame in ('map', 'odom'):
            try:
                stamped = tf.lookup_transform(frame, base, Time())
                elapsed = age(stamped.header.stamp, 'pose')
                tx = stamped.transform
                x, y, yaw = xyz_yaw(tx.translation, tx.rotation)
                cache.put('pose', elapsed, frame=frame, x=x, y=y, yaw=yaw)
                return
            except (TransformException, ValueError):
                continue
        cache.invalidate('pose')

    def arm_source():
        # Matching names alone cannot distinguish a mock from the hardware arm.
        pair = []
        for topic in ('/arm/status', '/arm/joint_states'):
            found = node.get_publishers_info_by_topic(topic)
            if len(found) != 1 or found[0].node_namespace != '/' or found[0].node_name != 'arm':
                raise ValueError('Missing, unexpected or duplicate arm driver')
            pair.append(bytes(found[0].endpoint_gid))
        return tuple(pair)

    def plc(msg):
        if msg.data not in ('CONNECTED', 'DISCONNECTED', 'FAULT'):
            raise ValueError('Unknown bridge status')
        return dict(status=msg.data)

    try:
        import cv2  # noqa: F401
        import numpy  # noqa: F401
    except ImportError:
        log.warning('NumPy/OpenCV unavailable, camera view disabled')
    else:
        listen('camera', Image, image_topic, camera, sensor)
    listen('scan', LaserScan, scan_topic, scan, sensor)
    listen('map', OccupancyGrid, map_topic, grid, latched)
    listen('arm', JointState, '/arm/joint_states', lambda m: dict(source=arm_source(), q=joints(m)))
    listen('status', String, '/arm/status', lambda m: dict(source=arm_source(), text=m.data))
    listen('plc', String, '/plc_status', plc)
    if manage_devices:
        listen('plc', String, PRIVATE['plc'], plc)
        listen('scan', LaserScan, PRIVATE['scan'], scan, sensor)
    try:
        from robot_interfaces.msg import BindingState
    except ImportError:
        log.warning('Build and source robot_interfaces to see /binding/state')
    else:
        listen('binding', BindingState, '/binding/state', binding)
    node.create_timer(.1, pose)
    return cache, listener


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node

    rclpy.init()
    node = None
    try:
        node = Node('studio_viewer', enable_rosout=False, start_parameter_services=False)
        with ThreadingHTTPServer((HOST, PORT), StudioHandler) as server:
            server.cache, listener = subscribe(node, manage_devices=True)
            server.devices = server.cache.devices
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            print(f'G-Robot Studio read-only ROS view: http://{HOST}:{PORT}/', flush=True)
            try:
                rclpy.spin(node)
            finally:
                server.shutdown()
                worker.join()
                server.devices.close()
                listener.unregister()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

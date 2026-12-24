"""Studio-owned, feedback-only driver sessions. Nothing starts on page load."""
import os
import signal
import subprocess
import threading
import time
from ipaddress import IPv4Address
from pathlib import Path

HERE = Path(__file__).resolve().parent
SITE = HERE.parent / 'robot_bringup/config/real_robot.yaml'
ARM_IP, ARM_PORT = '192.168.1.18', 8080
COLOR = '/camera/camera/color/image_raw'
PLC_TRIGGER = '/studio/plc_trigger'
PRIVATE = {'plc': '/studio/plc_status', 'scan': '/studio/scan_raw'}
NODES = {'arm': 'arm', 'plc': 's7_plc_bridge', 'camera': 'camera',
         'scan': 'ydlidar_ros2_driver_node'}
HINT = {'arm': '请检查机械臂电源、控制器地址和网络',
        'plc': '请检查 PLC 网络、S7 读权限和 Snap7',
        'camera': '请检查 D435i 的 USB 连接及占用情况',
        'scan': '请检查雷达串口、访问权限和型号配置'}


def binary(package, name):
    from ament_index_python.packages import get_package_prefix
    try:
        path = Path(get_package_prefix(package)) / 'lib' / package / name
        if path.is_file() and os.access(path, os.X_OK):
            return str(path)
    except LookupError:
        pass
    raise ValueError(f'未找到驱动 {package}/{name}')


class Devices:
    """One direct child per device. Never signal external ROS processes."""
    def __init__(self, node, cache, *, site=SITE, clock=time.monotonic, spawn=subprocess.Popen):
        self.node, self.cache, self.clock, self.spawn = node, cache, clock, spawn
        self.lock = threading.RLock()
        self.closed = False
        self.pose_serial = None
        self.factory_capture = None
        self.probing = False
        self.children, self.stopping, self.deadline, self.errors = {}, {}, {}, {}
        self.site, self.plc_ip, self.serial, self.mount, self.frame = site, None, None, None, None
        self.topics = {'arm': ('/arm/status', '/arm/joint_states'),
                       'plc': ('/plc_status', PRIVATE['plc'], PLC_TRIGGER),
                       'camera': (cache.image_topic, COLOR),
                       'scan': (node.get_parameter('scan_topic').value, '/scan_raw', PRIVATE['scan'])}
        try:
            import yaml
            try:
                data = yaml.safe_load(site.read_text())
            except yaml.YAMLError as error:
                raise ValueError('Invalid site YAML') from error
            plc = data['s7_plc_bridge']['ros__parameters']
            if (plc['plc_rack'], plc['plc_slot']) == (0, 1):
                self.plc_ip = str(IPv4Address(plc['plc_ip']))
            lidar = data['ydlidar_ros2_driver_node']['ros__parameters']
            pose = data['real_executor']['ros__parameters']
            self.mount = tuple(float(pose[k]) for k in ('laser_x_m', 'laser_y_m', 'laser_yaw_rad'))
            self.serial, self.frame = lidar['port'], lidar['frame_id']
        except (ImportError, OSError, KeyError, ValueError, TypeError) as error:
            node.get_logger().warning(f'Studio site settings unavailable: {error}')
        self.targets = {'arm': f'{ARM_IP}:{ARM_PORT}',
                        'plc': f'{self.plc_ip}:102' if self.plc_ip else '缺少 PLC 配置',
                        'camera': 'D435i · USB 彩色流',
                        'scan': self.serial or '缺少雷达配置'}

    def command(self, key, *, camera_serial=None):
        # No client-supplied addresses, arguments, paths or shell commands.
        if key == 'arm':
            args = [binary('arm_control', 'arm_driver'), '--ros-args', '-p', 'mode:=hardware',
                    '-p', 'allow_motion:=false', '-p', 'use_sim_time:=false',
                    '-p', f'arm_ip:={ARM_IP}', '-p', f'tcp_port:={ARM_PORT}']
            if self.pose_serial or self.factory_capture is not None:
                args.extend(['-p', 'publish_vision_pose:=true'])
            return args
        if key == 'plc' and self.plc_ip:
            return ['/usr/bin/python3', '-B', str(HERE / 'plc_monitor.py'), '--ip', self.plc_ip]
        if key == 'camera':
            if self.cache.image_topic != COLOR:
                raise ValueError('当前使用自定义图像话题，请接入对应的外部驱动')
            args = [binary('realsense2_camera', 'realsense2_camera_node'), '--ros-args',
                    '-r', '__ns:=/camera', '-r', '__node:=camera', '-p', 'camera_name:=camera',
                    '-p', 'device_type:=d435i', '-p', 'enable_color:=true',
                    '-p', 'rgb_camera.color_profile:=1280,720,30',
                    '-p', 'enable_depth:=false', '-p', 'enable_gyro:=false',
                    '-p', 'enable_accel:=false', '-p', 'publish_tf:=false']
            serial = camera_serial or self.pose_serial
            if serial:
                args.extend(['-p', 'serial_no:=_' + serial,
                             '-p', 'enable_infra1:=true', '-p', 'enable_infra2:=true',
                             '-p', 'depth_module.infra_profile:=640,480,30',
                             '-p', 'depth_module.infra1_format:=Y8',
                             '-p', 'depth_module.infra2_format:=Y8', '-p', 'enable_sync:=true'])
            return args
        if key == 'scan' and self.serial:
            if not Path(self.serial).is_char_device():
                raise ValueError(f'未检测到 {self.serial}，请检查雷达 USB 接线和串口配置')
            if not os.access(self.serial, os.R_OK | os.W_OK):
                raise ValueError(f'当前用户无权访问 {self.serial}')
            return [binary('ydlidar_ros2_driver', 'ydlidar_ros2_driver_node'), '--ros-args',
                    '--params-file', str(self.site), '-r', 'scan:=' + PRIVATE['scan'],
                    '-r', 'point_cloud:=/studio/point_cloud', '-r', 'start_scan:=/studio/start_scan',
                    '-r', 'stop_scan:=/studio/stop_scan']
        raise ValueError('请检查项目 real_robot.yaml 的设备配置')

    def owned(self, key):
        with self.lock:
            return key in self.children and key not in self.stopping

    def _external(self, key):
        return (any(self.node.count_publishers(t) for t in set(self.topics[key]))
                or NODES[key] in self.node.get_node_names())

    def _clear(self, key):
        if key == 'plc':
            self.cache.set_local_plc(False)
            return
        self.cache.invalidate(key)
        if key == 'camera' and self.factory_capture is not None:
            self.pose_serial = None
            self.factory_capture.bind_camera(None)
        if key == 'arm':
            self.cache.invalidate('status')

    def _stop(self, key, reason=''):
        self.errors[key] = reason
        self._clear(key)
        self.stopping[key] = self.clock()
        self.children[key].send_signal(signal.SIGINT)

    def change(self, key, action):
        if key != 'camera' or action != 'connect' or self.factory_capture is None:
            return self._change(key, action)
        # Query the SDK without holding the controller lock or stalling ROS callbacks.
        with self.lock:
            if self.closed or self.probing or key in self.children or self._external(key):
                raise ValueError('相机已占用或正在核对参数，请稍后重试')
            self.probing = True
        try:
            binding = self.factory_capture.probe_camera()
            return self._change(key, action, binding)
        finally:
            with self.lock:
                self.probing = False

    def _change(self, key, action, binding=None):
        with self.lock:
            if self.closed:
                raise ValueError('监看服务正在退出')
            if key not in NODES or action not in ('connect', 'disconnect'):
                raise ValueError('无效设备或操作')
            if key in self.stopping:
                raise ValueError('正在断开，请稍候')
            if action == 'disconnect':
                if key not in self.children:
                    raise ValueError('没有由 Studio 启动的连接')
                self._stop(key)
                return
            if key in self.children or self._external(key):
                raise ValueError('已有驱动或话题，已阻止重复连接')
            try:
                serial = binding['camera']['serial'] if binding is not None else None
                args = self.command(key, camera_serial=serial)
                self._clear(key)
                self.children[key] = self.spawn(args, stdin=subprocess.DEVNULL,
                                                start_new_session=True)
                if binding is not None:
                    self.pose_serial = binding['camera']['serial']
                    self.factory_capture.bind_camera(binding)
            except OSError as error:
                raise ValueError('无法启动驱动，请检查安装和权限') from error
            if key == 'plc':
                self.cache.set_local_plc(True)
            self.errors.pop(key, None)
            self.deadline[key] = self.clock() + 20

    @staticmethod
    def _ready(key, data):
        entry = data[key]
        return entry['fresh'] and (key != 'plc' or entry['status'] == 'CONNECTED')

    def tick(self):
        # Runs even without a browser. Never retry a failed session automatically.
        with self.lock:
            if not self.children:
                return
            now, data = self.clock(), self.cache.state()
            for key, child in list(self.children.items()):
                if child.poll() is not None:
                    if key not in self.stopping:
                        self.errors[key] = '驱动已退出，' + HINT[key]
                    self._clear(key)
                    self.children.pop(key)
                    self.stopping.pop(key, None)
                    self.deadline.pop(key)
                elif key in self.stopping:
                    if now - self.stopping[key] > 4:
                        child.kill()
                elif self._ready(key, data):
                    self.deadline[key] = now + 12
                elif now >= self.deadline[key]:
                    self._stop(key, '反馈超时，' + HINT[key])

    def view(self):
        with self.lock:
            data, rows = self.cache.state(), {}
            for key in NODES:
                own = key in self.children
                external = not own and self._external(key)
                ready = (own or external) and key not in self.stopping and self._ready(key, data)
                rows[key] = dict(target=self.targets[key], owned=own, external=external,
                                 ready=ready, stopping=key in self.stopping,
                                 error='' if external else self.errors.get(key, ''))
            return rows

    def close(self):
        with self.lock:
            self.closed = True
            for key in self.children:
                if key not in self.stopping:
                    self._stop(key)
            for child in self.children.values():
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            self.children.clear()
            self.stopping.clear()
            self.deadline.clear()

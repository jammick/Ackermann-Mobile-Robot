#!/usr/bin/env python3
"""
R3 PLUS 节点管理器

ROS2 守护节点，提供远程启停 ROS2 节点的服务。
小程序通过 rosbridge 调用 /start_xxx /stop_xxx 服务。

服务（匹配小程序）：
  /start_base      /stop_base
  /start_slam      /stop_slam
  /start_navigation /stop_navigation
  /start_follow    /stop_follow
  /start_gesture   /stop_gesture
  /start_voice     /stop_voice
  /start_vision    /stop_vision

兼容旧版：
  /r3plus/launch /r3plus/terminate /r3plus/status

UDP 发现：监听 9091 端口
  - 主动广播：每2秒向局域网广播设备信息
  - 被动回复：收到 "R3PLUS_DISCOVER" 探测包立即回复
电池监控：订阅 /battery (Float32)
"""

import os
import subprocess
import signal
import threading
import json
import socket
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Float32

try:
    from r3plus_interfaces.srv import Launch as LaunchSrv
    HAS_CUSTOM_SRV = True
except ImportError:
    HAS_CUSTOM_SRV = False
    LaunchSrv = None

# ======================== 节点启动配置 ========================
LAUNCH_CONFIG = {
    'base': {
        'package': 'r3plus_bringup',
        'launch_file': 'bringup.launch.py',
        'args': '',
        'description': '基础驱动+TF+EKF',
        'conflicts_with': ['slam', 'navigation'],
    },
    'slam': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'all_sensors.launch.py',
        'args': 'use_slam:=true use_nav2:=false',
        'description': 'SLAM 建图 (全栈含驱动)',
        'conflicts_with': ['base', 'navigation'],
    },
    'navigation': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'all_sensors.launch.py',
        'args': 'use_slam:=false use_nav2:=true',
        'description': 'Nav2 导航 (全栈含驱动)',
        'conflicts_with': ['base', 'slam'],
    },
    'follow': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'person_follow.launch.py',
        'args': '',
        'description': '人体跟随 (BPU检测)',
        'conflicts_with': ['slam', 'navigation'],
    },
    'gesture': {
        'package': 'r3plus_bringup',
        'launch_file': 'bringup.launch.py',
        'args': '',
        'description': '手势控制 (功能开发中)',
        'conflicts_with': [],
    },
    'voice': {
        'package': 'r3plus_bringup',
        'launch_file': 'bringup.launch.py',
        'args': '',
        'description': '语音控制 (功能开发中)',
        'conflicts_with': [],
    },
    'vision': {
        'package': 'r3plus_bringup',
        'launch_file': 'bringup.launch.py',
        'args': '',
        'description': '视觉识别 (功能开发中)',
        'conflicts_with': [],
    },
}

# ======================== 残留进程清理列表（同 nav.sh） ========================
STALE_PROCESSES = [
    'astra_camera_node',
    'ydlidar_ros2_driver',
    'nav2_amcl',
    'nav2_map_server',
    'nav2_controller',
    'nav2_planner',
    'nav2_bt_navigator',
    'nav2_behaviors',
    'nav2_smoother',
    'nav2_velocity_smoother',
    'nav2_waypoint_follower',
    'nav2_lifecycle_manager',
    'wall_escape_server',
    'depthimage_to_laserscan',
    'robot_state_publisher',
    'ekf_node',
    'ekf_filter_node',
    'hobot_dosod',
    'person_follower',
    'slam_toolbox',
    'r3plus_driver',
]

# ======================== 电池参数 ========================
BAT_VOLT_FULL = 12.6
BAT_VOLT_CUTOFF = 10.5

# ======================== UDP 发现参数 ========================
UDP_PORT = 9091
UDP_BROADCAST_INTERVAL = 2.0
UDP_PROBE_MAGIC = b'R3PLUS_DISCOVER'


def voltage_to_percent(voltage):
    if voltage <= 0:
        return 0.0
    pct = (voltage - BAT_VOLT_CUTOFF) / (BAT_VOLT_FULL - BAT_VOLT_CUTOFF) * 100.0
    return max(0.0, min(100.0, round(pct, 1)))


def get_local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return '127.0.0.1'


def get_broadcast_addr():
    """获取子网广播地址"""
    import re
    try:
        result = subprocess.run(
            ['ip', '-4', 'addr', 'show'],
            capture_output=True, text=True, timeout=3)
        for line in result.stdout.split('\n'):
            m = re.search(r'inet\s+(\S+)\s+.*brd\s+(\S+)', line)
            if m:
                return m.group(2)
    except Exception:
        pass
    return '255.255.255.255'


def kill_stale_processes(logger=None):
    """清理残留 ROS 进程（同 nav.sh 逻辑，防止重复节点）"""
    if logger:
        logger.info('[cleanup] 清理残留进程...')
    for proc_name in STALE_PROCESSES:
        try:
            subprocess.run(
                ['pkill', '-9', '-f', proc_name],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
        except Exception:
            pass
    # 等待进程退出
    time.sleep(1)
    if logger:
        logger.info('[cleanup] 残留进程清理完成')


class NodeManager:
    """管理 ROS2 节点进程的启停"""

    def __init__(self, logger=None):
        self._processes = {}
        self._lock = threading.Lock()
        self._logger = logger

    def _log(self, msg):
        if self._logger:
            self._logger.info(msg)

    def launch(self, name):
        if not name:
            return {'success': False, 'message': 'Empty node name'}
        with self._lock:
            config = LAUNCH_CONFIG.get(name)
            if not config:
                return {'success': False, 'message': f'Unknown node: {name}'}
            if name in self._processes and self._processes[name].poll() is None:
                return {'success': True, 'message': f'{name} already running'}

            # 清理残留进程（防止重复节点、设备占用冲突）
            self._log(f'[launch {name}] 清理残留进程...')
            kill_stale_processes(self._logger)

            # 停止冲突节点
            for conflict in config.get('conflicts_with', []):
                if conflict in self._processes and self._processes[conflict].poll() is None:
                    self._log(f'Auto-stopping conflict: {conflict}')
                    self._kill_process(conflict)

            try:
                cmd = ['ros2', 'launch', config['package'], config['launch_file']]
                if config.get('args'):
                    cmd.extend(config['args'].split())
                proc = subprocess.Popen(
                    cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    preexec_fn=os.setsid)
                self._processes[name] = proc
                self._log(f'[launch {name}] PID={proc.pid}')
                return {'success': True, 'message': f'{name} launched (PID {proc.pid})'}
            except Exception as e:
                return {'success': False, 'message': f'Launch failed: {str(e)}'}

    def _kill_process(self, name):
        if name not in self._processes:
            return
        proc = self._processes[name]
        if proc.poll() is not None:
            del self._processes[name]
            return
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=2)
        except Exception:
            pass
        finally:
            del self._processes[name]

    def terminate(self, name):
        if not name:
            return {'success': False, 'message': 'Empty node name'}
        with self._lock:
            if name not in self._processes:
                # 即使不在管理列表中，也尝试清理残留进程
                kill_stale_processes(self._logger)
                return {'success': True, 'message': f'{name} not running (stale cleaned)'}
            proc = self._processes[name]
            if proc.poll() is not None:
                del self._processes[name]
                kill_stale_processes(self._logger)
                return {'success': True, 'message': f'{name} already stopped (stale cleaned)'}
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait(timeout=2)
                del self._processes[name]
                # 清理残留进程
                kill_stale_processes(self._logger)
                return {'success': True, 'message': f'{name} terminated'}
            except Exception as e:
                return {'success': False, 'message': f'Terminate failed: {str(e)}'}

    def status(self):
        result = {}
        with self._lock:
            dead = {}
            for name, proc in list(self._processes.items()):
                if proc.poll() is not None:
                    dead[name] = proc
                else:
                    result[name] = {'running': True, 'pid': proc.pid}
            for name in dead:
                del self._processes[name]
        for name in LAUNCH_CONFIG:
            if name not in result:
                result[name] = {'running': False, 'pid': None}
        return result


class UdpDiscovery:
    """UDP 发现服务：主动广播 + 被动探测回复"""

    def __init__(self, battery_getter):
        self._battery_getter = battery_getter
        self._sock = None
        self._running = False
        self._thread = None

    def start(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self._sock.bind(('0.0.0.0', UDP_PORT))
        self._sock.settimeout(0.5)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=3)
        if self._sock:
            self._sock.close()

    def _get_device_msg(self):
        """构建设备信息消息，匹配小程序 discovery.js 期望格式"""
        battery = self._battery_getter()
        pct = int(voltage_to_percent(battery)) if battery > 0 else 0
        return json.dumps({
            'name': socket.gethostname(),
            'model': 'R3 PLUS',
            'ip': get_local_ip(),
            'rosbridge_port': 9090,
            'battery': pct,
        })

    def _broadcast(self):
        """主动广播设备信息"""
        try:
            msg = self._get_device_msg()
            bcast_addr = get_broadcast_addr()
            self._sock.sendto(msg.encode(), (bcast_addr, UDP_PORT))
        except Exception:
            pass

    def _reply(self, addr):
        """回复探测请求"""
        try:
            msg = self._get_device_msg()
            self._sock.sendto(msg.encode(), addr)
        except Exception:
            pass

    def _loop(self):
        last_broadcast = 0
        while self._running:
            try:
                try:
                    data, addr = self._sock.recvfrom(1024)
                    if data.strip() == UDP_PROBE_MAGIC:
                        # 收到小程序探测包，立即回复
                        self._reply(addr)
                    elif data:
                        # 其他数据也回复（兼容）
                        self._reply(addr)
                except socket.timeout:
                    pass

                # 定时广播
                now = time.time()
                if now - last_broadcast >= UDP_BROADCAST_INTERVAL:
                    self._broadcast()
                    last_broadcast = now

            except Exception:
                if self._running:
                    continue
                break


class R3PlusManagerNode(Node):
    """R3 PLUS 节点管理器 ROS2 节点"""

    def __init__(self):
        super().__init__('r3plus_manager')

        self._manager = NodeManager(logger=self.get_logger())

        # ---- 电池 ----
        self._battery_voltage = 0.0
        self._battery_sub = self.create_subscription(
            Float32, '/battery', self._battery_cb, 10)
        self.get_logger().info('Subscribed to /battery (Float32)')

        # ---- 新版服务：/start_xxx /stop_xxx (Trigger) ----
        self._create_start_stop_services()

        # ---- 旧版兼容 ----
        if HAS_CUSTOM_SRV:
            self._launch_srv = self.create_service(
                LaunchSrv, '/r3plus/launch', self._handle_launch)
            self._terminate_srv = self.create_service(
                LaunchSrv, '/r3plus/terminate', self._handle_terminate)
            self.get_logger().info('Custom Launch service registered')
        else:
            self._launch_srv = self.create_service(
                Trigger, '/r3plus/launch', self._handle_launch_trigger)
            self._terminate_srv = self.create_service(
                Trigger, '/r3plus/terminate', self._handle_terminate_trigger)
            self.get_logger().warn('Custom Launch service not found, using Trigger fallback')

        self._status_srv = self.create_service(
            Trigger, '/r3plus/status', self._handle_status)

        # ---- UDP 发现 ----
        self._discovery = UdpDiscovery(self._get_battery)
        self._discovery.start()
        self.get_logger().info(f'UDP discovery on port {UDP_PORT} (broadcast + probe reply)')

        self.get_logger().info('R3 PLUS Manager started')
        self.get_logger().info(f'Available nodes: {list(LAUNCH_CONFIG.keys())}')

    def _create_start_stop_services(self):
        """为每个节点创建 /start_xxx 和 /stop_xxx"""
        for name in LAUNCH_CONFIG:
            self.create_service(
                Trigger, f'/start_{name}',
                lambda req, res, n=name: self._handle_start(req, res, n))
            self.create_service(
                Trigger, f'/stop_{name}',
                lambda req, res, n=name: self._handle_stop(req, res, n))
        self.get_logger().info(
            f'Start/Stop services: {[f"/start_{n}" for n in LAUNCH_CONFIG]}')

    def destroy_node(self):
        self._discovery.stop()
        super().destroy_node()

    # ---- 电池 ----
    def _battery_cb(self, msg):
        self._battery_voltage = msg.data

    def _get_battery(self):
        return self._battery_voltage

    # ---- start/stop ----
    def _handle_start(self, request, response, name):
        result = self._manager.launch(name)
        response.success = result['success']
        response.message = result['message']
        self.get_logger().info(f'Start {name}: {result["message"]}')
        return response

    def _handle_stop(self, request, response, name):
        result = self._manager.terminate(name)
        response.success = result['success']
        response.message = result['message']
        self.get_logger().info(f'Stop {name}: {result["message"]}')
        return response

    # ---- 旧版兼容 ----
    def _handle_launch(self, request, response):
        name = request.name if hasattr(request, 'name') else ''
        result = self._manager.launch(name)
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_terminate(self, request, response):
        name = request.name if hasattr(request, 'name') else ''
        result = self._manager.terminate(name)
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_launch_trigger(self, request, response):
        name = getattr(request, 'name', '')
        if not name:
            response.success = False
            response.message = 'Missing node name'
            return response
        result = self._manager.launch(name)
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_terminate_trigger(self, request, response):
        name = getattr(request, 'name', '')
        if not name:
            response.success = False
            response.message = 'Missing node name'
            return response
        result = self._manager.terminate(name)
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_status(self, request, response):
        nodes = self._manager.status()
        battery = {
            'voltage': round(self._battery_voltage, 1),
            'percentage': voltage_to_percent(self._battery_voltage),
        }
        status = {
            'nodes': nodes,
            'battery': battery,
            'hostname': socket.gethostname(),
            'ip': get_local_ip(),
        }
        response.success = True
        response.message = json.dumps(status)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = R3PlusManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

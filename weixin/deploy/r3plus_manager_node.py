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
        'default_map': '/home/sunrise/ros_car/maps/my_map.yaml',
    },
    'follow': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'person_follow.launch.py',
        'launch_file_nodriver': 'person_follow_nodriver.launch.py',
        'args': '',
        'description': '人体跟随 (BPU检测+底盘驱动)',
        'conflicts_with': ['base', 'slam', 'navigation', 'gesture'],
    },
    'gesture': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'gesture_control.launch.py',
        'launch_file_nodriver': 'gesture_control_nodriver.launch.py',
        'args': '',
        'description': '手势控制 (BPU手势管线)',
        'conflicts_with': ['follow'],
    },
    'voice': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'voice_control.launch.py',
        'args': '',
        'description': '语音交互 (SenseVoice+LLM+TTS)',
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
    'gesture_control',
    'voice_control',
    'tts_player',
    'sensevoice',
    'sensevoice_ros2',
    'hobot_usb_cam',
    'mono2d_body_detection',
    'hand_lmk_detection',
    'hand_gesture_detection',
    'hobot_codec',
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


def kill_stale_processes(logger=None, exclude_pids=None):
    """清理残留 ROS 进程（gentle: 先 SIGTERM，等 1 秒，再 SIGKILL）

    exclude_pids: set of PIDs to exclude (manager-managed processes)
    """
    if logger:
        logger.info('[cleanup] 清理残留进程 (gentle)...')

    exclude_set = set(exclude_pids or [])

    for proc_name in STALE_PROCESSES:
        try:
            # 获取匹配进程的 PID，排除 manager 管理的进程
            result = subprocess.run(
                ['pgrep', '-f', proc_name],
                capture_output=True, text=True, timeout=2)
            if result.returncode != 0:
                continue  # 没有匹配的进程
            pids_to_kill = []
            for pid_str in result.stdout.strip().split('\n'):
                if pid_str:
                    pid = int(pid_str)
                    # 排除 manager 管理的进程及其子进程
                    if pid not in exclude_set:
                        # 也排除 exclude_set 中进程的子进程
                        try:
                            pgid = os.getpgid(pid)
                            # 检查该进程的 PGID 是否属于某个被排除的进程组
                            skip = False
                            for expid in exclude_set:
                                try:
                                    expgid = os.getpgid(expid)
                                    if pgid == expgid:
                                        skip = True
                                        break
                                except Exception:
                                    pass
                            if not skip:
                                pids_to_kill.append(pid)
                        except Exception:
                            pids_to_kill.append(pid)
            if not pids_to_kill:
                continue
            # SIGTERM
            for pid in pids_to_kill:
                try:
                    os.kill(pid, signal.SIGTERM)
                except Exception:
                    pass
        except Exception:
            pass

    # 等 1 秒让进程优雅退出
    time.sleep(1.0)

    # 再 SIGKILL 强杀剩余（重新检查）
    for proc_name in STALE_PROCESSES:
        try:
            result = subprocess.run(
                ['pgrep', '-f', proc_name],
                capture_output=True, text=True, timeout=2)
            if result.returncode != 0:
                continue
            for pid_str in result.stdout.strip().split('\n'):
                if not pid_str:
                    continue
                pid = int(pid_str)
                if pid in exclude_set:
                    continue
                try:
                    pgid = os.getpgid(pid)
                    skip = False
                    for expid in exclude_set:
                        try:
                            if os.getpgid(expid) == pgid:
                                skip = True
                                break
                        except Exception:
                            pass
                    if skip:
                        continue
                    os.kill(pid, signal.SIGKILL)
                except Exception:
                    pass
        except Exception:
            pass

    time.sleep(0.3)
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

    def launch(self, name, extra_args=None):
        """启动节点，支持 "name:arg" 格式传入参数

        例如: "navigation:/home/sunrise/ros_car/maps/my_map.yaml"
        """
        # 支持 "name:arg" 格式
        parsed_args = {}
        if ':' in name and name not in LAUNCH_CONFIG:
            parts = name.split(':', 1)
            name = parts[0]
            arg_val = parts[1]
            if name == 'navigation' and arg_val:
                parsed_args['map'] = arg_val

        if not name:
            return {'success': False, 'message': 'Empty node name'}
        with self._lock:
            config = LAUNCH_CONFIG.get(name)
            if not config:
                return {'success': False, 'message': 'Unknown node: ' + str(name)}
            if name in self._processes and self._processes[name].poll() is None:
                return {'success': True, 'message': name + ' already running'}

            # 停止冲突节点（不再通用清理，避免杀掉刚启动的进程）
            for conflict in config.get('conflicts_with', []):
                if conflict in self._processes and self._processes[conflict].poll() is None:
                    self._log('Auto-stopping conflict: ' + conflict)
                    self._kill_process(conflict)

            # follow/gesture 互斥：额外清理可能由 voice_control 子进程启动的实例
            # voice_control 的 _launch_sub_mode 不经过 manager，需要 pkill 清理
            if name in ('follow', 'gesture'):
                stale_names = ['person_follower'] if name == 'gesture' else [
                    'hand_lmk_detection', 'hand_gesture_detection', 'gesture_control'
                ]
                for stale in stale_names:
                    try:
                        subprocess.run(
                            ['pkill', '-f', stale],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
                    except Exception:
                        pass

            # navigation 模式启动前，异步清理残留进程
            # 防止第二次导航时 lifecycle 节点卡住导致加载失败
            if name == 'navigation':
                # 快照当前管理的 PID（在异步线程中使用）
                _nav_exclude_pids = self._get_managed_pids()
                def _async_cleanup_and_launch():
                    kill_stale_processes(self._logger, exclude_pids=_nav_exclude_pids)
                    time.sleep(1)  # 等待残留进程完全退出
                    try:
                        cmd = ['ros2', 'launch', config['package'], config['launch_file']]
                        if config.get('args'):
                            cmd.extend(config['args'].split())
                        merged_args = {**parsed_args, **(extra_args or {})}
                        for k, v in merged_args.items():
                            cmd.append(k + ':=' + v)
                        if name == 'navigation' and 'map' not in merged_args:
                            default_map = config.get('default_map', '')
                            if default_map:
                                cmd.append('map:=' + default_map)
                        self._log('[async launch ' + name + '] cmd: ' + ' '.join(cmd))
                        log_path = '/tmp/r3plus_' + name + '.log'
                        log_f = open(log_path, 'w')
                        proc = subprocess.Popen(
                            cmd, stdout=log_f, stderr=subprocess.STDOUT,
                            preexec_fn=os.setsid, cwd=os.path.expanduser("~/ros_car/maps"))
                        self._processes[name] = proc
                        self._log('[async launch ' + name + '] PID=' + str(proc.pid))
                    except Exception as e:
                        self._log('[async launch ' + name + '] error: ' + str(e))
                threading.Thread(target=_async_cleanup_and_launch, daemon=True).start()
                return {'success': True, 'message': name + ' starting (cleanup in progress)'}

            try:
                # follow/gesture: 如果 voice 正在运行，使用 nodriver 版本避免底盘驱动冲突
                launch_file = config['launch_file']
                if name in ('follow', 'gesture') and 'voice' in self._processes and self._processes['voice'].poll() is None:
                    nodriver = config.get('launch_file_nodriver')
                    if nodriver:
                        launch_file = nodriver
                        self._log('[launch ' + name + '] voice is running, using nodriver version')

                cmd = ['ros2', 'launch', config['package'], launch_file]
                if config.get('args'):
                    cmd.extend(config['args'].split())

                # 合并额外参数 (extra_args > parsed_args)
                merged_args = {**parsed_args, **(extra_args or {})}
                for k, v in merged_args.items():
                    cmd.append(k + ':=' + v)

                # navigation 模式如果没有指定 map，使用默认地图
                if name == 'navigation' and 'map' not in merged_args:
                    default_map = config.get('default_map', '')
                    if default_map:
                        cmd.append('map:=' + default_map)

                self._log('[launch ' + name + '] cmd: ' + ' '.join(cmd))
                log_path = '/tmp/r3plus_' + name + '.log'
                log_f = open(log_path, 'w')
                proc = subprocess.Popen(
                    cmd, stdout=log_f, stderr=subprocess.STDOUT,
                    preexec_fn=os.setsid, cwd=os.path.expanduser("~/ros_car/maps"))
                self._processes[name] = proc
                self._log('[launch ' + name + '] PID=' + str(proc.pid))
                return {'success': True, 'message': name + ' launched (PID ' + str(proc.pid) + ')'}
            except Exception as e:
                return {'success': False, 'message': 'Launch failed: ' + str(e)}

    def _kill_process(self, name):
        """优雅终止进程：先 SIGTERM 进程组，等 5 秒，超时 SIGKILL"""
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
                self._log('[kill ' + name + '] SIGTERM timeout, SIGKILL')
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=2)
        except Exception as e:
            self._log('[kill ' + name + '] error: ' + str(e))
        finally:
            del self._processes[name]

    def _get_managed_pids(self):
        """获取当前所有 manager 管理的进程 PID（包括进程组 PGID）"""
        pids = set()
        for name, proc in self._processes.items():
            if proc.poll() is None:
                pids.add(proc.pid)
                try:
                    pids.add(os.getpgid(proc.pid))
                except Exception:
                    pass
        return pids

    def terminate(self, name):
        if not name:
            return {'success': False, 'message': 'Empty node name'}
        with self._lock:
            if name not in self._processes:
                # 只有 navigation 相关才清理残留进程（lifecycle 节点容易卡住）
                if name == 'navigation':
                    kill_stale_processes(self._logger, exclude_pids=self._get_managed_pids())
                return {'success': True, 'message': name + ' not running'}
            proc = self._processes[name]
            if proc.poll() is not None:
                del self._processes[name]
                if name == 'navigation':
                    kill_stale_processes(self._logger, exclude_pids=self._get_managed_pids())
                return {'success': True, 'message': name + ' already stopped'}
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self._log('[terminate ' + name + '] SIGTERM timeout, SIGKILL')
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait(timeout=2)
                del self._processes[name]
                # 只有 navigation 停止时才全量清理残留（lifecycle 节点需要）
                if name == 'navigation':
                    kill_stale_processes(self._logger, exclude_pids=self._get_managed_pids())

                # voice 停止时，如果 follow/gesture 以 nodriver 版运行，
                # 只有当 base 也不在运行时才需要重启为完整版（含底盘驱动）
                # 如果 base 在运行，nodriver 版可以继续使用 base 的底盘驱动
                if name == 'voice':
                    base_running = 'base' in self._processes and self._processes['base'].poll() is None
                    if not base_running:
                        for sub_name in ('follow', 'gesture'):
                            if sub_name in self._processes and self._processes[sub_name].poll() is None:
                                self._log('[terminate voice] base not running, restarting ' + sub_name + ' with full driver version')
                                self._kill_process(sub_name)
                                sub_config = LAUNCH_CONFIG.get(sub_name)
                                if sub_config:
                                    try:
                                        cmd = ['ros2', 'launch', sub_config['package'], sub_config['launch_file']]
                                        if sub_config.get('args'):
                                            cmd.extend(sub_config['args'].split())
                                        self._log('[restart ' + sub_name + '] cmd: ' + ' '.join(cmd))
                                        log_path = '/tmp/r3plus_' + sub_name + '.log'
                                        log_f = open(log_path, 'w')
                                        proc = subprocess.Popen(
                                            cmd, stdout=log_f, stderr=subprocess.STDOUT,
                                            preexec_fn=os.setsid, cwd=os.path.expanduser("~/ros_car/maps"))
                                        self._processes[sub_name] = proc
                                        self._log('[restart ' + sub_name + '] PID=' + str(proc.pid))
                                    except Exception as e:
                                        self._log('[restart ' + sub_name + '] error: ' + str(e))

                return {'success': True, 'message': name + ' terminated'}
            except Exception as e:
                return {'success': False, 'message': 'Terminate failed: ' + str(e)}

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
                        self._reply(addr)
                    elif data:
                        self._reply(addr)
                except socket.timeout:
                    pass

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
        self.get_logger().info('UDP discovery on port ' + str(UDP_PORT) + ' (broadcast + probe reply)')

        self.get_logger().info('R3 PLUS Manager started')
        self.get_logger().info('Available nodes: ' + str(list(LAUNCH_CONFIG.keys())))

    def _create_start_stop_services(self):
        """为每个节点创建 /start_xxx 和 /stop_xxx"""
        for name in LAUNCH_CONFIG:
            self.create_service(
                Trigger, '/start_' + name,
                lambda req, res, n=name: self._handle_start(req, res, n))
            self.create_service(
                Trigger, '/stop_' + name,
                lambda req, res, n=name: self._handle_stop(req, res, n))
        self.get_logger().info(
            'Start/Stop services: ' + str(['/start_' + n for n in LAUNCH_CONFIG]))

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
        self.get_logger().info('Start ' + name + ': ' + result["message"])
        return response

    def _handle_stop(self, request, response, name):
        result = self._manager.terminate(name)
        response.success = result['success']
        response.message = result['message']
        self.get_logger().info('Stop ' + name + ': ' + result["message"])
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

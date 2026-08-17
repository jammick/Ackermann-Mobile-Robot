#!/usr/bin/env python3
"""
Ackermann 节点管理器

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
import shutil
import subprocess
import signal
import threading
import json
import socket
import time

import rclpy
import yaml
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Float32, String
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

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
        'conflicts_with': ['base', 'slam', 'follow', 'gesture'],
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
        'conflicts_with': ['follow', 'navigation'],
    },
    'voice': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'voice_control.launch.py',
        'args': 'start_tts:=false',
        'description': '语音交互 (SenseVoice+LLM+TTS)',
        'conflicts_with': [],
    },
    'guide': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'guide_runtime.launch.py',
        'args': '',
        'description': '展厅导览控制器 + TTS 单例',
        'conflicts_with': [],
    },
    'music': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'music_runtime.launch.py',
        'args': '',
        'description': '本地音乐曲库、上传与播放',
        'conflicts_with': [],
    },
    'vision': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'exhibit_vision.launch.py',
        'launch_file_overlay': 'exhibit_vision_overlay.launch.py',
        'args': '',
        'description': '展品视觉识别与讲解',
        'conflicts_with': ['follow', 'gesture'],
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
    'exhibit_vision',
    'person_follower',
    'slam_toolbox',
    'r3plus_driver',
    'gesture_control',
    'gesture_remap',
    'voice_control',
    'tts_player',
    'tour_guide',
    'music_player',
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
VOICE_CACHE_PATH = '/home/sunrise/.config/r3plus/voice_runtime.json'
AEC_SOURCE_NAME = 'r3plus_aec_source'
AEC_SINK_NAME = 'r3plus_aec_sink'
NEWMINE_PULSE_PREFIX = 'alsa_input.usb-MUSIC-BOOST_Newmine-'
NEWMINE_ALSA_DEVICE = 'plughw:CARD=Newmine,DEV=0'
SPEAKER_ALSA_DEVICE = 'plughw:CARD=duplexaudio,DEV=0'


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


def process_cmdline_contains(fragment):
    """Check the real process table without matching the checker itself."""
    try:
        entries = os.listdir('/proc')
    except OSError:
        return False
    expected = str(fragment or '').strip()
    for entry in entries:
        if not entry.isdigit():
            continue
        try:
            with open('/proc/' + entry + '/cmdline', 'rb') as cmdline_file:
                command_parts = cmdline_file.read().split(b'\0')
            for part in command_parts:
                if not part:
                    continue
                executable_name = os.path.basename(
                    part.decode('utf-8', 'ignore'))
                if executable_name in (expected, expected + '.py'):
                    return True
        except (OSError, PermissionError):
            continue
    return False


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


MODE_SWITCH_PROCESSES = [
    'all_sensors.launch.py',
    'slam_toolbox',
    'map_server',
    'amcl',
    'controller_server',
    'planner_server',
    'bt_navigator',
    'behavior_server',
    'smoother_server',
    'waypoint_follower',
    'lifecycle_manager',
    'wall_escape_server',
]


def stop_mapping_navigation_processes(logger=None):
    """Stop every mapping/navigation process before switching modes."""
    if logger:
        logger.info('[mode switch] stopping mapping/navigation processes')
    for sig in ('-TERM', '-KILL'):
        for proc_name in MODE_SWITCH_PROCESSES:
            try:
                subprocess.run(
                    ['pkill', sig, '-f', proc_name],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
            except Exception:
                pass
        if sig == '-TERM':
            time.sleep(2.0)

    for proc_name in MODE_SWITCH_PROCESSES:
        try:
            remaining = subprocess.run(
                ['pgrep', '-f', proc_name],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
            if remaining.returncode == 0:
                if logger:
                    logger.error('[mode switch] still running: ' + proc_name)
                return False
        except Exception:
            return False
    return True


class NodeManager:
    """管理 ROS2 节点进程的启停"""

    def __init__(self, logger=None):
        self._processes = {}
        self._lock = threading.Lock()
        self._logger = logger
        self._child_environment = self._load_child_environment()

    @staticmethod
    def _load_child_environment():
        command = (
            'source /opt/ros/humble/setup.bash && '
            'source /opt/tros/humble/setup.bash && '
            'source /home/sunrise/ros_car/install/setup.bash && env -0')
        result = subprocess.run(
            ['/bin/bash', '-c', command], capture_output=True, timeout=10)
        if result.returncode != 0:
            raise RuntimeError(
                'Failed to load ROS/TROS environment: ' +
                result.stderr.decode(errors='replace').strip())
        environment = dict(os.environ)
        for entry in result.stdout.split(b'\0'):
            if b'=' not in entry:
                continue
            key, value = entry.split(b'=', 1)
            environment[key.decode(errors='replace')] = value.decode(
                errors='replace')
        runtime_dir = '/run/user/%d' % os.getuid()
        environment.setdefault('XDG_RUNTIME_DIR', runtime_dir)
        environment.setdefault(
            'PULSE_SERVER', 'unix:' + runtime_dir + '/pulse/native')
        return environment

    def _log(self, msg):
        if self._logger:
            self._logger.info(msg)

    def _validate_navigation_map(self, map_path):
        map_path = os.path.abspath(os.path.expanduser(str(map_path or '')))
        if not os.path.isfile(map_path):
            return None, 'Map file not found: ' + map_path
        try:
            with open(map_path, 'r', encoding='utf-8') as map_file:
                map_config = yaml.safe_load(map_file) or {}
            image_path = str(map_config.get('image', '')).strip()
            if not image_path:
                return None, 'Map image is missing from yaml: ' + map_path
            image_path = os.path.expanduser(image_path)
            if not os.path.isabs(image_path):
                image_path = os.path.join(os.path.dirname(map_path), image_path)
            if not os.path.isfile(image_path):
                return None, 'Map image not found: ' + os.path.abspath(image_path)
        except Exception as exc:
            return None, 'Invalid map yaml: ' + str(exc)
        return map_path, None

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
            merged_args = {**parsed_args, **(extra_args or {})}
            if name == 'navigation':
                requested_map = merged_args.get('map') or config.get('default_map', '')
                requested_map, map_error = self._validate_navigation_map(requested_map)
                if map_error:
                    self._log('[launch navigation] ' + map_error)
                    return {'success': False, 'message': map_error}
                merged_args['map'] = requested_map
            if name in self._processes and self._processes[name].poll() is None:
                return {'success': True, 'message': name + ' already running'}

            # SLAM and Nav2 both publish /map. Switch them synchronously so
            # no stale launch process can overlap the next mode.
            if name in ('slam', 'navigation'):
                if not stop_mapping_navigation_processes(self._logger):
                    return {'success': False, 'message': 'Failed to stop previous mapping/navigation mode'}
                for mode_name in ('slam', 'navigation'):
                    proc = self._processes.get(mode_name)
                    if proc is not None and proc.poll() is not None:
                        del self._processes[mode_name]

            # 停止冲突节点（不再通用清理，避免杀掉刚启动的进程）
            for conflict in config.get('conflicts_with', []):
                if conflict in self._processes and self._processes[conflict].poll() is None:
                    self._log('Auto-stopping conflict: ' + conflict)
                    self._kill_process(conflict)

            # follow/gesture 互斥：额外清理可能由 voice_control 子进程启动的实例
            # voice_control 的 _launch_sub_mode 不经过 manager，需要 pkill 清理
            if name in ('follow', 'gesture'):
                stale_names = ['person_follower'] if name == 'gesture' else [
                    'hand_lmk_detection', 'hand_gesture_detection',
                    'gesture_control', 'gesture_remap'
                ]
                for stale in stale_names:
                    try:
                        subprocess.run(
                            ['pkill', '-f', stale],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
                    except Exception:
                        pass

            try:
                # follow/gesture: 如果 voice 正在运行，使用 nodriver 版本避免底盘驱动冲突
                launch_file = config['launch_file']
                shared_driver_running = (
                    ('voice' in self._processes and
                     self._processes['voice'].poll() is None) or
                    process_cmdline_contains('r3plus_driver'))
                if name in ('follow', 'gesture') and shared_driver_running:
                    nodriver = config.get('launch_file_nodriver')
                    if nodriver:
                        launch_file = nodriver
                        self._log('[launch ' + name + '] voice is running, using nodriver version')

                cmd = ['ros2', 'launch', config['package'], launch_file]
                if config.get('args'):
                    cmd.extend(config['args'].split())

                # 合并额外参数 (extra_args > parsed_args)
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
                    preexec_fn=os.setsid,
                    cwd=os.path.expanduser("~/ros_car/maps"),
                    env=self._child_environment)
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
            if name == 'all':
                for running_name in list(self._processes.keys())[::-1]:
                    self._kill_process(running_name)
                kill_stale_processes(self._logger)
                return {'success': True, 'message': 'all managed functions terminated'}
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
            'model': '展厅导览机器人',
            'ip': get_local_ip(),
            'rosbridge_port': 9090,
            'music_http_port': 8091,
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
    """Ackermann 节点管理器 ROS2 节点"""

    def __init__(self):
        super().__init__('r3plus_manager')

        # Every launch process must see the same per-user PulseAudio server.
        # systemd services do not always inherit these session variables.
        os.environ.update(self._pulse_environment())
        self._manager = NodeManager(logger=self.get_logger())
        self._voice_cache = self._load_voice_cache()
        cached_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._voice_cache_pub = self.create_publisher(
            String, '/voice/config_cached', cached_qos)
        self._tts_cache_pub = self.create_publisher(
            String, '/tts/config_cached', cached_qos)
        self.create_subscription(
            String, '/voice_config', self._cache_voice_config, 10)
        self.create_subscription(
            String, '/tts_config', self._cache_tts_config, 10)
        self._audio_status_pub = self.create_publisher(
            String, '/audio/status', cached_qos)
        self._audio_retry_at = 0.0
        self._audio_status = self._setup_audio_runtime()
        self._audio_status_timer = self.create_timer(
            2.0, self._publish_audio_status)
        self._publish_cached_voice_configs()
        self._publish_audio_status()

        # Arm only after the first rosbridge client connects. Once armed, an
        # empty client set for the full grace period is treated as a real app
        # disconnect and all managed robot features are stopped.
        self._rosbridge_port = 9090
        self._client_disconnect_grace = 3.0
        self._client_monitor_armed = False
        self._client_last_seen = 0.0
        self._client_disconnect_handled = False
        self._client_background_until = 0.0
        self._client_background_session = ''
        self.create_subscription(
            String, '/client_lifecycle', self._handle_client_lifecycle, 10)
        self._client_monitor_timer = self.create_timer(
            1.0, self._monitor_rosbridge_clients)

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
        self._stop_all_srv = self.create_service(
            Trigger, '/stop_all', self._handle_stop_all)
        self._ensure_base_srv = self.create_service(
            Trigger, '/ensure_base', self._handle_ensure_base)

        # ---- UDP 发现 ----
        self._discovery = UdpDiscovery(self._get_battery)
        self._discovery.start()
        self.get_logger().info('UDP discovery on port ' + str(UDP_PORT) + ' (broadcast + probe reply)')

        self.get_logger().info('Ackermann Manager started')
        self.get_logger().info('Available nodes: ' + str(list(LAUNCH_CONFIG.keys())))

    def _load_voice_cache(self):
        try:
            with open(VOICE_CACHE_PATH, 'r', encoding='utf-8') as cache_file:
                data = json.load(cache_file)
            if isinstance(data, dict):
                return {
                    'voice': data.get('voice') if isinstance(data.get('voice'), dict) else {},
                    'tts': data.get('tts') if isinstance(data.get('tts'), dict) else {},
                }
        except (OSError, ValueError):
            pass
        return {'voice': {}, 'tts': {}}

    def _persist_voice_cache(self):
        directory = os.path.dirname(VOICE_CACHE_PATH)
        temporary = VOICE_CACHE_PATH + '.tmp'
        try:
            os.makedirs(directory, mode=0o700, exist_ok=True)
            with open(temporary, 'w', encoding='utf-8') as cache_file:
                json.dump(self._voice_cache, cache_file, ensure_ascii=False)
            os.chmod(temporary, 0o600)
            os.replace(temporary, VOICE_CACHE_PATH)
            os.chmod(VOICE_CACHE_PATH, 0o600)
        except OSError as exc:
            self.get_logger().warn('Unable to persist voice configuration: %s' % exc)

    def _cache_config(self, kind, msg):
        try:
            config = json.loads(msg.data or '{}')
            if not isinstance(config, dict):
                raise ValueError('configuration must be an object')
        except (ValueError, TypeError) as exc:
            self.get_logger().warn('Ignored invalid %s configuration: %s' % (kind, exc))
            return
        if self._voice_cache.get(kind) == config:
            return
        self._voice_cache[kind] = config
        self._persist_voice_cache()
        self._publish_cached_voice_configs()
        self.get_logger().info(
            'Cached %s configuration: configId=%s revision=%s' % (
                kind,
                config.get('configId') or config.get('config_id') or '',
                config.get('revision', 0)))

    def _cache_voice_config(self, msg):
        self._cache_config('voice', msg)

    def _cache_tts_config(self, msg):
        self._cache_config('tts', msg)

    def _publish_cached_voice_configs(self):
        for kind, publisher in (
                ('voice', self._voice_cache_pub), ('tts', self._tts_cache_pub)):
            config = self._voice_cache.get(kind) or {}
            if not config:
                continue
            cached = dict(config)
            cached['source'] = 'manager_cache'
            message = String()
            message.data = json.dumps(cached, ensure_ascii=False)
            publisher.publish(message)

    @staticmethod
    def _pulse_environment():
        environment = dict(os.environ)
        runtime_dir = '/run/user/%d' % os.getuid()
        environment.setdefault('XDG_RUNTIME_DIR', runtime_dir)
        environment.setdefault('PULSE_SERVER', 'unix:' + runtime_dir + '/pulse/native')
        return environment

    def _pactl(self, *args):
        return subprocess.run(
            ['pactl'] + list(args),
            capture_output=True, text=True, timeout=5,
            env=self._pulse_environment())

    def _pulse_name_exists(self, object_type, name):
        result = self._pactl('list', 'short', object_type)
        if result.returncode != 0:
            return False
        return any(
            len(line.split('\t')) > 1 and line.split('\t')[1] == name
            for line in result.stdout.splitlines())

    def _pulse_names(self, object_type):
        result = self._pactl('list', 'short', object_type)
        if result.returncode != 0:
            return []
        return [
            fields[1] for fields in (
                line.split('\t') for line in result.stdout.splitlines())
            if len(fields) > 1
        ]

    def _find_newmine_pulse_source(self):
        return next((
            name for name in self._pulse_names('sources')
            if name.startswith(NEWMINE_PULSE_PREFIX)), '')

    def _default_pulse_sink(self):
        sinks = self._pulse_names('sinks')
        if not sinks:
            return ''
        result = self._pactl('get-default-sink')
        default_sink = result.stdout.strip() if result.returncode == 0 else ''
        if default_sink in sinks:
            return default_sink
        return next((name for name in sinks if not name.endswith('.monitor')), '')

    @staticmethod
    def _alsa_card_available(command, card_name):
        if not shutil.which(command):
            return False
        try:
            result = subprocess.run(
                [command, '-l'], capture_output=True, text=True, timeout=4)
            output = (result.stdout + result.stderr).lower()
            return result.returncode == 0 and card_name.lower() in output
        except Exception:
            return False

    def _hardware_source_available(self, source):
        if source.startswith('alsa_input.'):
            return self._pulse_name_exists('sources', source)
        if source == NEWMINE_ALSA_DEVICE:
            return self._alsa_card_available('arecord', 'Newmine')
        return False

    def _hardware_sink_available(self, sink):
        if sink.startswith('alsa_output.'):
            return self._pulse_name_exists('sinks', sink)
        if sink == SPEAKER_ALSA_DEVICE:
            return self._alsa_card_available('aplay', 'duplexaudio')
        return False

    def _setup_audio_runtime(self):
        status = {
            'mode': 'unavailable',
            'source': '',
            'sink': '',
            'hardwareSource': '',
            'hardwareSink': '',
            'aecReady': False,
            'message': '音频设备尚未就绪',
            'error': '',
            'heartbeatAt': int(time.time() * 1000),
        }
        pulse_available = bool(shutil.which('pactl'))
        pulse_source = self._find_newmine_pulse_source() if pulse_available else ''
        pulse_sink = self._default_pulse_sink() if pulse_available else ''
        alsa_mic_ready = self._alsa_card_available('arecord', 'Newmine')
        alsa_sink_ready = self._alsa_card_available('aplay', 'duplexaudio')

        hardware_source = pulse_source or (
            NEWMINE_ALSA_DEVICE if alsa_mic_ready else '')
        hardware_sink = pulse_sink or (
            SPEAKER_ALSA_DEVICE if alsa_sink_ready else '')
        status['hardwareSource'] = hardware_source
        status['hardwareSink'] = hardware_sink
        status['source'] = hardware_source
        status['sink'] = hardware_sink

        if not hardware_sink:
            status.update({
                'mode': 'output_error',
                'message': '扬声器输出设备不可用',
                'error': 'PulseAudio 默认输出和 duplex-audio 均未检测到',
            })
            return status
        if not hardware_source:
            status.update({
                'mode': 'mic_disconnected',
                'message': 'Newmine 麦克风未连接',
                'error': '未检测到 Newmine PulseAudio 或 ALSA 采集设备',
            })
            return status

        try:
            if not pulse_source or not pulse_sink or not shutil.which('parec'):
                status['mode'] = 'strict_wakeup'
                status['message'] = '回声消除不可用，音乐播放时需使用唤醒词'
                self._audio_retry_at = time.monotonic() + 30.0
                return status
            source_ready = self._pulse_name_exists('sources', AEC_SOURCE_NAME)
            sink_ready = self._pulse_name_exists('sinks', AEC_SINK_NAME)
            if not (source_ready and sink_ready):
                modules = self._pactl('list', 'short', 'modules')
                if modules.returncode == 0:
                    for line in modules.stdout.splitlines():
                        fields = line.split('\t')
                        if len(fields) >= 3 and fields[1] == 'module-echo-cancel' and (
                                AEC_SOURCE_NAME in fields[2] or AEC_SINK_NAME in fields[2]):
                            self._pactl('unload-module', fields[0])
                loaded = self._pactl(
                    'load-module', 'module-echo-cancel',
                    'source_master=' + pulse_source,
                    'sink_master=' + pulse_sink,
                    'source_name=' + AEC_SOURCE_NAME,
                    'sink_name=' + AEC_SINK_NAME,
                    'aec_method=webrtc')
                if loaded.returncode != 0:
                    raise RuntimeError((loaded.stderr or loaded.stdout).strip())
                time.sleep(0.3)
            if self._pulse_name_exists('sources', pulse_source):
                self._pactl('set-source-mute', pulse_source, '0')
                self._pactl('set-source-volume', pulse_source, '70%')
            if self._pulse_name_exists('sources', AEC_SOURCE_NAME):
                self._pactl('set-source-mute', AEC_SOURCE_NAME, '0')
                self._pactl('set-source-volume', AEC_SOURCE_NAME, '70%')
            if (self._pulse_name_exists('sources', AEC_SOURCE_NAME) and
                    self._pulse_name_exists('sinks', AEC_SINK_NAME)):
                status.update({
                    'mode': 'aec',
                    'source': AEC_SOURCE_NAME,
                    'sink': AEC_SINK_NAME,
                    'aecReady': True,
                    'message': 'WebRTC 回声消除已启用',
                })
                self._audio_retry_at = 0.0
            else:
                raise RuntimeError('echo-cancel source or sink not created')
        except Exception as exc:
            status['mode'] = 'strict_wakeup'
            status['message'] = 'AEC 初始化失败，音乐播放时需使用唤醒词'
            status['error'] = str(exc)
            self._audio_retry_at = time.monotonic() + 30.0
            self.get_logger().warn('Audio AEC unavailable: %s' % exc)
        return status

    def _publish_audio_status(self):
        mode = self._audio_status.get('mode')
        needs_setup = mode in ('unavailable', 'mic_disconnected', 'output_error')
        hardware_source = str(self._audio_status.get('hardwareSource') or '')
        hardware_sink = str(self._audio_status.get('hardwareSink') or '')
        if hardware_source and not self._hardware_source_available(hardware_source):
            needs_setup = True
        if hardware_sink and not self._hardware_sink_available(hardware_sink):
            needs_setup = True
        if mode == 'strict_wakeup' and time.monotonic() >= self._audio_retry_at:
            needs_setup = True
        if mode == 'aec' and not (
                self._pulse_name_exists('sources', AEC_SOURCE_NAME) and
                self._pulse_name_exists('sinks', AEC_SINK_NAME)):
            needs_setup = True
        if needs_setup:
            self._audio_status = self._setup_audio_runtime()
        status = dict(self._audio_status)
        status['heartbeatAt'] = int(time.time() * 1000)
        message = String()
        message.data = json.dumps(status, ensure_ascii=False)
        self._audio_status_pub.publish(message)

    def _count_established_rosbridge_clients(self):
        """Count established IPv4/IPv6 TCP connections to rosbridge."""
        count = 0
        target_port = self._rosbridge_port
        for table_path in ('/proc/net/tcp', '/proc/net/tcp6'):
            try:
                with open(table_path, 'r', encoding='ascii') as table:
                    next(table, None)
                    for line in table:
                        fields = line.split()
                        if len(fields) < 4 or fields[3] != '01':
                            continue
                        local_address = fields[1]
                        try:
                            local_port = int(local_address.rsplit(':', 1)[1], 16)
                        except (IndexError, ValueError):
                            continue
                        if local_port == target_port:
                            count += 1
            except OSError:
                continue
        return count

    def _handle_client_lifecycle(self, message):
        try:
            payload = json.loads(message.data or '{}')
        except (TypeError, ValueError):
            return
        state = str(payload.get('state') or '').strip().lower()
        session_id = str(payload.get('sessionId') or '')
        if state == 'background':
            try:
                lease_seconds = float(payload.get('leaseSeconds') or 600.0)
            except (TypeError, ValueError):
                lease_seconds = 600.0
            lease_seconds = max(15.0, min(1800.0, lease_seconds))
            self._client_background_until = (
                time.monotonic() + lease_seconds)
            self._client_background_session = session_id
            self.get_logger().info(
                'Client entered background; preserving features for %.0fs' %
                lease_seconds)
        elif state == 'foreground':
            self._client_background_until = 0.0
            self._client_background_session = ''
            self._client_disconnect_handled = False
            self._client_last_seen = time.monotonic()
            self.get_logger().info('Client returned to foreground')

    def _monitor_rosbridge_clients(self):
        now = time.monotonic()
        clients = self._count_established_rosbridge_clients()
        if clients > 0:
            if not self._client_monitor_armed:
                self.get_logger().info(
                    'Rosbridge client monitor armed (%d connected)' % clients)
            self._client_monitor_armed = True
            self._client_last_seen = now
            self._client_disconnect_handled = False
            return

        if not self._client_monitor_armed or self._client_disconnect_handled:
            return
        if now < self._client_background_until:
            return
        if now - self._client_last_seen < self._client_disconnect_grace:
            return

        self._client_disconnect_handled = True
        self.get_logger().warn(
            'All rosbridge clients disconnected for %.1fs; stopping all features' %
            self._client_disconnect_grace)
        result = self._manager.terminate('all')
        self.get_logger().info('Disconnect stop-all: ' + result['message'])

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
        if name in ('voice', 'navigation'):
            guide_result = self._manager.launch('guide')
            if not guide_result['success']:
                response.success = False
                response.message = 'Guide runtime failed: ' + guide_result['message']
                return response
        result = self._manager.launch(name)
        if name == 'voice':
            self._publish_cached_voice_configs()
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
        base_name = name.split(':', 1)[0]
        if base_name in ('voice', 'navigation'):
            guide_result = self._manager.launch('guide')
            if not guide_result['success']:
                response.success = False
                response.message = 'Guide runtime failed: ' + guide_result['message']
                return response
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

    def _handle_stop_all(self, request, response):
        result = self._manager.terminate('all')
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_ensure_base(self, request, response):
        if process_cmdline_contains('r3plus_driver'):
            response.success = True
            response.message = 'base driver already running'
            return response

        status = self._manager.status()
        for mode_name in ('slam', 'navigation'):
            if status.get(mode_name, {}).get('running'):
                response.success = False
                response.message = (
                    mode_name + ' is active but its base driver is not ready')
                return response

        result = self._manager.launch('base')
        response.success = result['success']
        response.message = result['message']
        self.get_logger().info('Ensure base: ' + result['message'])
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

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
import re
import uuid
import math

import rclpy
import yaml
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Empty, Float32, String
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
        # Standalone OCR owns an RGB-only camera. Navigation must release it
        # before bringing up the single RGB-D camera runtime.
        'conflicts_with': ['base', 'slam', 'vision'],
        'default_map': '/home/sunrise/ros_car/maps/my_map.yaml',
    },
    'follow': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'person_follow.launch.py',
        'launch_file_nodriver': 'person_follow_nodriver.launch.py',
        'launch_file_overlay': 'person_follow_overlay.launch.py',
        'launch_file_navigation_overlay': 'person_follow_overlay.launch.py',
        'args': '',
        'description': '人体跟随 (完整人体检测+Astra深度避障)',
        'conflicts_with': ['gesture', 'vision'],
    },
    'gesture': {
        'package': 'yahboomcar_ctrl',
        'launch_file': 'gesture_control.launch.py',
        'launch_file_nodriver': 'gesture_control_nodriver.launch.py',
        'launch_file_overlay': 'gesture_control_overlay.launch.py',
        # Navigation already owns a low-rate body detector and publishes
        # /perception/detection/navigation_body. Reuse it instead of starting
        # a second codec/body pipeline that competes for the BPU.
        'launch_file_navigation_overlay': 'gesture_control_navigation_overlay.launch.py',
        'args': '',
        'description': '手势控制 (BPU手势管线)',
        # Each visual mode owns the Astra/BPU pipeline when navigation is not
        # running.  Letting two of them coexist produced a live process with
        # no frames for one consumer, which looks like an all-zero UI.
        'conflicts_with': ['follow', 'vision'],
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
        # OCR may reuse navigation's camera overlay, but it must never race a
        # standalone follow or gesture pipeline for Astra/BPU ownership.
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
    'follow_image_gate',
    'exhibit_vision',
    'person_follower',
    'slam_toolbox',
    'r3plus_driver',
    'motion_arbiter',
    'gesture_control',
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
    'navigation_human_monitor',
    'navigation_body_detector',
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
MAPS_DIR = '/home/sunrise/ros_car/maps'
MAP_NAME_PATTERN = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,127}$')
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
    """Legacy cleanup hook retained without global process termination.

    Earlier releases matched process command lines with ``pkill -f``. That
    could terminate shared camera, base or ROS processes owned by another
    feature. NodeManager now owns a process group for every launched runtime.
    """
    if logger:
        logger.warn('[cleanup] skipped unowned process cleanup')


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

# A manager restart can orphan launch children under PID 1.  These are the
# only navigation/mapping executables we may reap automatically; processes
# with a live owner remain an explicit conflict and are never touched here.
ORPHANED_MODE_PROCESS_TOKENS = frozenset(MODE_SWITCH_PROCESSES)


def stop_mapping_navigation_processes(logger=None):
    """Deprecated: mode switches may only stop manager-owned groups."""
    if logger:
        logger.warn('[mode switch] refused global cleanup of unowned processes')
    return False


FEATURE_RESIDUAL_PROCESSES = {
    'follow': (
        'lidar_person_follower', 'person_follower', 'hobot_dosod',
        'follow_body_detector', 'follow_image_gate',
        'follow_rgb_to_jpeg', 'follow_jpeg_to_nv12'),
    'gesture': (
        'gesture_control', 'gesture_remap', 'hand_lmk_detection',
        'hand_gesture_detection', 'gesture_rgb_to_jpeg',
        'gesture_jpeg_to_nv12'),
    'vision': ('exhibit_vision',),
}


def stop_feature_residuals(name, logger=None):
    """Do not kill visual processes outside the manager-owned group."""
    if logger and name in FEATURE_RESIDUAL_PROCESSES:
        logger.info('[cleanup] ' + name + ' uses managed process-group cleanup')


def stop_orphaned_astra_camera(logger=None):
    """Leave an unowned camera alone and make the caller fail explicitly."""
    if logger:
        logger.warn('[cleanup] unowned Astra camera detected; not terminating it')


class NodeManager:
    """管理 ROS2 节点进程的启停"""

    def __init__(self, logger=None, ros_node=None):
        self._processes = {}
        self._launch_started_at = {}
        self._lock = threading.Lock()
        self._logger = logger
        self._ros_node = ros_node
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

    def _topic_has_publishers(self, topic, wait_seconds=0.0):
        """Check the ROS graph without launching an external CLI process."""
        deadline = time.monotonic() + max(0.0, float(wait_seconds))
        while True:
            try:
                if (self._ros_node is not None and
                        self._ros_node.get_publishers_info_by_topic(topic)):
                    return True
            except Exception:
                pass
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.25)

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

    @staticmethod
    def _parse_navigation_request(value):
        """Parse ``map.yaml|x|y|yaw`` while preserving map-only callers."""
        parts = str(value or '').split('|')
        map_path = parts[0].strip()
        pose = (0.0, 0.0, 0.0)
        if len(parts) == 1:
            return map_path, pose, None
        if len(parts) != 4:
            return None, None, 'Invalid navigation localization pose'
        try:
            pose = tuple(float(item) for item in parts[1:])
        except (TypeError, ValueError):
            return None, None, 'Invalid navigation localization pose'
        if not all(math.isfinite(item) for item in pose):
            return None, None, 'Invalid navigation localization pose'
        return map_path, pose, None

    @staticmethod
    def _navigation_localization_artifacts(map_path):
        """Navigation always loads the saved occupancy grid through AMCL.

        Pose-graph files are produced while mapping and remain an archive only.
        Starting slam_toolbox localization for navigation made it look like the
        robot was rebuilding the map and added needless startup work.
        """
        return 'amcl', '', None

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
                map_path, map_start_pose, parse_error = self._parse_navigation_request(arg_val)
                if parse_error:
                    return {'success': False, 'message': parse_error}
                parsed_args['map'] = map_path
                parsed_args['map_start_x'] = str(map_start_pose[0])
                parsed_args['map_start_y'] = str(map_start_pose[1])
                parsed_args['map_start_yaw'] = str(map_start_pose[2])

        if not name:
            return {'success': False, 'message': 'Empty node name'}
        with self._lock:
            config = LAUNCH_CONFIG.get(name)
            if not config:
                return {'success': False, 'message': 'Unknown node: ' + str(name)}
            merged_args = {**parsed_args, **(extra_args or {})}
            if name in ('follow', 'gesture') and (
                    ('slam' in self._processes and self._processes['slam'].poll() is None) or
                    process_cmdline_contains('slam_toolbox')):
                return {
                    'success': False,
                    'message': 'Mapping is active; stop mapping before starting ' + name,
                }
            if name == 'navigation':
                requested_map = merged_args.get('map') or config.get('default_map', '')
                requested_map, map_error = self._validate_navigation_map(requested_map)
                if map_error:
                    self._log('[launch navigation] ' + map_error)
                    return {'success': False, 'message': map_error}
                merged_args['map'] = requested_map
                engine, pose_graph, artifact_error = self._navigation_localization_artifacts(
                    requested_map)
                if artifact_error:
                    self._log('[launch navigation] ' + artifact_error)
                    return {'success': False, 'message': artifact_error}
                merged_args['localization_engine'] = engine
                self._log('[launch navigation] localization=' + engine)
            if name in self._processes and self._processes[name].poll() is None:
                if (name in ('follow', 'gesture', 'vision') and
                        not process_cmdline_contains('astra_camera_node') and
                        not self._topic_has_publishers(
                            '/camera/color/image_raw', wait_seconds=1.0)):
                    self._log('[launch ' + name +
                              '] stale visual runtime has no camera; restarting')
                    self._kill_process(name)
                    stop_feature_residuals(name, self._logger)
                elif (name == 'voice' and
                      time.monotonic() - self._launch_started_at.get(name, 0.0) > 8.0 and
                      not process_cmdline_contains('voice_control')):
                    # A ros2 launch wrapper may survive after its voice child
                    # has exited.  Treat that as stale instead of claiming the
                    # service is already running forever.
                    self._log('[launch voice] stale runtime has no voice_control; restarting')
                    self._kill_process(name)
                else:
                    return {'success': True, 'message': name + ' already running'}

            # SLAM and Nav2 both publish /map. Switch them synchronously so
            # no stale launch process can overlap the next mode.
            if name in ('slam', 'navigation'):
                if not self._stop_managed_modes(('slam', 'navigation')):
                    return {'success': False, 'message': 'Failed to stop manager-owned mapping/navigation mode'}
                # ros2 launch exits before every child has disappeared from
                # the graph. Give the owned process group a short settle time
                # before checking for a genuinely unowned publisher.
                time.sleep(0.25)
                self._reap_orphaned_mapping_navigation_processes()
                if self._has_unmanaged_mapping_navigation_process():
                    return {
                        'success': False,
                        'message': 'External mapping/navigation process detected; stop its owner before switching modes',
                    }

            # 停止冲突节点（不再通用清理，避免杀掉刚启动的进程）
            for conflict in config.get('conflicts_with', []):
                if conflict in self._processes and self._processes[conflict].poll() is None:
                    self._log('Auto-stopping conflict: ' + conflict)
                    if not self._kill_process(conflict):
                        return {
                            'success': False,
                            'message': 'Failed to stop conflicting mode: ' + conflict,
                        }

            # Visual motion modes have exactly one owner: this manager.  Clear
            # both managed and orphaned children before starting the opposite
            # mode, otherwise a stale follower can keep publishing commands.
            if name in ('follow', 'gesture'):
                other = 'gesture' if name == 'follow' else 'follow'
                other_proc = self._processes.get(other)
                if other_proc is not None and other_proc.poll() is None:
                    self._log('[launch ' + name + '] stopping ' + other)
                    if not self._kill_process(other):
                        return {
                            'success': False,
                            'message': 'Failed to stop conflicting mode: ' + other,
                        }
                stop_feature_residuals(other, self._logger)
            try:
                # Reuse any already-running Astra camera. This is broader than
                # navigation: an orphaned/active visual stack must never be
                # challenged by a second camera open attempt.
                launch_file = config['launch_file']
                navigation_running = (
                    (("navigation" in self._processes and
                      self._processes['navigation'].poll() is None) or
                     process_cmdline_contains('bt_navigator')))
                camera_process_running = process_cmdline_contains(
                    'astra_camera_node')
                base_motion_running = (
                    process_cmdline_contains('r3plus_driver') and
                    process_cmdline_contains('motion_arbiter'))
                # A full follow launch owns the base, arbiter and camera. Its
                # camera can outlive a previous launch teardown even though
                # the base/arbiter exited, which would otherwise select an
                # overlay with no consumer for /cmd_vel_follow.
                if (name in ('follow', 'gesture') and camera_process_running and
                        not navigation_running and not base_motion_running):
                    return {
                        'success': False,
                        'message': 'External camera process detected; stop its owner before starting ' + name,
                    }
                camera_graph_ready = self._topic_has_publishers(
                    '/camera/color/image_raw', wait_seconds=(
                        3.0 if camera_process_running else 0.0))
                # Astra publishes registered depth on the same stable depth
                # topic when depth_registration is enabled in the camera owner.
                depth_graph_ready = self._topic_has_publishers(
                    '/camera/depth/image_raw', wait_seconds=(
                        3.0 if camera_process_running and name == 'follow' else 0.0))
                depth_info_ready = self._topic_has_publishers(
                    '/camera/depth/camera_info', wait_seconds=(
                        1.0 if depth_graph_ready and name == 'follow' else 0.0))
                # An existing process is not sufficient evidence that frames
                # are available. Overlay launches may only reuse a live graph.
                camera_running = camera_graph_ready
                follow_camera_ready = (
                    camera_graph_ready and depth_graph_ready and depth_info_ready)
                if (name in ('follow', 'gesture', 'vision') and
                        camera_process_running and not camera_graph_ready):
                    return {
                        'success': False,
                        'message': 'Camera process is running but RGB frames are unavailable',
                    }
                # A camera can provide RGB while hardware depth is temporarily
                # unavailable. Follow still starts with visual target tracking
                # and laser safety; the follower reports that fallback mode.
                # Navigation owns camera startup.  A visual overlay may be
                # requested during the short camera warm-up window; its own
                # node reports waiting-for-frames and recovers once the graph
                # is live.  Rejecting here made follow, gesture and OCR fail
                # whenever users enabled them right after navigation.
                if (navigation_running and name in ('follow', 'gesture', 'vision') and
                        not camera_running):
                    self._log('[launch %s] navigation camera warming up; starting overlay' % name)
                if (navigation_running and
                        config.get('launch_file_navigation_overlay')):
                    launch_file = config['launch_file_navigation_overlay']
                    self._log('[launch ' + name + '] using navigation perception overlay')
                elif ((navigation_running or
                       (base_motion_running and camera_running)) and
                      config.get('launch_file_overlay')):
                    launch_file = config['launch_file_overlay']
                    self._log('[launch ' + name + '] using existing-camera overlay')
                elif name in ('follow', 'gesture') and (
                        ('base' in self._processes and
                         self._processes['base'].poll() is None) or
                        process_cmdline_contains('r3plus_driver')):
                    nodriver = config.get('launch_file_nodriver')
                    if nodriver:
                        launch_file = nodriver
                        self._log('[launch ' + name + '] using nodriver version')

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
                try:
                    proc = subprocess.Popen(
                        cmd, stdout=log_f, stderr=subprocess.STDOUT,
                        preexec_fn=os.setsid,
                        cwd=os.path.expanduser("~/ros_car/maps"),
                        env=self._child_environment)
                finally:
                    log_f.close()
                self._processes[name] = proc
                self._launch_started_at[name] = time.monotonic()
                self._log('[launch ' + name + '] PID=' + str(proc.pid))
                return {'success': True, 'message': name + ' launched (PID ' + str(proc.pid) + ')'}
            except Exception as e:
                return {'success': False, 'message': 'Launch failed: ' + str(e)}

    def _kill_process(self, name):
        """Terminate a managed process group and retain ownership on failure."""
        if name not in self._processes:
            return True
        proc = self._processes[name]
        if proc.poll() is not None:
            del self._processes[name]
            self._launch_started_at.pop(name, None)
            return True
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
            if proc.poll() is None:
                return False
        if proc.poll() is None:
            self._log('[kill ' + name + '] process still running')
            return False
        del self._processes[name]
        self._launch_started_at.pop(name, None)
        return True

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

    def _stop_managed_modes(self, names):
        """Stop only process groups launched by this manager instance."""
        for mode_name in names:
            if mode_name in self._processes and not self._kill_process(mode_name):
                return False
        return True

    @staticmethod
    def _has_unmanaged_mapping_navigation_process():
        """Refuse a dangerous mixed map publisher state instead of pkill."""
        return any(process_cmdline_contains(token) for token in (
            'all_sensors.launch.py', 'slam_toolbox', 'map_server', 'amcl',
            'controller_server', 'planner_server', 'bt_navigator',
            'behavior_server', 'lifecycle_manager'))

    @staticmethod
    def _process_cmdline_parts(pid):
        try:
            with open('/proc/%d/cmdline' % int(pid), 'rb') as handle:
                return [part.decode(errors='replace') for part in handle.read().split(b'\0') if part]
        except (OSError, ValueError):
            return []

    @staticmethod
    def _process_parent_pid(pid):
        try:
            with open('/proc/%d/status' % int(pid), 'r', encoding='ascii') as handle:
                for line in handle:
                    if line.startswith('PPid:'):
                        return int(line.split()[1])
        except (OSError, ValueError, IndexError):
            pass
        return None

    @classmethod
    def _orphaned_mapping_navigation_pids(cls):
        matches = []
        for entry in os.listdir('/proc'):
            if not entry.isdigit():
                continue
            pid = int(entry)
            if pid <= 1 or pid == os.getpid() or cls._process_parent_pid(pid) != 1:
                continue
            parts = cls._process_cmdline_parts(pid)
            basenames = {os.path.basename(part) for part in parts}
            if any(token in basenames for token in ORPHANED_MODE_PROCESS_TOKENS):
                matches.append((pid, ' '.join(parts[:4])))
        return matches

    def _reap_orphaned_mapping_navigation_processes(self):
        """Reap only PID-1 adopted stale Nav2/SLAM children after a crash."""
        reaped = []
        for pid, command in self._orphaned_mapping_navigation_pids():
            self._log('[mode switch] reaping orphan pid=%d cmd=%s' % (pid, command))
            try:
                os.kill(pid, signal.SIGTERM)
            except ProcessLookupError:
                continue
            except OSError as exc:
                self._log('[mode switch] unable to terminate orphan pid=%d: %s' % (pid, exc))
                continue
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and os.path.exists('/proc/%d' % pid):
                time.sleep(0.05)
            if os.path.exists('/proc/%d' % pid):
                try:
                    os.kill(pid, signal.SIGKILL)
                except (ProcessLookupError, OSError):
                    pass
            if not os.path.exists('/proc/%d' % pid):
                reaped.append(pid)
        if reaped:
            self._log('[mode switch] reaped orphan mapping/navigation pids: ' + ', '.join(map(str, reaped)))
        return reaped

    def terminate(self, name):
        if not name:
            return {'success': False, 'message': 'Empty node name'}
        with self._lock:
            if name == 'all':
                failed = []
                for running_name in list(self._processes.keys())[::-1]:
                    if not self._kill_process(running_name):
                        failed.append(running_name)
                if failed:
                    return {
                        'success': False,
                        'message': 'Failed to terminate: ' + ', '.join(failed),
                    }
                self._reap_orphaned_mapping_navigation_processes()
                return {'success': True, 'message': 'all managed functions terminated'}
            if name not in self._processes:
                # 只有 navigation 相关才清理残留进程（lifecycle 节点容易卡住）
                if name in FEATURE_RESIDUAL_PROCESSES:
                    stop_feature_residuals(name, self._logger)
                if name in ('slam', 'navigation'):
                    self._reap_orphaned_mapping_navigation_processes()
                return {'success': True, 'message': name + ' not running'}
            proc = self._processes[name]
            if proc.poll() is not None:
                del self._processes[name]
                self._launch_started_at.pop(name, None)
                if name in FEATURE_RESIDUAL_PROCESSES:
                    stop_feature_residuals(name, self._logger)
                if name in ('slam', 'navigation'):
                    self._reap_orphaned_mapping_navigation_processes()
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
                self._launch_started_at.pop(name, None)
                # 只有 navigation 停止时才全量清理残留（lifecycle 节点需要）
                if name in FEATURE_RESIDUAL_PROCESSES:
                    stop_feature_residuals(name, self._logger)
                if name in ('slam', 'navigation'):
                    self._reap_orphaned_mapping_navigation_processes()

                # voice 停止时，如果 follow/gesture 以 nodriver 版运行，
                # 只有当 base 也不在运行时才需要重启为完整版（含底盘驱动）
                # 如果 base 在运行，nodriver 版可以继续使用 base 的底盘驱动
                if name == 'voice':
                    base_running = 'base' in self._processes and self._processes['base'].poll() is None
                    # Navigation owns its driver and arbiter outside the
                    # manager's separate "base" entry.  Restarting an overlay
                    # as a full follow/gesture stack during voice reconfigure
                    # creates duplicate camera and motion-arbiter processes.
                    navigation_running = (
                        ('navigation' in self._processes and
                         self._processes['navigation'].poll() is None) or
                        process_cmdline_contains('bt_navigator'))
                    if not base_running and not navigation_running:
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
        self._manager = NodeManager(logger=self.get_logger(), ros_node=self)
        self._map_file_lock = threading.Lock()
        self._guide_last_seen = 0.0
        self._guide_instance_id = ''
        self._guide_launch_requested_at = 0.0
        self._guide_restart_times = []
        self._guide_state = 'idle'
        self._guide_command_pub = self.create_publisher(
            String, '/guide/command', 10)
        self._emergency_stop_pub = self.create_publisher(
            Empty, '/motion/emergency_stop', 10)
        self._follow_command_pub = self.create_publisher(
            String, '/follow/command', 10)
        visual_status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._follow_status_pub = self.create_publisher(
            String, '/follow/status', visual_status_qos)
        self._gesture_status_pub = self.create_publisher(
            String, '/gesture/status', visual_status_qos)
        self._gesture_mode_pub = self.create_publisher(
            String, '/motion/gesture_mode', visual_status_qos)
        self.create_subscription(
            String, '/guide/status', self._on_guide_heartbeat, 10)
        self._guide_health_timer = self.create_timer(
            2.0, self._monitor_guide_runtime)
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
        self._runtime_status_pub = self.create_publisher(
            String, '/r3plus/runtime_status', cached_qos)
        self._runtime_status_timer = self.create_timer(
            1.0, self._publish_runtime_status)
        self._publish_cached_voice_configs()
        self._publish_audio_status()
        self._publish_runtime_status()

        # Arm only after the first rosbridge client connects. Once armed, an
        # empty client set for the full grace period is treated as a real app
        # disconnect and all managed robot features are stopped.
        self._rosbridge_port = 9090
        # Allow normal phone background networking jitter without stopping a
        # tour immediately. A real disconnect still ends all motion features.
        self._client_disconnect_grace = 20.0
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

    def _on_guide_heartbeat(self, message):
        try:
            payload = json.loads(message.data or '{}')
            if not isinstance(payload, dict) or not payload.get('instanceId'):
                return
        except (TypeError, ValueError):
            return
        self._guide_last_seen = time.monotonic()
        self._guide_instance_id = str(payload.get('instanceId') or '')
        self._guide_state = str(payload.get('state') or 'idle')
        self._guide_restart_times = []

    def _guide_is_healthy(self):
        return bool(
            self._guide_instance_id and
            time.monotonic() - self._guide_last_seen <= 3.5)

    def _ensure_guide_runtime(self):
        if self._guide_is_healthy():
            return {'success': True, 'message': 'guide heartbeat ready'}
        status = self._manager.status().get('guide', {})
        now = time.monotonic()
        if status.get('running'):
            # A delayed DDS heartbeat under camera/BPU load does not mean the
            # launch process is dead. guide_runtime already respawns its child
            # nodes; restarting the whole launch here caused a resource storm.
            return {'success': True, 'message': 'guide runtime running'}
        result = self._manager.launch('guide')
        if result['success']:
            self._guide_launch_requested_at = now
        return result

    def _monitor_guide_runtime(self):
        status = self._manager.status().get('guide', {})
        if not status.get('running'):
            return
        # Health is reported to clients, but process ownership is authoritative
        # for restart decisions. Child nodes are respawned by the launch file.
        return

    def _publish_follow_stopped(self, reason):
        status = String()
        status.data = json.dumps({
            'state': 'stopped',
            'running': False,
            'reason': reason,
            'failureReason': reason,
            'at': int(time.time() * 1000),
        })
        self._follow_status_pub.publish(status)

    def _publish_follow_starting(self, reason='starting'):
        """Expose a binding state immediately for UI and voice starts."""
        status = String()
        status.data = json.dumps({
            'state': 'binding',
            'running': True,
            'reason': reason,
            'failureReason': '',
            'bindingProgress': 0,
            'bindingRequired': 4,
            'at': int(time.time() * 1000),
        })
        self._follow_status_pub.publish(status)

    def _stop_follow_safely(self, reason='stopped_by_user'):
        """Stop motion, clear the visual session, then reap its processes."""
        self._emergency_stop_pub.publish(Empty())
        command = String()
        command.data = json.dumps({
            'command': 'stop',
            'reason': reason,
            'requestId': 'manager_follow_stop_' + uuid.uuid4().hex,
        })
        self._follow_command_pub.publish(command)
        time.sleep(0.20)
        result = self._manager.terminate('follow')
        stop_feature_residuals('follow', self.get_logger())
        self._publish_follow_stopped(reason)
        return result

    def _stop_all_safely(self, reason='stop_all'):
        """Place an immediate zero-speed barrier before terminating runtimes."""
        self._emergency_stop_pub.publish(Empty())
        self._set_gesture_mode(False, reason)
        command = String()
        command.data = json.dumps({
            'command': 'stop',
            'reason': reason,
            'requestId': 'manager_stop_all_' + uuid.uuid4().hex,
        })
        self._follow_command_pub.publish(command)
        guide_command = String()
        guide_command.data = json.dumps({
            'action': 'stop',
            'requestId': 'manager_stop_all_' + uuid.uuid4().hex,
        })
        self._guide_command_pub.publish(guide_command)
        time.sleep(0.20)
        result = self._manager.terminate('all')
        self._publish_follow_stopped(reason)
        gesture_status = String()
        gesture_status.data = json.dumps({
            'state': 'stopped', 'running': False, 'reason': reason,
            'at': int(time.time() * 1000),
        })
        self._gesture_status_pub.publish(gesture_status)
        return result

    def _pause_guide_for_gesture(self):
        if self._guide_state not in (
                'starting', 'navigating', 'explaining',
                'waiting_next', 'waiting_clearance'):
            return
        command = String()
        command.data = json.dumps({
            'action': 'pause',
            'requestId': 'gesture_pause_' + uuid.uuid4().hex,
        })
        self._guide_command_pub.publish(command)
        self._emergency_stop_pub.publish(Empty())
        time.sleep(0.25)

    def _set_gesture_mode(self, active, reason):
        """Make hand control an explicit, safe Nav2 takeover."""
        message = String()
        message.data = json.dumps({
            'active': bool(active),
            'reason': str(reason),
            'at': int(time.time() * 1000),
        })
        self._gesture_mode_pub.publish(message)

    @staticmethod
    def _is_managed_map_name(map_name):
        return bool(MAP_NAME_PATTERN.fullmatch(str(map_name or '')))

    @staticmethod
    def _is_path_within_maps(path):
        maps_root = os.path.realpath(MAPS_DIR)
        candidate = os.path.realpath(path)
        try:
            return os.path.commonpath([maps_root, candidate]) == maps_root
        except ValueError:
            return False

    def _read_managed_map(self, map_name):
        """Return a validated YAML/image pair confined to MAPS_DIR."""
        if not self._is_managed_map_name(map_name):
            return None, 'Invalid map name'
        yaml_path = os.path.join(MAPS_DIR, map_name + '.yaml')
        if not self._is_path_within_maps(yaml_path) or not os.path.isfile(yaml_path):
            return None, 'Map file not found: ' + str(map_name)
        try:
            with open(yaml_path, 'r', encoding='utf-8') as map_file:
                config = yaml.safe_load(map_file) or {}
            image_value = str(config.get('image', '')).strip()
            if not image_value:
                return None, 'Map image is missing from yaml: ' + str(map_name)
            image_path = os.path.expanduser(image_value)
            if not os.path.isabs(image_path):
                image_path = os.path.join(os.path.dirname(yaml_path), image_path)
            image_path = os.path.realpath(image_path)
            if not self._is_path_within_maps(image_path):
                return None, 'Map image path is outside maps directory'
            if not os.path.isfile(image_path):
                return None, 'Map image not found: ' + str(map_name)
            if os.path.realpath(yaml_path) == image_path:
                return None, 'Map yaml and image must be different files'
        except (OSError, yaml.YAMLError, TypeError, ValueError) as exc:
            return None, 'Invalid map yaml: ' + str(exc)
        return {
            'mapName': map_name,
            'yamlPath': os.path.realpath(yaml_path),
            'imagePath': image_path,
        }, None

    def _list_managed_maps(self):
        items = []
        try:
            entries = os.listdir(MAPS_DIR)
        except OSError as exc:
            return {'success': False, 'message': 'Unable to read maps directory: ' + str(exc)}
        for filename in entries:
            if not filename.endswith('.yaml'):
                continue
            map_name = filename[:-5]
            managed, error = self._read_managed_map(map_name)
            if error:
                self.get_logger().warn('Skipping invalid map %s: %s' % (map_name, error))
                continue
            try:
                yaml_stat = os.stat(managed['yamlPath'])
                image_stat = os.stat(managed['imagePath'])
                engine, pose_graph, artifact_error = self._manager._navigation_localization_artifacts(
                    managed['yamlPath'])
                items.append({
                    'mapName': map_name,
                    'yamlMtime': int(yaml_stat.st_mtime * 1000),
                    'imageName': os.path.basename(managed['imagePath']),
                    'imageBytes': int(image_stat.st_size),
                    'localizationEngine': engine if not artifact_error else 'invalid',
                    'poseGraphName': os.path.basename(pose_graph) if pose_graph else '',
                    'poseGraphError': artifact_error or '',
                })
            except OSError as exc:
                self.get_logger().warn('Skipping unreadable map %s: %s' % (map_name, exc))
        items.sort(key=lambda item: item['mapName'])
        return {'success': True, 'message': json.dumps({'items': items}, ensure_ascii=False)}

    def _delete_managed_map(self, map_name, allow_while_mapping=False):
        if (not allow_while_mapping and
                self._manager.status().get('slam', {}).get('running')):
            return {'success': False, 'message': 'Cannot delete maps while mapping is active'}
        with self._map_file_lock:
            managed, error = self._read_managed_map(map_name)
            if error:
                return {'success': False, 'message': error}
            staging_root = os.path.join(MAPS_DIR, '.map_delete_staging')
            staging_dir = os.path.join(staging_root, str(uuid.uuid4()))
            moved = []
            try:
                os.makedirs(staging_dir, mode=0o700, exist_ok=False)
                artifact_paths = [managed['yamlPath'], managed['imagePath']]
                graph_base = os.path.splitext(managed['yamlPath'])[0]
                for suffix in ('.posegraph', '.data'):
                    artifact_path = graph_base + suffix
                    if os.path.isfile(artifact_path):
                        artifact_paths.append(artifact_path)
                for source_path in artifact_paths:
                    staged_path = os.path.join(staging_dir, os.path.basename(source_path))
                    os.replace(source_path, staged_path)
                    moved.append((source_path, staged_path))
                try:
                    shutil.rmtree(staging_dir)
                except OSError as cleanup_exc:
                    # The map is already safely out of the live directory.
                    # Keep the staging directory for later cleanup rather than
                    # attempting an unsafe rollback of partially deleted files.
                    self.get_logger().warn(
                        'Map deleted but staging cleanup failed: ' + str(cleanup_exc))
                try:
                    os.rmdir(staging_root)
                except OSError:
                    pass
                self.get_logger().info('Deleted managed map: ' + str(map_name))
                return {'success': True, 'message': 'Map deleted: ' + str(map_name)}
            except OSError as exc:
                rollback_errors = []
                for source_path, staged_path in reversed(moved):
                    try:
                        if os.path.exists(staged_path):
                            os.replace(staged_path, source_path)
                    except OSError as rollback_exc:
                        rollback_errors.append(str(rollback_exc))
                shutil.rmtree(staging_dir, ignore_errors=True)
                message = 'Map deletion failed: ' + str(exc)
                if rollback_errors:
                    message += '; rollback failed: ' + '; '.join(rollback_errors)
                return {'success': False, 'message': message}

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

    def _topic_is_live(self, topic):
        try:
            return bool(self.get_publishers_info_by_topic(topic))
        except Exception:
            return False

    def _runtime_snapshot(self):
        """Expose readiness separately from a launch process being alive."""
        nodes = self._manager.status()

        def state(name, ready, reason=''):
            running = bool(nodes.get(name, {}).get('running'))
            if ready:
                phase = 'ready'
            elif running:
                phase = 'starting'
            else:
                phase = 'stopped'
            return {
                'state': phase,
                'running': running,
                'ready': bool(ready),
                'reason': reason if not ready else '',
            }

        base_ready = (process_cmdline_contains('r3plus_driver') and
                      process_cmdline_contains('motion_arbiter'))
        slam_ready = (nodes.get('slam', {}).get('running') and
                      self._topic_is_live('/scan') and self._topic_is_live('/map'))
        navigation_ready = (nodes.get('navigation', {}).get('running') and
                            process_cmdline_contains('bt_navigator') and
                            self._topic_is_live('/map'))
        guide_ready = self._guide_is_healthy()
        voice_ready = (nodes.get('voice', {}).get('running') and
                       process_cmdline_contains('voice_control'))
        camera_live = self._topic_is_live('/camera/color/image_raw')
        navigation_visual_runtime = bool(nodes.get('navigation', {}).get('running'))
        follow_detection_topic = (
            '/perception/detection/navigation_body' if navigation_visual_runtime
            else '/perception/detection/follow_body')
        gesture_detection_topic = (
            '/perception/detection/navigation_body' if navigation_visual_runtime
            else '/hobot_mono2d_body_detection')
        follow_ready = (bool(nodes.get('follow', {}).get('running')) and
                        process_cmdline_contains('person_follower') and
                        camera_live and self._topic_is_live(follow_detection_topic))
        gesture_ready = (bool(nodes.get('gesture', {}).get('running')) and
                         process_cmdline_contains('gesture_remap') and
                         camera_live and self._topic_is_live(gesture_detection_topic))

        return {
            'at': int(time.time() * 1000),
            'features': {
                'base': state('base', base_ready, 'driver or motion arbiter unavailable'),
                'slam': state('slam', slam_ready, 'scan or map is unavailable'),
                'navigation': state('navigation', navigation_ready,
                                    'map or NavigateToPose server is unavailable'),
                'guide': state('guide', guide_ready, 'guide heartbeat unavailable'),
                'voice': state('voice', voice_ready, 'voice process unavailable'),
                'music': state('music', bool(nodes.get('music', {}).get('running')),
                               'music process unavailable'),
                'follow': state('follow', follow_ready,
                                'camera, body detection, or follow controller unavailable'),
                'gesture': state('gesture', gesture_ready,
                                 'camera, body detection, or gesture controller unavailable'),
                'vision': state('vision', bool(nodes.get('vision', {}).get('running')) and camera_live,
                                'camera frames unavailable'),
            },
        }

    def _publish_runtime_status(self):
        message = String()
        message.data = json.dumps(self._runtime_snapshot(), ensure_ascii=False)
        self._runtime_status_pub.publish(message)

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
            # Backgrounding is allowed while the TCP connection remains alive.
            # It must never grant a lease after that connection has disappeared.
            self._client_background_until = 0.0
            self._client_background_session = session_id
            self.get_logger().info(
                'Client entered background; TCP disconnect monitoring remains active')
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
        if now - self._client_last_seen < self._client_disconnect_grace:
            return

        self._client_disconnect_handled = True
        self.get_logger().warn(
            'All rosbridge clients disconnected for %.1fs; stopping all features' %
            self._client_disconnect_grace)
        result = self._stop_all_safely('client_disconnected')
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
        if rclpy.ok():
            try:
                self._stop_all_safely('manager_shutdown')
            except Exception as exc:
                self.get_logger().error(
                    'Manager shutdown cleanup failed: ' + str(exc))
                try:
                    self._manager.terminate('all')
                except Exception as terminate_exc:
                    self.get_logger().error(
                        'Manager process cleanup failed: ' + str(terminate_exc))
        else:
            # ExternalShutdownException means publishers are already invalid;
            # process ownership must still be released without ROS publishes.
            try:
                self._manager.terminate('all')
            except Exception:
                pass
        self._discovery.stop()
        super().destroy_node()

    # ---- 电池 ----
    def _battery_cb(self, msg):
        self._battery_voltage = msg.data

    def _get_battery(self):
        return self._battery_voltage

    # ---- start/stop ----
    def _handle_start(self, request, response, name):
        # voice_control.launch runs with start_tts:=false; the guide runtime
        # owns the single shared TTS player used by voice, tours and exhibits.
        # Other features must never wait for this optional runtime.
        if name == 'voice':
            guide_result = self._ensure_guide_runtime()
            if not guide_result['success']:
                response.success = False
                response.message = 'TTS runtime failed: ' + guide_result['message']
                return response
        if name == 'gesture':
            stop_result = self._stop_follow_safely('mode_switch')
            if not stop_result['success']:
                response.success = False
                response.message = stop_result['message']
                return response
            self._pause_guide_for_gesture()
        elif name == 'follow':
            self._emergency_stop_pub.publish(Empty())
            self._set_gesture_mode(False, 'follow_started')
            gesture_result = self._manager.terminate('gesture')
            if not gesture_result['success']:
                response.success = False
                response.message = gesture_result['message']
                return response
        result = self._manager.launch(name)
        if name == 'gesture':
            self._set_gesture_mode(bool(result['success']),
                                   'gesture_started' if result['success'] else 'gesture_start_failed')
        if name == 'follow' and result['success']:
            self._publish_follow_starting()
        if name == 'guide' and result['success']:
            self._guide_launch_requested_at = time.monotonic()
        if name == 'voice':
            self._publish_cached_voice_configs()
        response.success = result['success']
        response.message = result['message']
        self.get_logger().info('Start ' + name + ': ' + result["message"])
        return response

    def _handle_stop(self, request, response, name):
        if name == 'follow':
            result = self._stop_follow_safely('stopped_by_user')
        else:
            if name == 'gesture':
                self._emergency_stop_pub.publish(Empty())
                self._set_gesture_mode(False, 'gesture_stopped')
            result = self._manager.terminate(name)
            if result['success'] and name == 'gesture':
                status = String()
                status.data = json.dumps({
                    'state': 'stopped',
                    'running': False,
                    'reason': 'stopped_by_user',
                    'at': int(time.time() * 1000),
                })
                self._gesture_status_pub.publish(status)
        response.success = result['success']
        response.message = result['message']
        self.get_logger().info('Stop ' + name + ': ' + result["message"])
        return response

    # ---- 旧版兼容 ----
    def _handle_launch(self, request, response):
        name = request.name if hasattr(request, 'name') else ''
        if name == 'maps:list':
            result = self._list_managed_maps()
            response.success = result['success']
            response.message = result['message']
            return response
        if name.startswith('maps:delete:'):
            result = self._delete_managed_map(name[len('maps:delete:'):])
            response.success = result['success']
            response.message = result['message']
            return response
        if name.startswith('maps:discard:'):
            result = self._delete_managed_map(
                name[len('maps:discard:'):], allow_while_mapping=True)
            response.success = result['success']
            response.message = result['message']
            return response
        base_name = name.split(':', 1)[0]
        if base_name == 'voice':
            guide_result = self._ensure_guide_runtime()
            if not guide_result['success']:
                response.success = False
                response.message = 'TTS runtime failed: ' + guide_result['message']
                return response
        if base_name == 'gesture':
            stop_result = self._stop_follow_safely('mode_switch')
            if not stop_result['success']:
                response.success = False
                response.message = stop_result['message']
                return response
            self._pause_guide_for_gesture()
        elif base_name == 'follow':
            self._emergency_stop_pub.publish(Empty())
            self._set_gesture_mode(False, 'follow_started')
            gesture_result = self._manager.terminate('gesture')
            if not gesture_result['success']:
                response.success = False
                response.message = gesture_result['message']
                return response
        result = self._manager.launch(name)
        if base_name == 'gesture':
            self._set_gesture_mode(bool(result['success']),
                                   'gesture_started' if result['success'] else 'gesture_start_failed')
        if base_name == 'follow' and result['success']:
            self._publish_follow_starting()
        if base_name == 'guide' and result['success']:
            self._guide_launch_requested_at = time.monotonic()
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_terminate(self, request, response):
        name = request.name if hasattr(request, 'name') else ''
        if name == 'follow':
            result = self._stop_follow_safely('stopped_by_user')
        else:
            if name == 'gesture':
                self._emergency_stop_pub.publish(Empty())
                self._set_gesture_mode(False, 'gesture_stopped')
            result = self._manager.terminate(name)
            if result['success'] and name == 'gesture':
                status = String()
                status.data = json.dumps({
                    'state': 'stopped',
                    'running': False,
                    'reason': 'stopped_by_user',
                    'at': int(time.time() * 1000),
                })
                self._gesture_status_pub.publish(status)
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_stop_all(self, request, response):
        result = self._stop_all_safely('stop_all')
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
            'runtime': self._runtime_snapshot(),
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

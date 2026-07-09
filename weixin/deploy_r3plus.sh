#!/bin/bash
# R3 PLUS 守护节点部署脚本
# 在小车上执行

set -e

echo "=== 1. 创建 r3plus_interfaces 包 ==="
cd /home/sunrise/ros_car/src

mkdir -p r3plus_interfaces/srv

cat > r3plus_interfaces/srv/Launch.srv << 'EOF'
string name
---
bool success
string message
EOF

cat > r3plus_interfaces/CMakeLists.txt << 'EOF'
cmake_minimum_required(VERSION 3.8)
project(r3plus_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Launch.srv"
)

ament_package()
EOF

cat > r3plus_interfaces/package.xml << 'EOF'
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>r3plus_interfaces</name>
  <version>0.1.0</version>
  <description>R3 PLUS custom ROS2 interfaces</description>
  <maintainer email="dev@r3plus.com">R3 PLUS</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
EOF

echo "=== 2. 创建 r3plus_manager 包 ==="

mkdir -p r3plus_manager/r3plus_manager
mkdir -p r3plus_manager/resource

cat > r3plus_manager/r3plus_manager/__init__.py << 'EOF'
"""R3 PLUS Node Manager package"""
EOF

touch r3plus_manager/resource/r3plus_manager

cat > r3plus_manager/r3plus_manager/r3plus_manager_node.py << 'PYEOF'
#!/usr/bin/env python3
"""
R3 PLUS 节点管理器
ROS2 守护节点，提供远程启停 ROS2 节点的服务。
小程序通过 rosbridge 调用 /start_xxx /stop_xxx 服务。

新增功能：
  - 电池监控：订阅 /battery (Float32)
  - UDP 发现：监听端口 9120
"""
import os
import subprocess
import signal
import threading
import json
import socket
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
        'description': '人体跟随 (依赖 base 驱动)',
        'conflicts_with': ['slam', 'navigation'],
    },
}

BAT_VOLT_FULL = 12.6
BAT_VOLT_CUTOFF = 10.5
UDP_PORT = 9120
UDP_MAGIC = b'R3PLUS_DISCOVER'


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


def get_ros_domain_id():
    return os.environ.get('ROS_DOMAIN_ID', '0')


class NodeManager:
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
                return {'success': True, 'message': f'{name} not running'}
            proc = self._processes[name]
            if proc.poll() is not None:
                del self._processes[name]
                return {'success': True, 'message': f'{name} already stopped'}
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    proc.wait(timeout=2)
                del self._processes[name]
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
        self._sock.settimeout(1.0)
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)
        if self._sock:
            self._sock.close()

    def _loop(self):
        while self._running:
            try:
                data, addr = self._sock.recvfrom(1024)
                if data.strip() == UDP_MAGIC:
                    self._reply(addr)
            except socket.timeout:
                continue
            except Exception:
                if self._running:
                    continue
                break

    def _reply(self, addr):
        battery = self._battery_getter()
        info = {
            'device': 'r3plus',
            'hostname': socket.gethostname(),
            'ip': get_local_ip(),
            'ros_domain_id': get_ros_domain_id(),
            'battery_voltage': round(battery, 2) if battery > 0 else 0.0,
            'battery_percent': voltage_to_percent(battery) if battery > 0 else 0.0,
        }
        try:
            self._sock.sendto(json.dumps(info).encode(), addr)
        except Exception:
            pass


class R3PlusManagerNode(Node):
    def __init__(self):
        super().__init__('r3plus_manager')
        self._manager = NodeManager(logger=self.get_logger())
        self._battery_voltage = 0.0
        self._battery_sub = self.create_subscription(Float32, '/battery', self._battery_cb, 10)
        self._create_start_stop_services()
        if HAS_CUSTOM_SRV:
            self._launch_srv = self.create_service(LaunchSrv, '/r3plus/launch', self._handle_launch)
            self._terminate_srv = self.create_service(LaunchSrv, '/r3plus/terminate', self._handle_terminate)
        else:
            self._launch_srv = self.create_service(Trigger, '/r3plus/launch', self._handle_launch_trigger)
            self._terminate_srv = self.create_service(Trigger, '/r3plus/terminate', self._handle_terminate_trigger)
        self._status_srv = self.create_service(Trigger, '/r3plus/status', self._handle_status)
        self._discovery = UdpDiscovery(self._get_battery)
        self._discovery.start()
        self.get_logger().info('R3 PLUS Manager started')

    def _create_start_stop_services(self):
        for name in LAUNCH_CONFIG:
            self.create_service(Trigger, f'/start_{name}', lambda req, res, n=name: self._handle_start(req, res, n))
            self.create_service(Trigger, f'/stop_{name}', lambda req, res, n=name: self._handle_stop(req, res, n))

    def destroy_node(self):
        self._discovery.stop()
        super().destroy_node()

    def _battery_cb(self, msg):
        self._battery_voltage = msg.data

    def _get_battery(self):
        return self._battery_voltage

    def _handle_start(self, request, response, name):
        result = self._manager.launch(name)
        response.success = result['success']
        response.message = result['message']
        return response

    def _handle_stop(self, request, response, name):
        result = self._manager.terminate(name)
        response.success = result['success']
        response.message = result['message']
        return response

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
            'voltage': round(self._battery_voltage, 2),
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
PYEOF

cat > r3plus_manager/setup.py << 'EOF'
from setuptools import setup

package_name = 'r3plus_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='R3 PLUS',
    maintainer_email='dev@r3plus.com',
    description='R3 PLUS Node Manager',
    license='MIT',
    entry_points={
        'console_scripts': [
            'r3plus_manager_node = r3plus_manager.r3plus_manager_node:main',
        ],
    },
)
EOF

cat > r3plus_manager/package.xml << 'EOF'
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>r3plus_manager</name>
  <version>0.1.0</version>
  <description>R3 PLUS Node Manager</description>
  <maintainer email="dev@r3plus.com">R3 PLUS</maintainer>
  <license>MIT</license>
  <depend>rclpy</depend>
  <depend>std_srvs</depend>
  <depend>r3plus_interfaces</depend>
  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
EOF

echo "=== 3. 编译 r3plus_interfaces ==="
cd /home/sunrise/ros_car
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true
colcon build --packages-select r3plus_interfaces
source install/setup.bash

echo "=== 4. 编译 r3plus_manager ==="
colcon build --packages-select r3plus_manager
source install/setup.bash

echo "=== 5. 验证 ==="
ros2 pkg list | grep r3plus

echo "=== 部署完成 ==="

# Ackermann 节点管理器

ROS2 守护节点，提供远程启停 ROS2 节点的服务。微信小程序通过 rosbridge WebSocket 调用这些服务，实现**一键启动/停止功能**，无需在小车终端手动输入命令。

## 架构

```
┌──────────────┐     WebSocket      ┌──────────────┐     ROS2 Service     ┌──────────────────┐
│  微信小程序   │ ────────────────→ │  rosbridge    │ ──────────────────→ │  r3plus_manager  │
│  (遥控器 UI)  │ ←──────────────── │  (端口 9090)  │ ←────────────────── │  (守护节点)      │
└──────────────┘                    └──────────────┘                      └──────────────────┘
                                                                                │
                                                                    subprocess │ ros2 launch
                                                                                ▼
                                                                    ┌──────────────────┐
                                                                    │  SLAM / Nav2 /   │
                                                                    │  Follow / ...    │
                                                                    └──────────────────┘
```

## 服务接口

| 服务 | 类型 | 说明 |
|------|------|------|
| `/r3plus/launch` | `r3plus_interfaces/srv/Launch` | 启动指定节点 |
| `/r3plus/terminate` | `r3plus_interfaces/srv/Launch` | 停止指定节点 |
| `/r3plus/status` | `std_srvs/srv/Trigger` | 查询所有节点运行状态 |

### Launch.srv

```
string name        # 节点名称
---
bool success       # 是否成功
string message     # 结果描述
```

### 支持的节点名称

| 名称 | Launch 文件 | 说明 |
|------|------------|------|
| `base` | `r3plus_bringup/base.launch.py` | 基础驱动节点 |
| `slam` | `r3plus_bringup/slam.launch.py` | SLAM 建图 |
| `navigation` | `r3plus_bringup/navigation.launch.py` | 导航 (Nav2) |
| `follow` | `r3plus_features/follow.launch.py` | 人体跟随 |
| `gesture` | `r3plus_features/gesture.launch.py` | 手势控制 |
| `voice` | `r3plus_features/voice.launch.py` | 语音控制 |
| `vision` | `r3plus_features/vision.launch.py` | 视觉识别 |

## 安装

### 1. 编译自定义消息接口

```bash
cd ~/ros2_ws/src
# 将 r3plus_interfaces 复制到 src 目录
colcon build --packages-select r3plus_interfaces
source install/setup.bash
```

### 2. 编译管理器

```bash
cd ~/ros2_ws/src
# 将 r3plus_manager 复制到 src 目录
colcon build --packages-select r3plus_manager
source install/setup.bash
```

### 3. 启动管理器

```bash
ros2 run r3plus_manager r3plus_manager_node
```

### 4. 开机自启 (systemd)

创建 `/etc/systemd/system/r3plus-manager.service`：

```ini
[Unit]
Description=Ackermann Node Manager
After=network.target

[Service]
Type=simple
User=ros
ExecStart=/bin/bash -c "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 run r3plus_manager r3plus_manager_node"
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
```

启用：

```bash
sudo systemctl enable r3plus-manager
sudo systemctl start r3plus-manager
```

## 测试

```bash
# 启动 SLAM
ros2 service call /r3plus/launch r3plus_interfaces/srv/Launch "{name: 'slam'}"

# 查询状态
ros2 service call /r3plus/status std_srvs/srv/Trigger

# 停止 SLAM
ros2 service call /r3plus/terminate r3plus_interfaces/srv/Launch "{name: 'slam'}"
```

## 配置 Launch 文件

你需要根据实际小车配置修改 `r3plus_manager_node.py` 中的 `LAUNCH_CONFIG` 字典，将 `package` 和 `launch_file` 指向你的实际 ROS2 包和 launch 文件。

例如，如果你的 SLAM launch 文件在 `slam_toolbox` 包中：

```python
'slam': {
    'package': 'slam_toolbox',
    'launch_file': 'online_async_launch.py',
    'description': 'SLAM 建图节点',
},
```

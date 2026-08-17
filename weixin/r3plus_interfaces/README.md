# Ackermann 自定义 ROS2 接口定义

## 服务

### srv/Launch.srv
用于远程启动/停止节点

```
string name        # 节点名称：base, slam, navigation, follow, gesture, voice, vision
---
bool success       # 是否成功
string message     # 结果描述
```

## 安装

```bash
cd ~/ros2_ws/src
# 将 r3plus_interfaces 放入 src 目录
colcon build --packages-select r3plus_interfaces
source install/setup.bash
```

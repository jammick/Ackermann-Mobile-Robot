---
tags:
  - ROS2包
  - 节点管理
  - UDP发现
---

# r3plus_manager

节点生命周期管理器，提供远程启停 ROS2 节点的服务，UDP 设备发现和电池监控。

## 包信息

| 属性 | 值 |
|---|---|
| 构建类型 | ament_python |
| 路径 | `src/r3plus_manager/` |
| 核心节点 | `r3plus_manager_node.py` |

## 核心功能

### 1. 节点启停管理

通过 ROS2 服务远程控制各功能模式的启停，自动处理模式冲突。

#### 模式配置表

| 模式 | 包 | Launch文件 | 冲突模式 |
|---|---|---|---|
| base | r3plus_bringup | bringup.launch.py | slam, navigation |
| slam | yahboomcar_ctrl | all_sensors.launch.py (use_slam:=true) | base, navigation |
| navigation | yahboomcar_ctrl | all_sensors.launch.py (use_nav2:=true) | base, slam |
| follow | yahboomcar_ctrl | person_follow.launch.py | base, slam, navigation, gesture |
| gesture | yahboomcar_ctrl | gesture_control.launch.py | follow |
| voice | yahboomcar_ctrl | voice_control.launch.py | — |
| vision | r3plus_bringup | bringup.launch.py | — |

#### 冲突处理逻辑

- 启动新模式时，自动停止冲突模式
- follow/gesture 互斥：启动 gesture 时 pkill person_follower，反之亦然
- navigation 启动前异步清理残留进程（防止 lifecycle 节点卡住）
- voice 运行时 follow/gesture 使用 nodriver 版本（共享底盘驱动）
- voice 停止时，如果 base 不在运行，重启 follow/gesture 为完整版

#### 进程管理

- 使用 `subprocess.Popen` + `os.setsid` 启动进程组
- 优雅终止：先 SIGTERM 进程组 → 等 5 秒 → 超时 SIGKILL
- navigation 停止时全量清理残留进程（lifecycle 节点需要）

### 2. UDP 设备发现

| 参数 | 值 |
|---|---|
| 端口 | 9091 |
| 广播间隔 | 2 秒 |
| 探测魔数 | `R3PLUS_DISCOVER` |

#### 工作模式

- **主动广播**：每 2 秒向局域网广播设备信息
- **被动回复**：收到探测包立即回复

#### 广播消息格式

```json
{
  "name": "hostname",
  "model": "R3 PLUS",
  "ip": "192.168.x.x",
  "rosbridge_port": 9090,
  "battery": 85
}
```

### 3. 电池监控

- 订阅 `/battery` (Float32) 获取电压
- 电压→百分比转换：`(V - 10.5) / (12.6 - 10.5) * 100`
- 满电 12.6V，截止 10.5V

## 服务接口

### 新版服务（小程序使用）

```
/start_base      /stop_base
/start_slam      /stop_slam
/start_navigation /stop_navigation
/start_follow    /stop_follow
/start_gesture   /stop_gesture
/start_voice     /stop_voice
/start_vision    /stop_vision
```

类型：`std_srvs/srv/Trigger`

### 旧版兼容

| 服务 | 类型 | 说明 |
|---|---|---|
| `/r3plus/launch` | Launch/Trigger | 启动节点 |
| `/r3plus/terminate` | Launch/Trigger | 停止节点 |
| `/r3plus/status` | Trigger | 查询状态（JSON） |

### status 返回格式

```json
{
  "nodes": {
    "base": {"running": true, "pid": 1234},
    "slam": {"running": false, "pid": null}
  },
  "battery": {"voltage": 12.1, "percentage": 76.2},
  "hostname": "sunrise",
  "ip": "192.168.3.183"
}
```

## 残留进程清理

navigation 模式启动/停止时会清理残留 ROS 进程，防止 lifecycle 节点卡住：

清理列表包括：astra_camera_node, ydlidar_ros2_driver, nav2_amcl, nav2_controller, nav2_planner, slam_toolbox, r3plus_driver, person_follower, gesture_control, voice_control 等 30+ 个进程名。

清理策略：先 SIGTERM → 等 1 秒 → 再 SIGKILL，排除 manager 管理的进程 PID。

## Systemd 服务

```bash
# 安装服务
sudo cp r3plus-manager.service /etc/systemd/system/
sudo systemctl enable r3plus-manager
sudo systemctl start r3plus-manager
```

服务文件：`weixin/r3plus-manager.service`

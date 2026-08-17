---
tags:
  - ROS2包
  - 底盘驱动
  - EKF
---

# r3plus_bringup

核心底盘驱动功能包，提供阿克曼运动学驱动、里程计、IMU 数据发布和 EKF 传感器融合。

## 包信息

| 属性 | 值 |
|---|---|
| 构建类型 | ament_python |
| 路径 | `src/r3plus_bringup/` |
| 核心节点 | `ackermann_driver.py` |
| 依赖 | Rosmaster_Lib, robot_localization |

## 目录结构

```
r3plus_bringup/
├── r3plus_bringup/
│   └── ackermann_driver.py      # 主驱动节点
├── config/
│   ├── r3plus.yaml              # 驱动参数
│   └── ekf.yaml                 # EKF 传感器融合配置
├── launch/
│   └── bringup.launch.py        # 基础驱动 + robot_state_publisher + EKF
├── package.xml
└── setup.py
```

## 核心节点：ackermann_driver.py

详见 [[04-核心节点详解/阿克曼驱动节点|阿克曼驱动节点]]

### 发布话题

| 话题 | 类型 | 频率 | 内容 |
|---|---|---|---|
| `/vel_raw` | Twist | 50Hz | 编码器原始速度 (Vx, Vz) |
| `/odom` | Odometry | 50Hz | 里程计（编码器Vx + IMU偏航） |
| `/imu` | Imu | 50Hz | IMU 姿态 + 角速度 + 加速度 |
| `/battery` | Float32 | 50Hz | 电池电压 |
| TF: odom→base_footprint | TransformStamped | 50Hz | 实时位姿变换 |

### 订阅话题

| 话题 | 类型 | 回调 | 说明 |
|---|---|---|---|
| `/cmd_vel` | Twist | `cmd_cb` | 速度指令 (vx m/s, omega rad/s) |

### 服务

| 服务 | 类型 | 功能 |
|---|---|---|
| `/reset_odom` | Trigger | 重置里程计到原点 |
| `/set_beep` | SetBool | 蜂鸣器控制 |

### 关键参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `serial_port` | `/dev/ttyUSB0` | MCU 串口设备 |
| `serial_baud` | 115200 | 串口波特率 |
| `car_type` | 5 | Rosmaster_Lib 车型编号 |
| `akm_servo_mid` | 130 | 舵机中位角度 |
| `loop_rate` | 50.0 | 主循环频率 Hz |
| `speed_limit` | 1500 | 最大速度 mm/s |
| `steer_limit` | 30 | 最大转向角 度 |
| `wheelbase` | 0.1433 | 轴距 m (MCU: AKM_LENGTH=143.3mm) |
| `angular_vel_deadzone` | 0.05 | 角速度死区 rad/s |
| `stop_vx_threshold` | 0.03 | 停车线速度阈值 m/s |
| `stop_omega_threshold` | 0.1 | 停车角速度阈值 rad/s |
| `reverse_min_vx` | 0.08 | 最小倒车速度 m/s |
| `cmd_timeout` | 0.3 | 指令超时停车 秒 |

## EKF 配置

详见 [[05-配置详解/EKF配置详解|EKF配置详解]]

### 融合策略

| 数据源 | 融合项 | 不融合项 | 原因 |
|---|---|---|---|
| `/odom` | Vx | ❌ vyaw | odom.twist.angular.z 已含 IMU 陀螺仪 |
| `/imu` | yaw, vyaw, ax | ❌ roll, pitch | 地面机器人 roll/pitch 噪声大 |

### 关键设计

- `publish_tf: false` — EKF 不发布 TF，由驱动节点 50Hz 发布
- `two_d_mode: true` — 2D 模式，忽略 Z 轴
- `frequency: 30.0` — EKF 输出频率

## launch 文件

### bringup.launch.py

启动基础驱动栈：

1. `r3plus_driver` — 底盘驱动节点
2. `robot_state_publisher` — URDF → TF
3. `ekf_filter_node` — EKF 传感器融合

```bash
ros2 launch r3plus_bringup bringup.launch.py
```

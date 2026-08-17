---
tags:
  - 配置
  - EKF
  - 传感器融合
---

# EKF配置详解

`r3plus_bringup/config/ekf.yaml`

robot_localization EKF 传感器融合配置，融合编码器速度 + IMU 偏航/角速度/加速度。

## 核心设计

### publish_tf: false

EKF 不发布 TF，由驱动节点 50Hz 直接发布。原因：

- EKF TF 只有 25.5Hz（受传感器输入率限制）
- 低频 TF 导致 AMCL 粒子预测滞后 → 粒子漂移
- 驱动节点 TF 有编码器漂移但 AMCL 激光校正补偿
- EKF 仍发布 `/odometry/filtered` 话题（Nav2 闭环用）

### 避免三重计数

驱动节点的 `/odom` 中 `twist.angular.z` 已包含 IMU 陀螺仪数据。EKF 配置：

| 数据源 | 融合 | 不融合 | 原因 |
|---|---|---|---|
| `/odom` | Vx (true) | vyaw (false) | odom.angular.z 已含 IMU |
| `/imu` | yaw (true), vyaw (true), ax (true) | roll, pitch | 地面机器人噪声大 |

## 传感器配置矩阵

### /odom (odom0)

```
[x,  y,  z,  roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]
[F,  F,  F,   F,    F,    F,   T,  F,  F,   F,     F,      F,    F,  F,  F ]
```

仅融合 Vx（编码器线速度），不融合 vyaw（已含 IMU 陀螺仪数据）。

### /imu (imu0)

```
[x,  y,  z,  roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]
[F,  F,  F,   F,    F,    T,   F,  F,  F,   F,     F,      T,    T,  F,  F ]
```

融合：yaw（偏航角）、vyaw（偏航角速度）、ax（前进加速度）。

不融合 roll/pitch：地面机器人的 roll/pitch 传感器数据噪声大，不可靠。

## 全局参数

| 参数 | 值 | 说明 |
|---|---|---|
| frequency | 30.0 | EKF 输出频率 |
| sensor_timeout | 0.1 | 传感器超时 |
| two_d_mode | true | 2D 模式，忽略 Z 轴 |
| publish_tf | false | 不发布 TF |
| publish_acceleration | false | 不发布加速度 |
| map_frame | map | 地图坐标系 |
| odom_frame | odom | 里程计坐标系 |
| base_link_frame | base_footprint | 基座坐标系 |
| world_frame | odom | 世界坐标系 |

## 过程噪声协方差

15×15 对角矩阵，关键值：

| 状态 | 噪声 | 说明 |
|---|---|---|
| x, y | 0.10 | 位置噪声 |
| z | 0.06 | 高度噪声（2D 模式下不重要） |
| roll, pitch | 0.03 | 姿态噪声 |
| yaw | 0.06 | 偏航噪声 |
| vx, vy | 0.025 | 速度噪声 |
| vz | 0.04 | 垂直速度噪声 |
| vroll, vpitch | 0.01 | 角速度噪声 |
| vyaw | 0.02 | 偏航角速度噪声 |
| ax | 0.01 | 加速度噪声 |
| ay | 0.01 | 侧向加速度噪声 |
| az | 0.015 | 垂直加速度噪声 |

## 初始估计协方差

极小值 (1e-9)，表示对初始状态非常自信。

## 数据流总结

```
MCU串口 → r3plus_driver ─┬── /odom (Vx编码器 + IMU偏航) ──→ EKF
                         ├── /imu (姿态+陀螺仪+加速度) ──→ EKF
                         └── TF: odom→base_footprint (50Hz)

EKF ──→ /odometry/filtered (30Hz, 更平滑) ──→ Nav2 odom_topic
     (不发布 TF)
```

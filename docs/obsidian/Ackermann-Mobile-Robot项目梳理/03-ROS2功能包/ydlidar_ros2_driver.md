---
tags:
  - ROS2包
  - 激光雷达
  - YDLidar
---

# ydlidar_ros2_driver

YDLidar X3 Pro 2D 激光雷达驱动包。

## 包信息

| 属性 | 值 |
|---|---|
| 构建类型 | ament_cmake (C++) |
| 路径 | `src/ydlidar_ros2_driver-humble/` |
| 依赖 | YDLidar-SDK |
| 许可证 | 自有许可 (见 LICENSE.txt) |

## 发布话题

| 话题 | 类型 | 频率 | 说明 |
|---|---|---|---|
| `/scan` | LaserScan | 10Hz | 360° 激光扫描数据 |

## YDLidar X3 Pro 参数

| 参数 | 值 |
|---|---|
| 测量范围 | 0.12–8m |
| 扫描频率 | 10Hz |
| 角度分辨率 | 0.2° |
| 扫描角度 | 360° |
| 接口 | USB (CDC) |
| 设备路径 | `/dev/guide_lidar` |

## 用途

- SLAM 建图（slam_toolbox 输入）
- Nav2 导航（AMCL 定位 + costmap 障碍物层）
- 脱困服务器（前方/后方/侧方距离分析）

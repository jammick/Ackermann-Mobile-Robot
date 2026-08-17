---
tags:
  - ROS2包
  - 摄像头
  - Astra
---

# astra_camera

奥比中光 Astra Pro RGB-D 摄像头驱动包。

## 包信息

| 属性 | 值 |
|---|---|
| 构建类型 | ament_cmake (C++) |
| 路径 | `src/astra_camera/` |
| 依赖 | libuvc, libglog, OpenNI2 |

## 目录结构

```
astra_camera/
├── src/                  # 摄像头节点源码
├── launch/               # 摄像头启动文件
├── openni2_redist/       # OpenNI2 运行时库 (arm64/x64/arm)
└── scripts/              # USB 规则和安装脚本
```

## 发布话题

| 话题 | 类型 | 频率 | 说明 |
|---|---|---|---|
| `/camera/color/image_raw` | Image (RGB) | 30Hz | RGB 图像 |
| `/camera/depth/image_raw` | Image (16UC1) | 30Hz | 深度图 (mm) |
| `/camera/color/camera_info` | CameraInfo | 30Hz | RGB 相机参数 |
| `/camera/depth/camera_info` | CameraInfo | 30Hz | 深度相机参数 |

## USB 设备

| 参数 | 值 |
|---|---|
| VID:PID | 0x2bc5:0x0501 |
| 驱动 | UVC (libuvc) + OpenNI2 |

### USB 规则安装

```bash
sudo bash src/astra_camera/scripts/install_udev_rules.sh
```

## 用途

- RGB 图像 → BPU 人体/手部检测输入
- 深度图 → 人体跟随距离估计
- 深度图 → `depthimage_to_laserscan` → `/depth_scan` (补充前方盲区)

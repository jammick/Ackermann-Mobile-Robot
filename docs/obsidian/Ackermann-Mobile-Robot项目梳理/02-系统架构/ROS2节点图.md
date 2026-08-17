---
tags:
  - ROS2
  - 节点图
  - 话题
---

# ROS2 节点图

## 节点总览

| 节点名 | 包 | 类型 | 频率 | 功能 |
|---|---|---|---|---|
| r3plus_driver | r3plus_bringup | Python | 50Hz | 底盘驱动、里程计、IMU、TF |
| ekf_filter_node | robot_localization | C++ | 30Hz | EKF 传感器融合 |
| robot_state_publisher | robot_state_publisher | C++ | — | URDF → TF (joint→link) |
| slam_toolbox | slam_toolbox | C++ | — | SLAM 建图 |
| nav2_amcl | nav2 | C++ | — | AMCL 定位 |
| nav2_controller | nav2 | C++ | 15Hz | 路径跟踪控制器 |
| nav2_planner | nav2 | C++ | 1Hz | 路径规划 |
| wall_escape_server | yahboomcar_ctrl | Python | — | 阿克曼脱困 Action Server |
| person_follower | yahboomcar_ctrl | Python | 20Hz | 人体跟随 |
| gesture_control | yahboomcar_ctrl | Python | — | 手势→速度映射 |
| voice_control | yahboomcar_ctrl | Python | — | 语音交互控制 |
| mic_asr | yahboomcar_ctrl | Python | — | 麦克风 VAD + 云端 ASR |
| tts_player | yahboomcar_ctrl | Python | — | TTS 语音播报 |
| r3plus_manager | r3plus_manager | Python | — | 节点生命周期管理 |
| rosbridge_server | rosbridge_server | C++ | — | WebSocket ↔ ROS2 桥接 |
| astra_camera_node | astra_camera | C++ | 30Hz | RGB + 深度摄像头 |
| ydlidar_ros2_driver | ydlidar_ros2_driver | C++ | 10Hz | 2D 激光雷达 |
| depthimage_to_laserscan | depthimage_to_laserscan | C++ | 30Hz | 深度图→激光扫描 |
| hobot_dosod | tros | C++ | — | BPU 目标检测 |
| mono2d_body_detection | tros | C++ | — | BPU 人体/手部检测 |
| hand_lmk_detection | tros | C++ | — | BPU 手部关键点 |
| hand_gesture_detection | tros | C++ | — | 手势分类 |

## 话题关系图

### 驱动与定位

```
MCU串口 ──→ r3plus_driver ──┬── /vel_raw (Twist)
                            ├── /odom (Odometry) ──→ EKF ──→ /odometry/filtered
                            ├── /imu (Imu) ─────────→ EKF
                            ├── /battery (Float32) ──→ r3plus_manager
                            └── TF: odom→base_footprint (50Hz)

/scan + /odom ──→ AMCL ──→ TF: map→odom
```

### SLAM 建图

```
/scan ──────────────────→ slam_toolbox ──→ /map (OccupancyGrid)
/depth_scan ────────────→ slam_toolbox
/odom ──────────────────→ slam_toolbox
TF: odom→base_footprint → slam_toolbox
```

### Nav2 导航

```
/map ───────────────────→ nav2_map_server
/scan + /depth_scan ────→ costmap (obstacle_layer)
/map + costmap ─────────→ nav2_planner (NavFn/Dubin) ──→ /plan
/plan ──────────────────→ nav2_controller (RPP) ──→ /cmd_vel
/cmd_vel ───────────────→ r3plus_driver
/odom ──────────────────→ nav2_controller
TF: map→odom ───────────→ nav2_amcl
```

### 人体跟随

```
/camera/color/image_raw ──→ hobot_dosod ──→ /perception/detection/dosod
/perception/detection/dosod ──→ person_follower ──┐
/camera/depth/image_raw ──→ person_follower ──────┤
/depth_scan ──────────────→ person_follower ──────┤
                                                   ↓
                                            /cmd_vel (Twist)
/user_control ─────────────→ person_follower (暂停/恢复)
```

### 语音交互

```
USB麦克风 ──→ mic_asr ──→ /asr_text ──→ voice_control ──┬── /cmd_vel (Twist)
                                                        ├── /tts_text ──→ tts_player ──→ 扬声器
                                                        ├── /goal_pose (PoseStamped)
                                                        └── /start_xxx / /stop_xxx (服务调用)

/tts_done ──→ mic_asr (TTS互斥，停止录音)
/tts_text ──→ mic_asr (TTS开始，停止录音)
/user_control ──→ voice_control (暂停运动指令)
```

### 脱困

```
/scan ──→ wall_escape_server ──→ /cmd_vel (Twist)
Nav2 BackUp Action ──→ wall_escape_server
```

## 服务接口

### r3plus_manager 服务

| 服务名 | 类型 | 功能 |
|---|---|---|
| `/start_base` | Trigger | 启动基础驱动 |
| `/stop_base` | Trigger | 停止基础驱动 |
| `/start_slam` | Trigger | 启动 SLAM 建图 |
| `/stop_slam` | Trigger | 停止 SLAM |
| `/start_navigation` | Trigger | 启动导航 |
| `/stop_navigation` | Trigger | 停止导航 |
| `/start_follow` | Trigger | 启动人体跟随 |
| `/stop_follow` | Trigger | 停止跟随 |
| `/start_gesture` | Trigger | 启动手势控制 |
| `/stop_gesture` | Trigger | 停止手势 |
| `/start_voice` | Trigger | 启动语音控制 |
| `/stop_voice` | Trigger | 停止语音 |
| `/r3plus/status` | Trigger | 查询所有节点状态 |

### r3plus_driver 服务

| 服务名 | 类型 | 功能 |
|---|---|---|
| `/reset_odom` | Trigger | 重置里程计到原点 |
| `/set_beep` | SetBool | 蜂鸣器控制 |

### wall_escape_server Action

| Action名 | 类型 | 功能 |
|---|---|---|
| `backup` | nav2_msgs/BackUp | 阿克曼脱困（替代 Nav2 默认 BackUp） |

## TF 树

```
map ──(AMCL)──→ odom ──(driver 50Hz)──→ base_footprint ──(URDF)──→ base_link
                                                                      ├── imu_link
                                                                      ├── laser_frame
                                                                      └── camera_link
                                                                           ├── camera_color_frame
                                                                           └── camera_depth_frame
```

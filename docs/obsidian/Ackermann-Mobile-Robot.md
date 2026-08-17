# R3 PLUS 智能小车项目介绍

> 当前可部署基线与完整源码以 GitHub 仓库为准：<https://github.com/jammick/Ackermann-Mobile-Robot>。
> 本 Obsidian 库补充设计、部署、算法、接口与验收知识；2026-08-17 已按当前运行版本更新。

## 现行文档入口

- [[Ackermann-Mobile-Robot项目梳理/00-版本与发布/项目交付基线|项目交付基线]]
- [[Ackermann-Mobile-Robot项目梳理/02-系统架构/运行模式与运动仲裁|运行模式与运动仲裁]]
- [[Ackermann-Mobile-Robot项目梳理/05-配置详解/导航规划与避障|导航规划与避障]]
- [[Ackermann-Mobile-Robot项目梳理/04-核心节点详解/导览与点位讲解|导览与点位讲解]]
- [[Ackermann-Mobile-Robot项目梳理/04-核心节点详解/语音与音频链路|语音与音频链路]]
- [[Ackermann-Mobile-Robot项目梳理/04-核心节点详解/视觉交互与展牌识别|视觉交互与展牌识别]]
- [[Ackermann-Mobile-Robot项目梳理/07-微信小程序/数据模型与通信约定|数据模型与通信约定]]
- [[Ackermann-Mobile-Robot项目梳理/08-测试与安全/全功能验收清单|全功能验收清单]]

下文保留早期项目说明，部分旧段落与当前基线不一致时，以上“现行文档入口”优先。

## 一、项目概述

R3 PLUS 是一款基于**阿克曼转向构型**的 ROS2 智能移动机器人，运行于**地平线 RDK X5** 嵌入式平台（ARM64, Ubuntu 22.04, ROS2 Humble）。项目涵盖机器人端（ROS2节点）和控制端（微信小程序），通过 rosbridge WebSocket 通信，实现从环境感知到自主导航到多模态交互的完整闭环。

**技术亮点：**
- 阿克曼运动学模型 — 真实汽车级转向几何，轴距143.3mm，轮距139.6mm
- 多传感器融合 — 2D激光雷达 + RGBD深度相机 + IMU + 轮式编码器
- BPU边缘AI推理 — 地平线RDK X5内置BPU加速人体检测/手势识别
- 全栈自主导航 — SLAM建图 + AMCL定位 + Nav2路径规划与跟踪
- 多模态交互 — 语音(ASR+LLM+TTS) / 手势 / 微信小程序遥控
- 智能脱困 — 4策略墙壁脱困算法替代Nav2默认行为

---

## 二、硬件总体系统架构框图

```
┌──────────────────────────────────────────────────────────────────┐
│                   地平线 RDK X5 主控 (ARM64)                      │
│                   Ubuntu 22.04 + ROS2 Humble                     │
│  ┌─────────────────────┐  ┌──────────────────────────────────┐  │
│  │   BPU AI 加速引擎    │  │   4×A55 CPU + 8GB LPDDR4 内存    │  │
│  └─────────────────────┘  └──────────────────────────────────┘  │
│          │ UART 115200bps               │ USB / I2S / Audio     │
└──────────┼──────────────────────────────┼───────────────────────┘
           ▼                              ▼
┌──────────────────────┐    ┌──────────────────────────────────┐
│ STM32F103RCT6 MCU    │    │       USB 外设层                  │
│ (/dev/guide_mcu)     │    │  Astra相机 / USB麦克风 / 3.5mm音响 │
└──────┬───────┬───────┘    └──────────────────────────────────┘
       │       │
  ┌────▼──┐ ┌──▼──────┐    ┌───────────── 外部传感器 ─────────────┐
  │执行器  │ │反馈传感器│    │                                      │
  │        │ │         │    │  YDLidar X3 Pro    Astra Pro RGBD    │
  │驱动电机│ │编码器×4 │    │  (2D激光雷达)      (RGBD深度相机)    │
  │  ×4    │ │IMU 6轴  │    │  /scan             /camera/rgb      │
  │舵机    │ │电池监测 │    │                    /camera/depth    │
  │(转向)  │ │         │    │  USB麦克风         3.5mm迷你音响     │
  │蜂鸣器  │ │         │    │  (16kHz PCM)       (PulseAudio)     │
  └────────┘ └─────────┘    └──────────────────────────────────────┘
```

**通信链路：**
- RDK X5 ↔ MCU：UART串口 115200bps (/dev/guide_mcu)
- RDK X5 ↔ 传感器：USB (Astra/YDLidar/麦克风)
- 小程序 ↔ RDK X5：WiFi (rosbridge WebSocket :9090 + UDP发现 :9091)

### 核心硬件组件

| 组件 | 型号 | 关键参数 |
|------|------|---------|
| 主控板 | 地平线 RDK X5 | ARM64 + BPU AI加速, 8GB LPDDR4, 32GB eMMC |
| MCU | STM32F103RCT6 | 电机PWM驱动 + 舵机控制 + 编码器 + IMU + 电池 |
| 底盘 | R3 PLUS阿克曼 | 轴距143.3mm, 轮距139.6mm, 最大1.56m/s, 转角±30° |
| 激光雷达 | YDLidar X3 Pro | 2D, 0.12~12m, 5~10Hz, 角度分辨率0.36°~0.54° |
| 深度相机 | Orbbec Astra Pro | RGB 640×480 + Depth, OpenNI2驱动, 深度0.6~8m |
| 麦克风 | Newmine USB | 16kHz PCM采集, ALSA驱动 |
| 音响 | 3.5mm迷你音响 | PulseAudio/aplay输出 |

---

## 三、软件系统架构（三层架构）

### 3.1 架构总览

```
┌─────────────────────────────────────────────────────────────────────┐
│                           感知层 (Perception)                        │
│                                                                      │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ │
│  │ YDLidar  │ │ Astra    │ │ Astra    │ │   IMU    │ │  编码器   │ │
│  │  /scan   │ │ RGB      │ │  Depth   │ │  /imu    │ │ /vel_raw │ │
│  └────┬─────┘ └────┬─────┘ └────┬─────┘ └────┬─────┘ └────┬─────┘ │
│       │            │            │             │             │        │
│       │      ┌─────┴─────┐     │             │             │        │
│       │      │BPU推理管线│     │             │             │        │
│       │      │hobot_codec│     │             │             │        │
│       │      │mono2d_det │     │             │             │        │
│       │      │hand_lmk   │     │             │             │        │
│       │      │gesture_det│     │             │             │        │
│       │      │dosod检测  │     │             │             │        │
│       │      └─────┬─────┘     │             │             │        │
└───────┼────────────┼───────────┼─────────────┼─────────────┼────────┘
        │            │           │             │             │
        ▼            ▼           ▼             ▼             ▼
┌─────────────────────────────────────────────────────────────────────┐
│                        决策处理层 (Decision)                         │
│                                                                      │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ │
│  │   SLAM   │ │   AMCL   │ │   Nav2   │ │ 人体跟随 │ │ 语音理解 │ │
│  │  建图    │ │   定位   │ │ 导航规划 │ │PI+P控制  │ │ASR+LLM  │ │
│  └──────────┘ └──────────┘ └──────────┘ └──────────┘ └──────────┘ │
│                           ┌──────────┐                              │
│                           │ 手势识别 │                              │
│                           │BPU推理   │                              │
│                           └──────────┘                              │
└──────────────────────────────────┬──────────────────────────────────┘
                                   │
                                   ▼
┌─────────────────────────────────────────────────────────────────────┐
│                          执行层 (Execution)                          │
│                                                                      │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ │
│  │ 阿克曼   │ │ 电机PWM  │ │  舵机    │ │ TTS语音  │ │  蜂鸣器  │ │
│  │ 驱动     │ │ 速度控制 │ │ 转向控制 │ │  播报    │ │   提示   │ │
│  │ /cmd_vel │ │          │ │          │ │          │ │          │ │
│  └──────────┘ └──────────┘ └──────────┘ └──────────┘ └──────────┘ │
└─────────────────────────────────────────────────────────────────────┘
```

### 3.2 感知层详解

**2D 激光雷达感知**
- 传感器：YDLidar X3 Pro
- 数据：/scan (LaserScan) — 360°距离扫描
- 用途：SLAM建图 / AMCL定位 / 墙壁脱困避障
- 参数：0.12~12m测距 / 5~10Hz / 0.36°分辨率

**RGBD 深度视觉感知**
- 传感器：Orbbec Astra Pro (RGBD)
- RGB数据：/camera/rgb/image_raw — 640×480
- 深度数据：/camera/depth/image_raw — 距离矩阵
- 用途：人体检测 / 手势识别 / 跟随距离计算
- 驱动：astra_camera (OpenNI2 C++节点)

**BPU 边缘AI推理管线**
1. Astra RGB → hobot_codec (JPEG→NV12格式转换)
2. → mono2d_body_detection (人体+手部检测, BPU加速)
3. → hand_lmk_detection (21关键点提取, BPU加速)
4. → hand_gesture_detection (手势分类, BPU加速)
5. → dosod目标检测 (人体检测+跟踪, BPU加速)

BPU加速优势：地平线RDK X5内置BPU共计算力，人体检测+手势识别实时推理，CPU占用极低，留足导航算力，TROS共享内存通信(SHM+FastDDS)。

**惯性/里程计感知**
- IMU：6轴姿态+角速度+线加速度 → /imu
- 编码器：4轮速度 → /vel_raw (Twist)
- 融合输出：/odom (编码器Vx + IMU航向) → 50Hz

### 3.3 决策处理层详解

**导航决策链**

| 模块 | 算法/方法 | 输出 |
|------|----------|------|
| SLAM建图 | slam_toolbox + Ceres Solver + 回环检测 | /map (OccupancyGrid 0.05m) |
| AMCL定位 | 自适应蒙特卡洛 8000粒子 + likelihood_field | map→odom TF |
| Nav2路径规划 | SmacPlannerHybrid (Dubin模型) | 可执行路径 |
| 路径跟踪 | RegulatedPurePursuit (纯追踪) | /cmd_vel |
| 智能脱困 | WallEscape (4策略) | 恢复导航 |

**交互决策链**

| 模块 | 算法/方法 | 输出 |
|------|----------|------|
| 语音理解 | 离线命令词+模糊匹配 / 在线LLM(豆包) | /cmd_vel + /tts_text |
| 人体跟随 | 位置最近邻锁定 + PI距离控制 + P角度控制 | /cmd_vel |
| 手势控制 | BPU推理管线(检测→关键点→手势分类) | /cmd_vel |

### 3.4 执行层详解

**阿克曼底盘驱动 (ackermann_driver.py)**
- 串口通信：RDK X5 ↔ MCU (UART 115200bps, /dev/guide_mcu)
- 速度指令：/cmd_vel (Twist) → vx(m/s) + omega(rad/s)
- MCU协议：set_car_motion(vx_mm, steer_deg, omega_mrad)
- 运动模式：vx>0时MCU自动计算转向角 / vx=0时直接指定+最小前进速度
- 50Hz高频发布：/odom + /imu + /battery + TF(odom→base_footprint)

**电机与舵机控制 (MCU固件 app_ackerman.c)**
- 4轮独立PWM驱动 + 阿克曼差速补偿
- 舵机角度控制：中位130° / 范围±30°
- 编码器反馈：4轮速度 → 里程计Vx
- IMU数据：6轴姿态 → 航向角融合

**EKF传感器融合 (robot_localization)**
- 输入：/odom(仅Vx) + /imu(yaw+vyaw) → 输出：/odometry/filtered
- 避免IMU三重计数：不融合/odom的角速度，仅融合IMU的yaw和vyaw

**语音输出 (tts_player_node.py)**
- 豆包TTS V3双向流式WebSocket → 7种音色
- 离线回退：espeak-ng → PulseAudio/aplay硬件输出
- 回声防护：TTS播放时暂停ASR录音，防止回声

---

## 四、核心算法

### 4.1 阿克曼运动学模型

**运动学原理**
- 阿克曼转向几何：转弯时内外轮转角不同，消除侧滑
- 核心公式：δ = atan(ω · L / vx)
  - δ = 转向角, ω = 角速度, L = 轴距(143.3mm), vx = 线速度
- 转弯半径：R = L / tan(δ)
- 差速补偿：v_inner = vx·(R-W/2)/R, v_outer = vx·(R+W/2)/R

**双模式控制策略**
- 前进模式(vx>0)：发送(vx, 0, ω) → MCU自动计算转向角
- 原地转向(vx=0)：设最小vx + 直接指定转向角δ，避免MCU失速

**参数约束**
- 最大速度：1.56 m/s (1560 mm/s)
- 最大转向角：±30° (AKM_ANGLE_LIMIT)
- 舵机中位：130° (AKM_ANGLE_INIT)
- 角速度死区：0.05 rad/s (低于此值视为直线)

### 4.2 EKF 传感器融合

**问题：IMU三重计数**
- /odom 的 angular.z 已包含 IMU 陀螺仪数据
- 若 EKF 同时融合 /odom 的 vyaw 和 /imu 的 yaw+vyaw → 三重计数

**解决方案**
- /odom 仅融合 Vx（编码器），不融合角速度
- /imu 直接融合 yaw 方向和 vyaw 角速度
- EKF 输出：/odometry/filtered → Nav2 闭环控制

**TF 发布策略**
- Driver 直接发布 odom→base_footprint (50Hz, 实时无延迟)
- EKF 不发布 TF (publish_tf: false)
- AMCL 发布 map→odom (激光校正漂移)
- 原因：EKF 的 TF 仅 25.5Hz，导致 AMCL 粒子预测滞后

**EKF 参数**
- 频率：30Hz / 2D 模式 / sensor_timeout: 0.1s
- 里程计：仅融合 vx / IMU：融合 yaw + vyaw

### 4.3 SLAM 建图与 AMCL 定位

**SLAM 建图 (slam_toolbox)**
- 求解器：Ceres Solver (SPARSE_NORMAL_CHOLESKY + LEVENBERG_MARQUARDT)
- 分辨率：0.05m
- 最大激光范围：3.0m
- 回环检测：启用 (loop_search_maximum_distance: 3.0m)
- minimum_travel_distance: 0.3m
- 输出：/map (OccupancyGrid) + map→odom TF

**AMCL 定位（阿克曼专用调参）**

| 参数 | 值 | 说明 |
|------|-----|------|
| alpha4 | 0.5 | 转向→位置误差，高值=更信任激光>里程计 |
| alpha3 | 0.8 | 直线里程计误差 |
| max_particles | 8000 | 更多粒子纠正漂移 |
| update_min_d | 0.02m | 低速时也更新（接近目标关键） |
| laser_likelihood_max_dist | 3.0m | 更远特征用于定位 |
| 激光模型 | likelihood_field | 适合室内环境 |
| 运动模型 | DifferentialMotionModel | 阿克曼车使用差速模型近似 |

### 4.4 Nav2 导航与路径规划

**路径规划 — SmacPlannerHybrid**
- 运动模型：Dubin曲线（无倒车，适合阿克曼）
- 状态空间：x, y, heading → 考虑车辆最小转弯半径
- 生成平滑可执行的路径，非简单A*折线

**路径跟踪 — RegulatedPurePursuit**
- 纯追踪算法：沿路径前视点跟踪
- 无 rotate_to_heading（阿克曼不能原地旋转）
- 速度调节：根据曲率和障碍物距离自动调节

**行为树 — 自定义 Ackermann 版本**
- navigate_to_pose_w_replanning_and_recovery_ackermann.xml
- WallEscape 替代默认 BackUp 行为
- 恢复链：WallEscape → ClearCostmap → Wait

**速度平滑器**
- OPEN_LOOP 模式（CLOSED_LOOP 需要高质量 /odometry/filtered）
- 加速度限制：确保阿克曼底盘平滑执行

### 4.5 人体跟随算法

**状态机**

```
IDLE ──[收到person检测]──→ TRACKING
TRACKING ──[丢失>2s]──→ LOST
TRACKING ──[前方障碍<0.3m]──→ OBSTACLE_STOP
LOST ──[重新检测]──→ TRACKING
OBSTACLE_STOP ──[障碍清除]──→ TRACKING
```

**目标锁定 — 位置最近邻匹配**
- 问题：dosod 的 track_id 不稳定，可能每帧重新分配
- 方案：每帧选离上一帧目标位置最近的人
- 偏移阈值：0.3m，超过则重新选最近的人

**PI 距离控制**
- 目标距离：0.8m
- kp=0.6, ki=0.05 — 消除稳态误差
- 最小跟踪距离 0.4m（停车）/ 最大 4.0m（放弃）

**P 角度控制 + 平滑**
- kp=1.2 + 中心死区 0.05（人在正中不转向）
- 角速度变化率限制 0.3 rad/s² — 防止猛转

**安全机制**
- 前方障碍 < 0.3m 停车 / < 0.6m 减速
- 用户遥控优先：/user_control "active" → 暂停跟随

### 4.6 墙壁脱困算法 (WallEscape)

替代 Nav2 默认 BackUp 行为，4种策略智能选择：

| 策略 | 触发条件 | 执行动作 |
|------|---------|---------|
| REVERSE_ARC | 前方有墙 + 后方安全 | 倒车+转向驶离 |
| THREE_POINT | 前方和侧方都受阻 | 三段式掉头（倒→前→倒） |
| STRAIGHT_REV | 正前方死路 + 后方宽敞 | 直线倒退到安全距离 |
| WIGGLE | 所有方向都很紧 | 原地摆动寻找出路 |

**v3 改进**
- front_danger 从 0.35 降到 0.25m（0.35m 太保守）
- rear_safe 从 0.3 降到 0.15m（倒车时后方 0.3m 就停太早）
- 新增 WIGGLE 策略：所有方向紧时左右摆动重新扫描
- max_total_time 从 15s 增到 25s
- 脱困完成后额外倒退确保安全距离

---

## 五、功能详解

### 5.1 语音交互系统

**ASR 语音识别 (mic_asr_node.py)**
- 火山引擎云端 ASR (WebSocket 实时流式)
- arecord 采集 16kHz PCM
- 能量 VAD 检测语音起止
- 整句发送云端识别 → /asr_text
- 回声防护：TTS 播放时停止录音，播放结束延迟恢复

**NLU 语义理解 (voice_control_node_full.py)** — 三层架构
1. **离线命令词 + 模糊匹配** — 快速响应（<200ms）
2. **唤醒词模式** — "你好小车"激活
3. **在线 LLM（豆包）** — 智能对话 + 运动指令解析，4种人格可选（friendly/professional/cute/calm）

**语音导航**
- "去充电桩" → 航点导航
- "回家" → 起点导航
- 支持自定义航点名称

**TTS 语音合成 (tts_player_node.py)**
- 豆包 TTS V3 双向流式 WebSocket → 7种音色
- 语速/音量可调，运行时配置推送
- 离线回退：espeak-ng → PulseAudio/aplay 硬件输出
- 用户优先级：/user_control "active" → 暂停语音运动指令

### 5.2 手势控制系统

**BPU 推理管线**
1. Astra RGB (640×480) → hobot_codec (JPEG→NV12)
2. → mono2d_body_detection (人体+手部检测, BPU加速)
3. → hand_lmk_detection (手部21关键点, BPU加速)
4. → hand_gesture_detection (手势分类)
5. → gesture_control_node (手势→cmd_vel映射)

**支持手势**
- Okay — 唤醒/激活控制
- Awesome/666 — 前进
- Victory/Yeah — 后退
- ThumbRight — 右转
- ThumbLeft — 左转
- Palm — 停车/重置

**TROS 共享内存通信**：SHM + FastDDS 低延迟，BPU 推理 CPU 占用极低

### 5.3 微信小程序控制系统

**首页 (Home)**
- UDP 局域网自动扫描 + 手动 IP 输入 + 上次设备快速重连
- 电池/速度/航向状态显示
- 蜂鸣器控制 + 紧急停车
- 连接成功后自动启动 base 节点

**遥控 (Control)**
- 虚拟摇杆 + 方向键双模式控制
- 三档速度切换
- 阿克曼运动学映射 (ackermann.js)
- 紧急停车按钮
- 用户控制优先级通知 (/user_control)
- 手动控制时自动取消导航目标

**地图 (Map)**
- SLAM 建图模式 / Nav2 导航模式切换
- Marching Squares 矢量化地图渲染 + Laplacian/Chaikin 曲线平滑
- 长按设目标点/航点
- AMCL 定位 + 导航路径显示 + 导航超时检测
- 航点管理（添加/删除/设起点/导航到点位）

**功能 (Feature)**
- 人体跟随/手势控制/视觉识别 启停
- 语音对话记录显示
- LLM 人格/语言/唤醒词配置
- TTS 音色/语速/音量配置
- 固定对话配置
- API Key 管理

### 5.4 功能模式管理

| 模式 | 包含节点 | 互斥关系 |
|------|---------|---------|
| base | 驱动 + EKF + robot_state_publisher | 基础模式，其他依赖 |
| slam | base + slam_toolbox + ydlidar | 与 navigation 互斥 |
| navigation | base + Nav2 全栈 + WallEscape | 与 slam 互斥 |
| follow | base + person_follower + Astra + BPU | 与 gesture 互斥 |
| gesture | base + 手势管线 + Astra + BPU | 与 follow 互斥 |
| voice | base + mic_asr + voice_ctrl + tts | 与 follow/gesture 互斥 |
| vision | base + 视觉识别 | 独立运行 |

**r3plus_manager 核心能力：**
- 启动新模式时自动停止冲突模式
- 残留进程 gentle 清理（SIGTERM → SIGKILL）
- UDP 设备发现（9091端口主动广播 + 被动探测回复）
- 电池监控
- systemd 守护进程开机自启
- voice 停止后自动重启 follow/gesture 为含驱动版本（解决串口冲突）

---

## 六、通信架构

### 6.1 ROS2 核心话题

| 话题 | 类型 | 发布者 | 订阅者 | 说明 |
|------|------|--------|--------|------|
| /cmd_vel | Twist | 多个节点 | ackermann_driver | 速度指令 |
| /odom | Odometry | ackermann_driver | EKF/AMCL/小程序 | 里程计 |
| /imu | Imu | ackermann_driver | EKF/小程序 | IMU数据 |
| /battery | Float32 | ackermann_driver | manager/小程序 | 电池电压 |
| /scan | LaserScan | ydlidar_driver | SLAM/AMCL/WallEscape | 激光扫描 |
| /map | OccupancyGrid | slam_toolbox | 小程序/Nav2 | 栅格地图 |
| /asr_text | String | mic_asr_node | voice_control | 语音识别结果 |
| /tts_text | String | voice_control | tts_player | TTS文本 |
| /tts_done | String | tts_player | mic_asr/voice_control | TTS播放完成 |
| /user_control | String | 小程序 | voice_control/follow | 用户控制信号 |
| /goal_pose | PoseStamped | 小程序/voice | Nav2 | 导航目标点 |
| /feature_status | String | 各功能节点 | 小程序 | 功能状态 |

### 6.2 ROS2 核心服务

| 服务 | 类型 | 提供者 | 说明 |
|------|------|--------|------|
| /start_{mode} | Trigger | r3plus_manager | 启动功能模式 |
| /stop_{mode} | Trigger | r3plus_manager | 停止功能模式 |
| /r3plus/launch | Launch | r3plus_manager | 通用启动服务 |
| /r3plus/terminate | Launch | r3plus_manager | 通用终止服务 |
| /r3plus/status | Launch | r3plus_manager | 查询状态 |
| /reset_odom | Trigger | ackermann_driver | 重置里程计 |
| /set_beep | SetBool | ackermann_driver | 蜂鸣器控制 |

### 6.3 TF 树

```
map ──AMCL(激光校正)──→ odom ──Driver(50Hz实时)──→ base_footprint ──URDF(静态)──→ base_link ──→ [各轮/传感器link]
```

- map→odom：AMCL 发布（激光校正漂移）
- odom→base_footprint：Driver 发布（50Hz 实时无延迟）
- base_link→sensors：robot_state_publisher 发布（URDF 静态 TF）

---

## 七、技术栈总览

| 类别 | 技术 |
|------|------|
| 嵌入式平台 | 地平线 RDK X5 (ARM64), Ubuntu 22.04 LTS, ROS2 Humble Hawksbill |
| BPU 通信 | TROS (BPU共享内存), FastDDS + SHM 低延迟通信 |
| 导航与定位 | Nav2 (SmacPlannerHybrid + RegulatedPurePursuit), slam_toolbox (Ceres Solver), AMCL (likelihood_field), robot_localization (EKF), WallEscape (自定义) |
| AI 与感知 | BPU 边缘推理 (人体/手势), hobot_codec + mono2d_body_detection, hand_lmk_detection + hand_gesture_detection, dosod 目标检测, YDLidar + Astra RGBD |
| 语音交互 | 火山引擎 ASR (WebSocket), 豆包 LLM (在线对话), 豆包 TTS V3 (流式), espeak-ng (离线回退) |
| 控制端 | 微信小程序 (rosbridge.js + ackermann.js + mapRenderer.js + discovery.js) |
| 机器人模型 | URDF (r3plus.urdf), robot_state_publisher, TF2 |
| 开发语言 | Python (ROS2节点/算法), C++ (相机/雷达驱动), JavaScript (微信小程序), Shell (部署脚本) |

**部署架构：**
- 本地开发机 (Windows) → SSH/SCP 部署 → RDK X5 (ros_car 工作空间)
- systemd 守护进程：r3plus-manager.service + rosbridge.service
- 一键部署脚本：deploy_r3plus.sh

---

## 八、ROS2 包结构

| 包名 | 功能 | 关键文件 |
|------|------|---------|
| r3plus_bringup | 底盘驱动 + EKF + URDF | ackermann_driver.py, ekf.yaml, r3plus.yaml, bringup.launch.py |
| r3plus_manager | 节点管理器 | r3plus_manager_node.py |
| r3plus_interfaces | 自定义服务接口 | Launch.srv |
| yahboomcar_ctrl | 功能节点集合 | person_follower_node.py, wall_escape_server.py, voice_control_node.py, mic_asr_node.py, tts_player_node.py |
| yahboomcar_description | 机器人 URDF 模型 | r3plus.urdf |
| ydlidar_ros2_driver | 激光雷达驱动 | ydlidar_ros2_driver_node.cpp |
| astra_camera | RGBD 深度相机驱动 | ob_camera_node.cpp (C++ OpenNI2) |

---

## 九、总结与展望

**项目总结**
- 基于阿克曼转向的完整 ROS2 智能小车系统
- 感知-决策-执行三层架构，7种功能模式
- 所有算法针对阿克曼构型深度优化
- 多模态交互：语音/手势/小程序遥控
- 从嵌入式端到端部署，BPU 边缘 AI 加速

**未来展望**
- 3D SLAM（加入深度相机点云建图）
- Reeds-Shepp 路径规划（支持倒车）
- 多车协同（ROS2 DDS 原生多机通信）
- 端侧大模型（RDK X5 本地 LLM 推理）
- 自主充电桩对接
- 视觉 SLAM + 语义地图

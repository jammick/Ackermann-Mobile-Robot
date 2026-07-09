# 阿克曼移动机器人

基于 **R3 PLUS** 阿克曼转向智能移动机器人的完整 ROS2 Humble 机器人系统，配套 **微信小程序** 实现远程控制、SLAM 建图、自主导航、人体跟随、手势控制和语音交互。

本项目基于 **Yahboom R3 PLUS** 底盘和 **地平线 RDK X5** 计算板，提供从底层阿克曼运动学和传感器融合到高层 AI 感知和自然语言交互的全栈自动驾驶解决方案。

---

## 目录

- [功能特性](#功能特性)
- [系统架构](#系统架构)
- [硬件需求](#硬件需求)
- [软件依赖](#软件依赖)
- [项目结构](#项目结构)
- [构建 ROS2 工作空间](#构建-ros2-工作空间)
- [使用方法](#使用方法)
- [微信小程序](#微信小程序)
- [部署](#部署)
- [核心设计决策](#核心设计决策)
- [许可证](#许可证)

---

## 功能特性

| 功能 | 说明 |
|---|---|
| **阿克曼驱动** | 完整的阿克曼运动学，包含转向角转换、舵机控制和安全超时 |
| **SLAM 建图** | SLAM Toolbox（在线同步模式，Ceres 求解器）+ YDLidar X3 Pro + 深度增强激光扫描 |
| **Nav2 导航** | AMCL 定位 + SmacPlannerHybrid（Dubin 路径）+ RegulatedPurePursuit 控制器，针对阿克曼约束调优 |
| **脱困策略** | 自定义 Nav2 BackUp 动作服务器，3 种策略：倒车前进、三点转向、摆动前进 — 专为无法原地旋转的机器人设计 |
| **人体跟随** | BPU 加速人体检测（dosod）+ 深度测距 + PI 控制器 + 避障 |
| **手势控制** | BPU 流水线：mono2d 人体/手部检测 → 手部关键点（21 点）→ 手势分类 → 速度指令 |
| **语音交互** | 30+ 离线中文指令词（模糊匹配）+ 火山引擎豆包大模型智能对话 |
| **语音识别** | USB 麦克风 + 能量 VAD + 火山引擎云端 ASR（WebSocket 流式） |
| **语音合成** | 豆包 TTS V3 双向流式 WebSocket（7 种音色预设）+ espeak-ng 离线回退 |
| **EKF 传感器融合** | robot_localization 融合编码器速度 + IMU 偏航/角速度/加速度 |
| **节点管理器** | 通过 ROS2 服务远程启停所有模式 + UDP 设备发现 + 电池监控 |
| **微信小程序** | 远程驾驶（摇杆/方向键）、SLAM 建图、Nav2 导航（地图画布）、语音聊天、功能开关 |

---

## 系统架构

```
┌─────────────────────────────┐         ┌──────────────────────────────────────────┐
│        微信小程序             │         │          R3 PLUS 机器人 (RDK X5)          │
│                             │  UDP    │                                          │
│  ┌───────┐  ┌───────────┐  │ 设备发现 │  ┌─────────────────────────────────────┐ │
│  │ 首页  │  │   控制    │  │◄───────►│  │        r3plus_manager               │ │
│  │(扫描) │  │ (摇杆)    │  │ :9091   │  │  (节点生命周期 + UDP 广播)           │ │
│  └───────┘  └───────────┘  │         │  └─────────────────────────────────────┘ │
│                             │         │                    │                      │
│  ┌───────┐  ┌───────────┐  │ WebSocket│                │ ROS2 服务              │
│  │ 地图  │  │   功能    │  │◄───────►│  ┌─────────────┴──────────────────┐    │
│  │(SLAM/ │  │(语音/     │  │ :9090   │  │        rosbridge_server        │    │
│  │ 导航) │  │ 跟随/     │  │         │  │   (WebSocket ↔ ROS2 桥接)      │    │
│  │       │  │ 手势)     │  │         │  └─────────────┬──────────────────┘    │
│  └───────┘  └───────────┘  │         │                │ ROS2 话题/服务          │
│                             │         │    ┌───────────┴───────────┐            │
│  ┌─────────────────────┐   │         │    │    ROS2 节点图         │            │
│  │  rosbridge.js       │   │         │    │                       │            │
│  │  ackermann.js       │   │         │    │  r3plus_driver        │            │
│  │  discovery.js       │   │         │    │  ekf_node             │            │
│  │  mapRenderer.js     │   │         │    │  slam_toolbox / nav2  │            │
│  │  storage.js         │   │         │    │  person_follower      │            │
│  └─────────────────────┘   │         │    │  voice_control        │            │
│                             │         │    │  mic_asr + tts_player │            │
└─────────────────────────────┘         │    │  wall_escape_server   │            │
                                        │    │  gesture_control      │            │
                                        │    └───────────────────────┘            │
                                        │            │                             │
                                        │    ┌───────┴────────┐                   │
                                        │    │    硬件          │                   │
                                        │    │ MCU (串口)       │                   │
                                        │    │ YDLidar X3 Pro  │                   │
                                        │    │ Astra Pro 摄像头 │                   │
                                        │    │ USB 麦克风       │                   │
                                        │    │ ES8326 DAC 音频  │                   │
                                        │    └────────────────┘                   │
                                        └──────────────────────────────────────────┘
```

---

## 硬件需求

| 组件 | 设备路径 | 用途 |
|---|---|---|
| R3 PLUS MCU（串口） | `/dev/guide_mcu` | 底盘电机控制、编码器、IMU、电池 |
| YDLidar X3 Pro | `/dev/guide_lidar` | 2D 激光雷达，用于 SLAM 和 Nav2（360°，0.12–8m） |
| 奥比中光 Astra Pro（UVC） | USB (0x2bc5:0x0501) | RGB + 深度摄像头，用于人体/手势检测 |
| Newmine USB 麦克风 | `plughw:CARD=Newmine` | 语音输入（ASR） |
| ES8326 音频 DAC | `plughw:2,0` | 扬声器输出（3.5mm 接口） |
| 地平线 RDK X5 | — | 主计算板（aarch64，A55 核心，BPU AI 推理） |

---

## 软件依赖

### 系统级

- **Rosmaster_Lib** — MCU 串口通信 Python 库
- **YDLidar-SDK** — YDLidar C 语言库
- **libuvc**、**libglog**、**OpenNI2** — 奥比中光 Astra 摄像头驱动
- **espeak-ng** — 离线 TTS 回退
- **arecord** / **aplay** — ALSA 音频录制和播放
- **websockets** — Python WebSocket 客户端（ASR/TTS）
- **opencv-python** / **cv_bridge** — 图像处理

### TROS（地平线 RDK X5 平台包）

- **hobot_dosod** — BPU 目标检测（dosod_mlp3x_l 模型）
- **hobot_codec** — 图像编解码（JPEG ↔ NV12 共享内存）
- **hobot_shm** — 零拷贝共享内存传输
- **mono2d_body_detection** — BPU 人体/手部检测
- **hand_lmk_detection** — BPU 手部关键点检测（21 点）
- **hand_gesture_detection** — 手势分类
- **gesture_control** — 手势到速度映射
- FastDDS 共享内存 XML 配置（`shm_fastdds.xml`）

### ROS2 包（Humble）

- `robot_localization` — EKF 传感器融合
- `nav2_bringup`、`nav2_msgs`、`nav2_common` — Nav2 导航栈
- `slam_toolbox` — SLAM 建图
- `depthimage_to_laserscan` — 深度图转激光扫描
- `rosbridge_server` — WebSocket 桥接（小程序通信）
- `image_transport`、`camera_info_manager` — 图像处理

### 云端 API

- **火山引擎 ASR** — 云端语音识别（WebSocket）
- **火山引擎豆包大模型** — 智能对话（ark API）
- **豆包 TTS V3** — 语音合成（双向 WebSocket 流式）

---

## 项目结构

```
ackermann-mobile-robot/
├── src/                              # ROS2 工作空间源码
│   ├── astra_camera/                 # 奥比中光 Astra 摄像头驱动 (C++, ament_cmake)
│   │   ├── src/                      #   摄像头节点源码
│   │   ├── launch/                   #   摄像头启动文件
│   │   ├── openni2_redist/           #   OpenNI2 运行时库 (arm64/x64/arm)
│   │   └── scripts/                  #   USB 规则和安装脚本
│   ├── astra_camera_msgs/            # 摄像头消息/服务定义
│   ├── r3plus_bringup/               # 核心底盘驱动 + EKF (ament_python)
│   │   ├── r3plus_bringup/
│   │   │   └── ackermann_driver.py   #   主驱动节点（串口 MCU、里程计、IMU、TF）
│   │   ├── config/
│   │   │   ├── r3plus.yaml           #   驱动参数
│   │   │   └── ekf.yaml              #   EKF 传感器融合配置
│   │   └── launch/
│   │       └── bringup.launch.py     #   基础驱动 + robot_state_publisher + EKF
│   ├── r3plus_interfaces/            # 自定义 ROS2 服务定义
│   │   └── srv/Launch.srv            #   Launch/Terminate 服务接口
│   ├── r3plus_manager/               # 节点生命周期管理器 (ament_python)
│   │   └── r3plus_manager/
│   │       └── r3plus_manager_node.py #  模式管理 + UDP 发现 + 电池监控
│   ├── yahboomcar_ctrl/              # 主功能包 (ament_python)
│   │   ├── yahboomcar_ctrl/
│   │   │   ├── person_follower_node.py  # 人体跟随（BPU 检测）
│   │   │   ├── voice_control_node.py    # 语音交互（离线 + LLM）
│   │   │   ├── mic_asr_node.py          # 麦克风 ASR + VAD
│   │   │   ├── tts_player_node.py       # TTS（豆包 V3 + espeak-ng 回退）
│   │   │   ├── wall_escape_server.py    # 阿克曼脱困（3 种策略）
│   │   │   ├── keyboard_teleop.py       # 键盘遥控
│   │   │   └── image_to_compressed_node.py  # Image → CompressedImage 桥接
│   │   ├── launch/                   #   所有模式启动文件
│   │   ├── config/
│   │   │   ├── nav2_params.yaml      #   Nav2 配置（阿克曼调优）
│   │   │   ├── person_follow_params.yaml
│   │   │   └── slam_toolbox_params.yaml
│   │   └── behavior_trees/           #   自定义 Nav2 行为树（阿克曼）
│   ├── yahboomcar_description/       # 机器人 URDF 模型
│   │   └── urdf/r3plus.urdf
│   ├── ydlidar_ros2_driver-humble/   # YDLidar X3 Pro 驱动 (C++, ament_cmake)
│   └── voice/                        # TTS WebSocket 协议辅助
│
├── weixin/                           # 微信小程序 + 部署脚本
│   ├── miniprogram_core/             # 小程序源码
│   │   ├── pages/
│   │   │   ├── home/                 #   设备发现和连接
│   │   │   ├── control/              #   远程驾驶（摇杆 / 方向键）
│   │   │   ├── map/                  #   SLAM 建图 + Nav2 导航
│   │   │   └── feature/              #   语音聊天 + 功能开关 + 设置
│   │   ├── components/
│   │   │   └── joystick/             #   虚拟摇杆组件
│   │   ├── custom-tab-bar/           #   自定义底部标签栏
│   │   └── utils/
│   │       ├── rosbridge.js          #   ROS2 WebSocket 通信管理器
│   │       ├── ackermann.js          #   阿克曼转向运动学
│   │       ├── discovery.js          #   UDP 局域网设备发现
│   │       ├── mapRenderer.js        #   Canvas 栅格地图渲染引擎
│   │       └── storage.js            #   本地存储封装
│   ├── ant/                          # 微信开发者工具项目包装
│   │   ├── project.config.json       #   AppID: wxae298d6577d851b4
│   │   └── miniprogram/              #   miniprogram_core 的符号链接/副本
│   ├── ros_car_core/                 # 独立 ROS2 节点 + 配置（用于部署）
│   ├── r3plus_interfaces/            # ROS2 接口包（部署副本）
│   ├── r3plus_manager/               # ROS2 管理器包（部署副本）
│   ├── deploy/                       # 关键 Python 文件的独立部署副本
│   ├── deploy.ps1                    # Windows PowerShell 部署脚本（SSH/SFTP）
│   ├── deploy_r3plus.sh              # Linux Shell 部署脚本（机器人上 colcon 构建）
│   ├── r3plus-manager.service        # r3plus_manager 的 systemd 服务单元
│   └── rosbridge.service             # rosbridge_server 的 systemd 服务单元
│
├── .gitignore
├── LICENSE
├── README.md
└── README_cn.md
```

---

## 构建 ROS2 工作空间

### 前置条件

1. 在 RDK X5 上安装 ROS2 Humble（Ubuntu 22.04 aarch64）
2. 安装地平线 TROS 包
3. 安装外部依赖：

```bash
# Python 依赖
pip3 install Rosmaster_Lib websockets opencv-python numpy

# 系统依赖
sudo apt install espeak-ng ros-humble-robot-localization \
  ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-depthimage-to-laserscan ros-humble-rosbridge-server

# YDLidar SDK
git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK && mkdir build && cd build && cmake .. && make && sudo make install
```

### 构建

```bash
cd ~/ros_car
colcon build --symlink-install
source install/setup.bash
```

---

## 使用方法

### 启动模式

| 模式 | 命令 |
|---|---|
| 仅基础驱动 | `ros2 launch r3plus_bringup bringup.launch.py` |
| SLAM 建图 | `ros2 launch yahboomcar_ctrl all_sensors.launch.py use_slam:=true` |
| 导航 | `ros2 launch yahboomcar_ctrl all_sensors.launch.py use_nav2:=true map:=/path/to/map.yaml` |
| 人体跟随 | `ros2 launch yahboomcar_ctrl person_follow.launch.py` |
| 手势控制 | `ros2 launch yahboomcar_ctrl gesture_control.launch.py` |
| 语音控制 | `ros2 launch yahboomcar_ctrl voice_control.launch.py` |
| 键盘遥控 | `ros2 launch yahboomcar_ctrl teleop.launch.py` |
| 节点管理器 | `ros2 run r3plus_manager r3plus_manager` |

### 通过节点管理器服务

节点管理器提供 ROS2 服务用于远程模式控制（小程序使用）：

```bash
# 启动模式
ros2 service call /start_slam std_srvs/srv/Trigger
ros2 service call /start_navigation std_srvs/srv/Trigger
ros2 service call /start_follow std_srvs/srv/Trigger
ros2 service call /start_gesture std_srvs/srv/Trigger
ros2 service call /start_voice std_srvs/srv/Trigger

# 停止模式
ros2 service call /stop_navigation std_srvs/srv/Trigger
ros2 service call /stop_follow std_srvs/srv/Trigger
```

管理器自动处理模式冲突 — 例如，启动导航会自动停止 SLAM，启动手势控制会自动停止人体跟随。

### 语音指令（离线）

语音控制节点识别 30+ 中文指令词，支持模糊匹配：

| 类别 | 指令 |
|---|---|
| 运动 | 前进, 后退, 左转, 右转, 停车/停止 |
| 速度 | 加速, 减速, 慢一点, 快一点 |
| 模式 | 跟随我, 停止跟随, 手势控制, 建图, 导航 |
| 导航 | 去厨房, 去卧室, 回起点（航点名称） |
| 系统 | 你好小车（唤醒）, 闭嘴（停止 TTS） |

---

## 微信小程序

小程序提供 4 个主要页面的移动端界面：

### 首页 — 设备发现
- 自动 UDP 扫描局域网内的 R3 PLUS 设备
- 手动输入 IP 回退
- 上次设备快速重连
- 电池、电压、航向和速度显示
- "找车"（蜂鸣）和紧急停止按钮

### 控制 — 远程驾驶
- 虚拟摇杆（连续 X/Y）或方向键模式（8 方向）
- 三档速度：0.3 / 0.8 / 1.5 m/s
- 客户端阿克曼运动学（`ackermann.js`）
- 手动控制时自动取消导航目标
- 紧急停止按钮

### 地图 — SLAM 与导航
- **建图模式**：启动 SLAM，Canvas 实时显示栅格地图，摇杆驾驶，保存地图
- **导航模式**：加载已保存地图，启动 Nav2，长按设置目标点，航点管理，"回家"，跟随模式
- 触摸平移、双指缩放、双击缩放（带惯性滚动）
- Marching Squares 矢量化实现平滑障碍物轮廓
- 车辆位置箭头（脉冲动画）和轨迹线

### 功能 — 语音与模式
- 语音交互面板，聊天气泡显示（ASR 输入 + TTS 回复）
- 唤醒词模式（可自定义，默认"你好小车"）
- 在线模式（豆包大模型）或离线模式（指令词）
- 快捷开关：人体跟随、手势控制
- 设置：语音性格、语言、TTS 音色、语速、API 密钥

### 配置

1. 安装[微信开发者工具](https://developers.weixin.qq.com/miniprogram/dev/devtools/download.html)
2. 在开发者工具中打开 `weixin/ant/` 目录
3. 将 `project.config.json` 中的 AppID 替换为你自己的，或使用测试 AppID
4. 编译并在手机上预览

---

## 部署

### 自动部署（Windows）

```powershell
# 编辑 deploy.ps1 设置机器人 IP 地址
# 默认：192.168.3.183（用户：sunrise）
.\deploy.ps1
```

### 自动部署（Linux）

```bash
# 编辑 deploy_r3plus.sh 设置机器人 IP 地址
bash deploy_r3plus.sh
```

### Systemd 服务

安装 systemd 服务文件实现开机自启：

```bash
# 复制服务文件
sudo cp r3plus-manager.service /etc/systemd/system/
sudo cp rosbridge.service /etc/systemd/system/

# 启用并启动
sudo systemctl enable r3plus-manager rosbridge
sudo systemctl start r3plus-manager rosbridge
```

---

## 核心设计决策

### 阿克曼优先架构
整个系统围绕机器人**无法原地旋转**这一约束构建。驱动节点将角速度转换为转向角，Nav2 使用 Dubin 路径（无倒车），脱困服务器实现 J 型转弯和三点转向，键盘遥控使用阿克曼感知的转向转换。

### 双里程计管线
驱动节点以 50Hz 发布实时 TF（用于 AMCL 预测），EKF 发布更平滑的 `/odometry/filtered` 话题（用于 Nav2 闭环控制）。这避免了 EKF TF 延迟导致 AMCL 粒子漂移的经典问题。

### TROS/BPU 集成
人体检测和手势识别通过 TROS 包在地平线 BPU 上运行，使用共享内存 FastDDS 实现零拷贝传输。所有使用 BPU 节点的启动文件都设置了 `FASTRTPS_DEFAULT_PROFILES_FILE` 和 `LD_LIBRARY_PATH` 环境变量。

### 语音 + 跟随/手势共存
"nodriver" 启动变体允许人体跟随或手势控制与语音控制同时运行，共享语音模式基础启动提供的底盘驱动。

### 用户控制优先级
`/user_control` 话题协调手动和自主控制 — 当小程序摇杆激活时，语音控制和人体跟随暂停其 `/cmd_vel` 输出。

---

## 许可证

本项目基于 MIT 许可证 — 详见 [LICENSE](LICENSE) 文件。

`ydlidar_ros2_driver-humble` 包遵循其自身许可条款 — 详见 `src/ydlidar_ros2_driver-humble/LICENSE.txt`。

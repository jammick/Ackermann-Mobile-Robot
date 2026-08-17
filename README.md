# R3 PLUS Current Release Baseline

The active source baseline is documented in [weixin/README.md](weixin/README.md).
The complete engineering knowledge base is available under
[docs/obsidian](docs/obsidian). The historical overview below is retained for
hardware and upstream package context; when it conflicts with the current
baseline, the release documentation and checked-in configurations take priority.

# Ackermann Mobile Robot

A complete ROS2 Humble robotics system for the **R3 PLUS** Ackermann-steering intelligent mobile robot, paired with a **WeChat mini-program** for remote control, SLAM mapping, autonomous navigation, person following, gesture control, and voice interaction.

Built on the **Yahboom R3 PLUS** chassis with a **Horizon RDK X5** compute board, this project delivers a full-stack autonomous driving solution — from low-level Ackermann kinematics and sensor fusion to high-level AI-powered perception and natural language interaction.

---

## Table of Contents

- [Features](#features)
- [System Architecture](#system-architecture)
- [Hardware Requirements](#hardware-requirements)
- [Software Dependencies](#software-dependencies)
- [Project Structure](#project-structure)
- [Building the ROS2 Workspace](#building-the-ros2-workspace)
- [Usage](#usage)
- [WeChat Mini-Program](#wechat-mini-program)
- [Deployment](#deployment)
- [Key Design Decisions](#key-design-decisions)
- [License](#license)

---

## Features

| Feature | Description |
|---|---|
| **Ackermann Driving** | Full Ackermann kinematics with steering angle conversion, servo control, and safety timeout |
| **SLAM Mapping** | SLAM Toolbox (online sync, Ceres solver) with YDLidar X3 Pro + depth-augmented laser scan |
| **Nav2 Navigation** | AMCL localization + SmacPlannerHybrid (Dubin paths) + RegulatedPurePursuit controller, tuned for Ackermann constraints |
| **Wall Escape** | Custom Nav2 BackUp action server with 3 strategies: reverse-then-forward, three-point turn, and wiggle — designed for robots that cannot rotate in place |
| **Person Following** | BPU-accelerated person detection (dosod) + depth-based distance + PI controller + obstacle avoidance |
| **Gesture Control** | BPU pipeline: mono2d body/hand detection → hand landmark (21 keypoints) → gesture classification → velocity commands |
| **Voice Interaction** | 30+ offline Chinese command words with fuzzy matching + Volcano Engine Doubao LLM for intelligent conversation |
| **ASR** | USB microphone + energy-based VAD + Volcano Engine cloud ASR (WebSocket streaming) |
| **TTS** | Doubao TTS V3 bidirectional streaming (7 voice presets) + espeak-ng offline fallback |
| **EKF Sensor Fusion** | robot_localization fusing encoder velocity + IMU yaw/gyro/accelerometer |
| **Node Manager** | Remote start/stop of all modes via ROS2 services + UDP device discovery + battery monitoring |
| **WeChat Mini-Program** | Remote driving (joystick/D-pad), SLAM mapping, Nav2 navigation with map canvas, voice chat, feature toggles |

---

## System Architecture

```
┌─────────────────────────────┐         ┌──────────────────────────────────────────┐
│     WeChat Mini-Program     │         │          R3 PLUS Robot (RDK X5)          │
│                             │  UDP    │                                          │
│  ┌───────┐  ┌───────────┐  │ Discovery│  ┌─────────────────────────────────────┐ │
│  │ Home  │  │  Control  │  │◄───────►│  │        r3plus_manager               │ │
│  │(Scan) │  │(Joystick) │  │ :9091   │  │  (Node lifecycle + UDP broadcast)   │ │
│  └───────┘  └───────────┘  │         │  └─────────────────────────────────────┘ │
│                             │         │                    │                      │
│  ┌───────┐  ┌───────────┐  │  WebSocket │                │ ROS2 Services         │
│  │  Map  │  │  Feature  │  │◄───────►│  ┌─────────────┴──────────────────┐    │
│  │(SLAM/ │  │(Voice/    │  │ :9090   │  │        rosbridge_server        │    │
│  │ Nav)  │  │ Follow/   │  │         │  │   (WebSocket ↔ ROS2 bridge)    │    │
│  │       │  │ Gesture)  │  │         │  └─────────────┬──────────────────┘    │
│  └───────┘  └───────────┘  │         │                │ ROS2 Topics/Services   │
│                             │         │    ┌───────────┴───────────┐            │
│  ┌─────────────────────┐   │         │    │    ROS2 Node Graph    │            │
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
                                        │    │   Hardware      │                   │
                                        │    │ MCU (Serial)    │                   │
                                        │    │ YDLidar X3 Pro  │                   │
                                        │    │ Astra Pro Camera│                   │
                                        │    │ USB Microphone  │                   │
                                        │    │ ES832632 DAC      │                   │
                                        │    └────────────────┘                   │
                                        └──────────────────────────────────────────┘
```

---

## Hardware Requirements

| Component | Device Path | Purpose |
|---|---|---|
| R3 PLUS MCU (Serial) | `/dev/guide_mcu` | Chassis motor control, encoders, IMU, battery |
| YDLidar X3 Pro | `/dev/guide_lidar` | 2D LiDAR for SLAM and Nav2 (360°, 0.12–8m) |
| Orbbec Astra Pro (UVC) | USB (0x2bc5:0x0501) | RGB + Depth camera for person/gesture detection |
| Newmine USB Microphone | `plughw:CARD=Newmine` | Voice input for ASR |
| ES8326 Audio DAC | `plughw:2,0` | Speaker output for TTS (3.5mm jack) |
| Horizon RDK X5 | — | Main compute board (aarch64, A55 cores, BPU for AI inference) |

---

## Software Dependencies

### System-Level

- **Rosmaster_Lib** — Python library for MCU serial communication
- **YDLidar-SDK** — C library for YDLidar
- **libuvc**, **libglog**, **OpenNI2** — Orbbec Astra camera driver
- **espeak-ng** — Offline TTS fallback
- **arecord** / **aplay** — ALSA audio recording and playback
- **websockets** — Python WebSocket client for ASR/TTS
- **opencv-python** / **cv_bridge** — Image processing

### TROS (Horizon RDK X5 Platform Packages)

- **hobot_dosod** — BPU object detection (dosod_mlp3x_l model)
- **hobot_codec** — Image encoding/decoding (JPEG ↔ NV12 shared memory)
- **hobot_shm** — Zero-copy shared memory transport
- **mono2d_body_detection** — BPU body/hand detection
- **hand_lmk_detection** — BPU hand landmark detection (21 keypoints)
- **hand_gesture_detection** — Hand gesture classification
- **gesture_control** — Gesture-to-velocity mapping
- FastDDS shared memory XML configuration (`shm_fastdds.xml`)

### ROS2 Packages (Humble)

- `robot_localization` — EKF sensor fusion
- `nav2_bringup`, `nav2_msgs`, `nav2_common` — Nav2 navigation stack
- `slam_toolbox` — SLAM mapping
- `depthimage_to_laserscan` — Depth-to-laser conversion
- `rosbridge_server` — WebSocket bridge for mini-program
- `image_transport`, `camera_info_manager` — Image handling

### Cloud APIs

- **Volcano Engine ASR** — Cloud speech recognition (WebSocket)
- **Volcano Engine Doubao LLM** — Intelligent conversation (ark API)
- **Doubao TTS V3** — Text-to-speech (bidirectional WebSocket streaming)

---

## Project Structure

```
ackermann-mobile-robot/
├── src/                              # ROS2 workspace source
│   ├── astra_camera/                 # Orbbec Astra camera driver (C++, ament_cmake)
│   │   ├── src/                      #   Camera node source code
│   │   ├── launch/                   #   Camera launch files
│   │   ├── openni2_redist/           #   OpenNI2 runtime libraries (arm64/x64/arm)
│   │   └── scripts/                  #   USB rules and install scripts
│   ├── astra_camera_msgs/            # Camera message/service definitions
│   ├── r3plus_bringup/               # Core chassis driver + EKF (ament_python)
│   │   ├── r3plus_bringup/
│   │   │   └── ackermann_driver.py   #   Main driver node (serial MCU, odom, IMU, TF)
│   │   ├── config/
│   │   │   ├── r3plus.yaml           #   Driver parameters
│   │   │   └── ekf.yaml              #   EKF sensor fusion config
│   │   └── launch/
│   │       └── bringup.launch.py     #   Base driver + robot_state_publisher + EKF
│   ├── r3plus_interfaces/            # Custom ROS2 service definitions
│   │   └── srv/Launch.srv            #   Launch/Terminate service interface
│   ├── r3plus_manager/               # Node lifecycle manager (ament_python)
│   │   └── r3plus_manager/
│   │       └── r3plus_manager_node.py #  Mode management + UDP discovery + battery
│   ├── yahboomcar_ctrl/              # Main feature package (ament_python)
│   │   ├── yahboomcar_ctrl/
│   │   │   ├── person_follower_node.py  # Person following with BPU detection
│   │   │   ├── voice_control_node.py    # Voice interaction (offline + LLM)
│   │   │   ├── mic_asr_node.py          # Microphone ASR with VAD
│   │   │   ├── tts_player_node.py       # TTS with Doubao V3 + espeak-ng fallback
│   │   │   ├── wall_escape_server.py    # Ackermann wall escape (3 strategies)
│   │   │   ├── keyboard_teleop.py       # Keyboard teleoperation
│   │   │   └── image_to_compressed_node.py  # Image → CompressedImage bridge
│   │   ├── launch/                   #   All mode launch files
│   │   ├── config/
│   │   │   ├── nav2_params.yaml      #   Nav2 configuration (Ackermann-tuned)
│   │   │   ├── person_follow_params.yaml
│   │   │   └── slam_toolbox_params.yaml
│   │   └── behavior_trees/           #   Custom Nav2 behavior trees (Ackermann)
│   ├── yahboomcar_description/       # Robot URDF model
│   │   └── urdf/r3plus.urdf
│   ├── ydlidar_ros2_driver-humble/   # YDLidar X3 Pro driver (C++, ament_cmake)
│   └── voice/                        # TTS WebSocket protocol helpers
│
├── weixin/                           # WeChat mini-program + deploy scripts
│   ├── miniprogram_core/             # Mini-program source code
│   │   ├── pages/
│   │   │   ├── home/                 #   Device discovery and connection
│   │   │   ├── control/              #   Remote driving (joystick / D-pad)
│   │   │   ├── map/                  #   SLAM mapping + Nav2 navigation
│   │   │   └── feature/              #   Voice chat + feature toggles + settings
│   │   ├── components/
│   │   │   └── joystick/             #   Virtual joystick component
│   │   ├── custom-tab-bar/           #   Custom bottom tab bar
│   │   └── utils/
│   │       ├── rosbridge.js          #   ROS2 WebSocket communication manager
│   │       ├── ackermann.js          #   Ackermann steering kinematics
│   │       ├── discovery.js          #   UDP LAN device discovery
│   │       ├── mapRenderer.js        #   Canvas OccupancyGrid rendering engine
│   │       └── storage.js            #   Local storage wrapper
│   ├── ant/                          # WeChat DevTools project wrapper
│   │   ├── project.config.json       #   AppID: wxae298d6577d851b4
│   │   └── miniprogram/              #   Symlink/copy of miniprogram_core
│   ├── ros_car_core/                 # Standalone ROS2 nodes + configs (for deploy)
│   ├── r3plus_interfaces/            # ROS2 interface package (deploy copy)
│   ├── r3plus_manager/               # ROS2 manager package (deploy copy)
│   ├── deploy/                       # Standalone deploy-only copies of key Python files
│   ├── deploy.ps1                    # Windows PowerShell deploy script (SSH/SFTP)
│   ├── deploy_r3plus.sh              # Linux shell deploy script (colcon build on robot)
│   ├── r3plus-manager.service        # systemd unit for r3plus_manager
│   └── rosbridge.service             # systemd unit for rosbridge_server
│
├── .gitignore
├── LICENSE
├── README.md
└── README_cn.md
```

---

## Building the ROS2 Workspace

### Prerequisites

1. Install ROS2 Humble on the RDK X5 (Ubuntu 22.04 aarch64)
2. Install TROS packages from Horizon Robotics
3. Install external dependencies:

```bash
# Python dependencies
pip3 install Rosmaster_Lib websockets opencv-python numpy

# System dependencies
sudo apt install espeak-ng ros-humble-robot-localization \
  ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-depthimage-to-laserscan ros-humble-rosbridge-server

# YDLidar SDK
git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK && mkdir build && cd build && cmake .. && make && sudo make install
```

### Build

```bash
cd ~/ros_car
colcon build --symlink-install
source install/setup.bash
```

---

## Usage

### Launch Modes

| Mode | Command |
|---|---|
| Base driver only | `ros2 launch r3plus_bringup bringup.launch.py` |
| SLAM mapping | `ros2 launch yahboomcar_ctrl all_sensors.launch.py use_slam:=true` |
| Navigation | `ros2 launch yahboomcar_ctrl all_sensors.launch.py use_nav2:=true map:=/path/to/map.yaml` |
| Person following | `ros2 launch yahboomcar_ctrl person_follow.launch.py` |
| Gesture control | `ros2 launch yahboomcar_ctrl gesture_control.launch.py` |
| Voice control | `ros2 launch yahboomcar_ctrl voice_control.launch.py` |
| Keyboard teleop | `ros2 launch yahboomcar_ctrl teleop.launch.py` |
| Node manager | `ros2 run r3plus_manager r3plus_manager` |

### Via Node Manager Services

The node manager provides ROS2 services for remote mode control (used by the mini-program):

```bash
# Start modes
ros2 service call /start_slam std_srvs/srv/Trigger
ros2 service call /start_navigation std_srvs/srv/Trigger
ros2 service call /start_follow std_srvs/srv/Trigger
ros2 service call /start_gesture std_srvs/srv/Trigger
ros2 service call /start_voice std_srvs/srv/Trigger

# Stop modes
ros2 service call /stop_navigation std_srvs/srv/Trigger
ros2 service call /stop_follow std_srvs/srv/Trigger
```

The manager automatically handles mode conflicts — for example, starting navigation will stop SLAM, and starting gesture control will stop person following.

### Voice Commands (Offline)

The voice control node recognizes 30+ Chinese command words with fuzzy matching:

| Category | Commands |
|---|---|
| Movement | 前进, 后退, 左转, 右转, 停车/停止 |
| Speed | 加速, 减速, 慢一点, 快一点 |
| Modes | 跟随我, 停止跟随, 手势控制, 建图, 导航 |
| Navigation | 去厨房, 去卧室, 回起点 (waypoint names) |
| System | 你好小车 (wakeup), 闭嘴 (stop TTS) |

---

## WeChat Mini-Program

The mini-program provides a mobile interface for the robot with 4 main pages:

### Home — Device Discovery
- Automatic UDP scan for R3 PLUS devices on the local network
- Manual IP entry fallback
- Last-device quick-reconnect
- Battery, voltage, heading, and speed display
- "Find car" (beep) and emergency stop buttons

### Control — Remote Driving
- Virtual joystick (continuous X/Y) or D-pad mode (8 directions)
- Three speed levels: 0.3 / 0.8 / 1.5 m/s
- Ackermann kinematics applied client-side via `ackermann.js`
- Auto-cancels navigation goals on manual control
- Emergency stop button

### Map — SLAM & Navigation
- **Mapping mode**: Start SLAM, view live OccupancyGrid on Canvas, drive with joystick, save maps
- **Navigation mode**: Load saved maps, start Nav2, long-press to set goal, waypoint management, "Go home", follow-car mode
- Touch pan, pinch zoom, double-tap zoom with inertia scrolling
- Marching Squares vectorization for smooth obstacle contours
- Car position arrow with pulsing animation and trajectory trail

### Feature — Voice & Modes
- Voice interaction panel with chat bubbles (ASR input + TTS replies)
- Wakeup word mode (customizable, default "你好小车")
- Online mode (Doubao LLM) or offline mode (command words)
- Quick toggles: person follow, gesture control
- Settings: voice personality, language, TTS speaker, speech rate, API keys

### Setup

1. Install [WeChat DevTools](https://developers.weixin.qq.com/miniprogram/dev/devtools/download.html)
2. Open the `weixin/ant/` directory in DevTools
3. Replace the AppID in `project.config.json` with your own, or use the test AppID
4. Compile and preview on your phone

---

## Deployment

### Automatic Deploy (from Windows)

```powershell
# Edit deploy.ps1 to set your robot's IP address
# Default: 192.168.3.183 (user: sunrise)
.\deploy.ps1
```

### Automatic Deploy (from Linux)

```bash
# Edit deploy_r3plus.sh to set your robot's IP address
bash deploy_r3plus.sh
```

### Systemd Services

Install the systemd service files for auto-start on boot:

```bash
# Copy service files
sudo cp r3plus-manager.service /etc/systemd/system/
sudo cp rosbridge.service /etc/systemd/system/

# Enable and start
sudo systemctl enable r3plus-manager rosbridge
sudo systemctl start r3plus-manager rosbridge
```

---

## Key Design Decisions

### Ackermann-First Architecture
The entire stack is built around the constraint that this robot **cannot rotate in place**. The driver converts angular velocity to steering angle, Nav2 uses Dubin paths (no reverse maneuvers), the wall escape server implements J-turn and three-point maneuvers, and the keyboard teleop uses Ackermann-aware steering conversion.

### Dual Odometry Pipeline
The driver publishes real-time TF at 50Hz (for AMCL prediction), while EKF publishes a smoother `/odometry/filtered` topic (for Nav2 closed-loop control). This avoids the classic problem of EKF TF lag causing AMCL particle drift.

### TROS/BPU Integration
Person detection and gesture recognition run on the Horizon BPU via TROS packages, using shared memory FastDDS for zero-copy transport. All launch files that use BPU nodes set the `FASTRTPS_DEFAULT_PROFILES_FILE` and `LD_LIBRARY_PATH` environment variables.

### Voice + Follow/Gesture Coexistence
The "nodriver" launch variants allow person following or gesture control to run alongside voice control, sharing the chassis driver provided by the voice mode's base launch.

### User Control Priority
The `/user_control` topic coordinates manual and autonomous control — when the mini-program joystick is active, voice control and person follower pause their `/cmd_vel` output.

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.

The `ydlidar_ros2_driver-humble` package is licensed under its own terms — see `src/ydlidar_ros2_driver-humble/LICENSE.txt`.

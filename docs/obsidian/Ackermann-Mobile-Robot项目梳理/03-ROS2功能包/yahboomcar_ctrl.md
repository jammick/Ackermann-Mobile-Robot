---
tags:
  - ROS2包
  - 功能包
  - 跟随
  - 语音
  - 手势
  - 脱困
---

# yahboomcar_ctrl

主功能包，包含人体跟随、语音交互、手势控制、脱困策略、键盘遥控等核心功能节点。

## 包信息

| 属性 | 值 |
|---|---|
| 构建类型 | ament_python |
| 路径 | `src/yahboomcar_ctrl/` |
| 依赖 | nav2, robot_localization, tros, websockets, opencv |

## 目录结构

```
yahboomcar_ctrl/
├── yahboomcar_ctrl/
│   ├── person_follower_node.py       # 人体跟随
│   ├── voice_control_node.py         # 语音交互
│   ├── mic_asr_node.py               # 麦克风 ASR
│   ├── tts_player_node.py            # TTS 播报
│   ├── wall_escape_server.py         # 阿克曼脱困
│   ├── keyboard_teleop.py            # 键盘遥控
│   └── image_to_compressed_node.py   # Image→CompressedImage 桥接
├── launch/                            # 所有模式启动文件
├── config/
│   ├── nav2_params.yaml              # Nav2 阿克曼调优配置
│   ├── person_follow_params.yaml     # 跟随参数
│   └── slam_toolbox_params.yaml      # SLAM 参数
└── behavior_trees/                    # 自定义 Nav2 行为树（阿克曼）
```

## 核心节点

### person_follower_node.py

详见 [[04-核心节点详解/人体跟随节点|人体跟随节点]]

状态机驱动的 BPU 人体跟随，PI 距离控制 + P 角度控制 + 避障。

### voice_control_node.py

详见 [[04-核心节点详解/语音控制节点|语音控制节点]]

离线 30+ 中文指令词 + 火山引擎豆包大模型在线对话，唤醒词模式，用户遥控优先级。

### mic_asr_node.py

详见 [[04-核心节点详解/麦克风ASR节点|麦克风ASR节点]]

能量 VAD + 火山引擎云端 ASR，TTS 互斥（播放时停止录音）。

### tts_player_node.py

详见 [[04-核心节点详解/TTS播报节点|TTS播报节点]]

豆包 TTS V3 双向流式 WebSocket + espeak-ng 离线回退，7 种音色预设。

### wall_escape_server.py

详见 [[04-核心节点详解/脱困服务器|脱困服务器]]

3 种阿克曼脱困策略：倒车前进、三点转向、摆动前进。替代 Nav2 默认 BackUp。

### keyboard_teleop.py

键盘遥控节点，阿克曼感知的转向转换。

### image_to_compressed_node.py

将 `sensor_msgs/Image` 转为 `sensor_msgs/CompressedImage`，用于 rosbridge 图像传输到小程序。

## Launch 文件

| 文件 | 功能 |
|---|---|
| `all_sensors.launch.py` | 全栈启动（SLAM 或 Nav2 模式） |
| `person_follow.launch.py` | 人体跟随（含底盘驱动） |
| `person_follow_nodriver.launch.py` | 人体跟随（无底盘驱动，与语音共存） |
| `gesture_control.launch.py` | 手势控制（含底盘驱动） |
| `gesture_control_nodriver.launch.py` | 手势控制（无底盘驱动） |
| `voice_control.launch.py` | 语音交互（含底盘驱动） |
| `teleop.launch.py` | 键盘遥控 |

### all_sensors.launch.py 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `use_slam` | false | 启用 SLAM 建图模式 |
| `use_nav2` | false | 启用 Nav2 导航模式 |
| `map` | — | 导航地图 YAML 路径 |

## 配置文件

### nav2_params.yaml

详见 [[05-配置详解/Nav2配置详解|Nav2配置详解]]

阿克曼专用 Nav2 配置，Dubin 路径 + RPP 控制器 + 自定义行为树。

### person_follow_params.yaml

| 参数 | 默认值 | 说明 |
|---|---|---|
| target_distance | 0.8m | 跟随目标距离 |
| max_linear_vel | 0.4 m/s | 最大前进速度 |
| max_angular_vel | 0.6 rad/s | 最大角速度 |
| kp_distance | 0.6 | 距离 P 增益 |
| ki_distance | 0.05 | 距离 I 增益 |
| kp_angular | 1.2 | 角度 P 增益 |
| lost_timeout | 2.0s | 丢失超时 |
| obstacle_min_dist | 0.3m | 障碍物停车距离 |

## 行为树

自定义阿克曼行为树，替代 Nav2 默认行为：

- `navigate_to_pose_w_replanning_and_recovery_ackermann.xml`
- `navigate_through_poses_w_replanning_and_recovery_ackermann.xml`

关键差异：
- 使用 `drive_on_heading` + `wait`（非 `spin` / `backup`）
- `backup` action 指向自定义 `wall_escape_server`
- 无原地旋转相关行为

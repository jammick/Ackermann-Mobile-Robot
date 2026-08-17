# Ackermann 阿克曼智能小车

[English](README.md)

这是面向展厅导览的 ROS 2 Humble 智能机器人项目，运行于 Yahboom Ackermann 阿克曼底盘和地平线 RDK X5，集成建图、导航、定点讲解、语音交互、音乐、视觉交互与微信小程序控制。

## 功能总览

| 模块 | 当前实现 |
|---|---|
| 底盘与定位 | 阿克曼驱动、MCU 串口、编码器、IMU、电池、TF、EKF |
| 建图 | YDLidar X3 Pro + `slam_toolbox` 在线建图 |
| 初始定位 | 每张地图独立保存建图起点，AMCL 激光定位 |
| 路径规划 | Nav2 `SmacPlannerHybrid`、Dubin 曲线搜索、MPPI Ackermann 控制 |
| 避障脱困 | 激光/深度代价地图、人员礼让、激光验证的 `WallEscape` |
| 导览 | `NavigateToPose` Action 状态机、点位讲解与多点路线 |
| 运动安全 | `motion_arbiter`：急停 > 遥控 > 脱困 > 手势 > 导航 > 跟随 > 语音 |
| 语音 | 本地 `hobot_audio` BPU ASR -> 协议桥 -> 本地意图/豆包 LLM -> 流式 TTS |
| 视觉 | BPU 人体/手势、RGB-D 跟随、导航人员监测、PaddleOCR 展牌识别 |
| 小程序 | 遥控、建图、地图/点位/路线、导览、语音、音乐和功能状态 |

## 硬件

| 设备 | 用途 |
|---|---|
| 地平线 RDK X5 | Ubuntu 22.04 aarch64、ROS 2 Humble、BPU/TROS |
| Ackermann 底盘 | 约 `281.1 x 203.9 mm`，轴距 `143.3 mm`，最小转弯半径约 `0.35 m` |
| STM32 MCU | 通过 `/dev/guide_mcu` 控制电机、转向、编码器、IMU 与电池 |
| YDLidar X3 Pro | SLAM、AMCL、导航与脱困主安全传感器 |
| Orbbec Astra Pro | RGB-D 相机，用于跟随、手势、人员监测与 OCR |
| Newmine USB 麦克风 | 本地语音识别输入：`plughw:CARD=Newmine,DEV=0` |
| 扬声器 | TTS 与音乐的 PulseAudio/ALSA 输出 |

## 系统架构

```text
微信小程序 -- WebSocket :9090 --> rosbridge --> ROS 2 节点图
    | UDP :9091                                  |
    +--------------------------------------- r3plus_manager
                                                    |
雷达 / 相机 / MCU / 音频 -> 功能节点 -> motion_arbiter -> /cmd_vel -> 底盘驱动 -> MCU
                                   |                    |
                                   +-- Nav2 / 导览       +-- 遥控与急停最高优先级
```

`r3plus_manager` 管理模式进程组和健康状态；`motion_arbiter` 是唯一能发布最终 `/cmd_vel` 的节点。所有输入命令都有新鲜度超时，超时、未知来源或仲裁器异常均输出零速度。

## 导航、避障与安全

1. **建图**：只有 `slam_toolbox` 在建图模式发布 `/map` 和 `map -> odom`。
2. **导航**：停止 SLAM 后，以 `map_server + AMCL + Nav2` 发布导航地图和定位 TF；两种模式的地图发布者严格互斥。
3. **初始位姿**：导航只使用该地图的建图起点。把小车放回建图时相同物理位置和朝向后，由用户确认发布 `/initialpose`；定位完成前不发送导航或导览目标。
4. **全局规划**：Smac Hybrid-A* 使用 Dubin 模型搜索 `(x,y,heading)`，生成满足阿克曼最小曲率的轨迹，而不是不可执行的栅格折线。
5. **局部控制**：MPPI 在预测窗内采样阿克曼轨迹，依据 2D 激光、深度转激光、路径、目标和曲率代价选择速度和转向。当前导航上限为 `0.35 m/s`，没有制动距离和净空实测前不能随意提速。
6. **到点逻辑**：Nav2 位置容差 `0.15 m`，导览近距离完成阈值 `0.18 m`；点位 `yaw` 只用于地图显示和编辑，不要求车头在点位旁对正。
7. **脱困**：`WallEscape` 先清代价地图并检查前向转弯弧线；仅在后方激光新鲜且安全时允许受限倒车，倒车不能向目标靠近或造成前后振荡。

## 主要业务链路

### 地图、点位和导览

- 建图只能从地图页手动启动；保存地图时记录建图起点。
- 车端 `/home/sunrise/ros_car/maps` 是地图文件真源。同步会清理已删除地图关联的本地点位、路线、导览配置和定位数据。
- 点位包含 `id`、`name`、`mapName`、`x/y/yaw`、`explainText` 与校准状态；路线只能引用同一张地图的点位。
- `tour_guide` 统一处理单点与多点任务：启动、讲解、暂停、继续、重试、跳过、停止、人员让行，以及 `auto` / `voice_confirm` / `manual` 三种推进方式。
- 当前地图由“导航页手动加载并完成定位”定义。语音不能启动建图、加载地图或切换地图，防止未定位或跨地图导航。

### 语音、TTS 与音乐

```text
Newmine 麦克风 -> hobot_audio 本地 ASR -> hobot_asr_bridge
  -> /asr/raw_text -> voice_control -> 本地意图或豆包 LLM
  -> /tts_text -> 流式 PCM TTS -> 扬声器
```

- 唤醒词开启时，只有唤醒词和同音别名可打开约 10 秒的多轮对话窗口。
- 导览“下一站/停止/重试”等确认窗口免二次唤醒。
- 时间日期、明确运动、跟随/手势、音乐、导览、展牌识别等走本地确定性意图，不等待 LLM；开放式问答与实时信息才调用联网模型。
- TTS 使用短句队列和 PCM 流式播放，失败时回退 `espeak-ng`。播报或讲解时音乐暂停，结束后恢复；播放音频会从 ASR 输入中被过滤，不能进入聊天或执行指令。

### 视觉模式

- **人体跟随**：先绑定目标，再以人体检测、RGB-D 距离和连续关联跟随。图像、深度、激光过期，目标不确定或无安全弧线时立即停车。
- **手势控制**：BPU 人体/手部检测 -> 21 个关键点 -> 手势分类 -> `/cmd_vel_gesture`。导航期间通过 overlay 暂停而非销毁当前导航任务。
- **展牌 OCR**：本地 PaddleOCR 在视觉服务启动后预热；点击识别或在有效语音窗口说“这是什么/介绍眼前展品”后识别展牌编号，匹配可编辑名称与讲解词。OCR 不会发布任何运动命令。

## 目录结构

```text
src/
  astra_camera/                   Astra 相机驱动与消息
  ydlidar_ros2_driver-humble/     YDLidar 驱动
  r3plus_bringup/                 底盘驱动、EKF、机器人模型启动
  r3plus_manager/                 模式、地图与安全管理器
  r3plus_interfaces/              自定义 ROS2 服务
  yahboomcar_ctrl/                建图、导航、导览、语音、视觉与控制节点
weixin/
  miniprogram_core/               小程序唯一源码
  ant/miniprogram/                同步给微信开发者工具的副本
  ros_car_core/                   可部署节点、参数、Launch 与行为树基线
  r3plus_manager/, interfaces/    部署用 Manager/接口包
  tools/release_r3plus.py         带备份、构建、健康检查和回滚的发布工具
```

`build/`、`install/`、`log/`、`__pycache__/`、小程序私有配置、API Key、现场地图、音乐文件和下载模型包均不提交 Git。

## 构建与启动

目标环境为 RDK X5 Ubuntu 22.04，已安装 ROS 2 Humble、TROS、Astra/YDLidar 驱动、Nav2、slam_toolbox、robot_localization、depthimage_to_laserscan 与 rosbridge。

```bash
cd /home/sunrise/ros_car
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
colcon build --packages-select r3plus_manager yahboomcar_ctrl --symlink-install
source install/setup.bash
sudo systemctl restart r3plus-manager
python3 tools/verify_r3plus_runtime.py
```

systemd 服务文件位于 `weixin/r3plus-manager.service` 与 `weixin/rosbridge.service`。rosbridge 的服务超时为 20 秒，允许模式切换中正常停止和启动 ROS 进程。

## 受控发布

```powershell
$env:R3PLUS_SSH_PASSWORD = '<小车 sudo 密码>'
python weixin/tools/release_r3plus.py --host <小车IP>
```

该工具会创建车端备份，再上传基线源码、构建 `r3plus_manager` 与 `yahboomcar_ctrl`、重启服务并运行只读健康检查；构建或检查失败会自动回滚。

## 微信小程序与验收

在微信开发者工具打开 `weixin/ant/`。所有改动先在 `weixin/miniprogram_core/` 完成，再同步到 `weixin/ant/miniprogram/`。小程序通过 `:9090` rosbridge 和 UDP `:9091` 通信；用户主动断开会停止功能，所有 TCP 客户端断开超过安全超时时间后，小车自动停止活动功能。

```bash
python3 -m py_compile src/yahboomcar_ctrl/yahboomcar_ctrl/*.py
python3 -m py_compile src/r3plus_manager/r3plus_manager/*.py
python3 -m unittest discover -s src/yahboomcar_ctrl/yahboomcar_ctrl -p 'test_*.py'
```

发布前应实车回归遥控/急停、建图、定位、导航、导览、语音/TTS/音乐、跟随、手势、OCR、后台与断网。手动遥控必须始终优先；接管后自动模式保持暂停，不能自行恢复。

## 许可证

本项目采用 [MIT License](LICENSE)。Astra 与 YDLidar 上游组件保留各自许可证。

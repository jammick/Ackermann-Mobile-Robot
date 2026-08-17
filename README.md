# R3 PLUS Ackermann Mobile Robot

[中文说明](README_cn.md)

An exhibition-oriented ROS 2 Humble robot for the Yahboom R3 PLUS Ackermann chassis and Horizon RDK X5. It provides mapping, autonomous navigation, guided tours, local speech interaction, music, vision interaction and a WeChat mini-program control surface.

## Features

| Area | Implementation |
|---|---|
| Chassis | Ackermann driver, MCU serial protocol, encoders, IMU, battery and TF |
| Mapping | YDLidar X3 Pro + `slam_toolbox` online mapping |
| Localization | Per-map mapping-start initial pose + AMCL laser localization |
| Planning | Nav2 `SmacPlannerHybrid`, Dubin search, and MPPI Ackermann control |
| Avoidance | Lidar/depth costmaps, human-yield monitor and laser-validated `WallEscape` |
| Tours | `NavigateToPose` Action state machine, point narration and routes |
| Motion safety | `motion_arbiter`: emergency > manual > escape > gesture > nav > follow > voice |
| Voice | Local `hobot_audio` BPU ASR -> bridge -> local intents / Doubao LLM -> streaming TTS |
| Vision | BPU body/hand pipeline, RGB-D follow, gestures and PaddleOCR exhibit signs |
| Control app | WeChat remote drive, map/POI/route manager, guide, voice, music and health status |

## Hardware

| Device | Role |
|---|---|
| Horizon RDK X5 | Ubuntu 22.04 aarch64, ROS 2 Humble and Horizon BPU/TROS runtime |
| Yahboom R3 PLUS | 281.1 x 203.9 mm Ackermann chassis; 143.3 mm wheelbase; minimum turn radius about 0.35 m |
| STM32 MCU | Motors, steering, encoders, IMU and battery via `/dev/guide_mcu` |
| YDLidar X3 Pro | SLAM, AMCL, navigation and recovery |
| Orbbec Astra Pro | RGB-D input for follow, gesture, human monitoring and OCR |
| Newmine USB microphone | Local ASR, `plughw:CARD=Newmine,DEV=0` |

## Architecture

```text
WeChat mini-program -- WebSocket :9090 --> rosbridge --> ROS 2 graph
       | UDP :9091                                     |
       +------------------------------------------ r3plus_manager
                                                       |
Sensors / audio -> feature nodes -> motion_arbiter -> /cmd_vel -> driver -> MCU
                                     |                    |
                                     +-- Nav2 / guide      +-- manual and emergency priority
```

`r3plus_manager` owns feature process groups and runtime health. The final velocity topic has one writer only: `motion_arbiter`. Each input has a freshness timeout; stale data, unknown ownership or an arbiter fault produces zero speed.

## Navigation, Avoidance and Safety

1. **Mapping:** `slam_toolbox` is the only `/map` publisher in SLAM mode.
2. **Navigation:** SLAM is stopped, then `map_server + AMCL + Nav2` publish the navigation map and `map -> odom` transform.
3. **Initial pose:** every map retains its mapping-start pose. Put the robot back at that physical position and orientation, then confirm `/initialpose`. Navigation and guide tasks wait for localization readiness.
4. **Global plan:** Smac Hybrid-A* searches `(x, y, heading)` with a forward Dubin model, producing paths that satisfy Ackermann curvature constraints.
5. **Local plan:** MPPI samples Ackermann trajectories against 2D lidar and depth-derived laser obstacles. Current navigation maximum is `0.35 m/s`; do not raise it without braking and clearance measurements.
6. **Goal completion:** POIs complete by position (`0.15 m` Nav2 tolerance, `0.18 m` guide proximity threshold). Stored POI heading is display/edit metadata, not a terminal rotation requirement.
7. **Recovery:** `WallEscape` checks forward arcs first. Reverse recovery is only allowed with fresh, safe rear lidar; it cannot reverse toward the goal or oscillate indefinitely.

## Main Workflows

### Maps, POIs and tours

- Mapping starts only from the map page. Saving a map records its mapping-start pose.
- `/home/sunrise/ros_car/maps` is authoritative. Map sync removes local POIs, routes, guide settings and localization data for a removed robot-side map.
- POIs contain `id`, `name`, `mapName`, `x`, `y`, `yaw`, `explainText` and calibration state. A route references POI IDs from one map only.
- `tour_guide` owns point and route tasks: start, narrate, pause, resume, retry, skip, stop, human-yield wait and `auto` / `voice_confirm` / `manual` progression.
- The active map is defined by manual load and successful localization in the navigation page. Voice cannot start mapping or switch maps.

### Voice, TTS and music

```text
Newmine microphone -> hobot_audio local ASR -> hobot_asr_bridge
  -> /asr/raw_text -> voice_control -> local intent or Doubao LLM
  -> /tts_text -> streaming PCM TTS -> speaker
```

With wake word enabled, only the configured wake word and aliases open a 10-second dialogue window. Guide confirmations intentionally do not require a second wake word. Time/date, explicit motion, guide, music, follow, gesture and vision requests are deterministic local intents; open questions use the online LLM. TTS uses sentence-queued PCM streaming with `espeak-ng` fallback. TTS and narration pause music, and the audio chain filters playback from ASR input.

### Vision

- **Follow:** binds a target before motion, then uses person detection, RGB-D range and continuous association. Stale RGB/depth/lidar, uncertain identity or no safe arc stops the robot.
- **Gesture:** BPU body/hand detection -> 21 landmarks -> gesture classifier -> `/cmd_vel_gesture`. A navigation overlay pauses, rather than destroys, the current navigation task.
- **Exhibit OCR:** local PaddleOCR warms up after vision starts. An explicit request recognizes an exhibit sign code and looks up its editable name and narration. OCR never publishes movement commands.

## Repository Layout

```text
src/
  astra_camera/                   Astra driver and messages
  ydlidar_ros2_driver-humble/     YDLidar driver
  r3plus_bringup/                 Base driver, EKF and robot model launch
  r3plus_manager/                 Lifecycle, maps and safety manager
  r3plus_interfaces/              Custom ROS 2 service definition
  yahboomcar_ctrl/                Navigation, guide, voice, vision and control nodes
weixin/
  miniprogram_core/               Canonical WeChat mini-program source
  ant/miniprogram/                Synchronized DevTools package
  ros_car_core/                   Deployable node/config/launch baseline
  r3plus_manager/, interfaces/    Deploy copies of manager/interface packages
  tools/release_r3plus.py         Backup, build, health-check and rollback tool
```

`build/`, `install/`, `log/`, `__pycache__/`, private WeChat configuration, API keys, maps, music and downloaded model packages are deliberately excluded.

## Build and Run

Target: Ubuntu 22.04 on RDK X5 with ROS 2 Humble, TROS, Astra/YDLidar drivers, Nav2, slam_toolbox, robot_localization, depthimage_to_laserscan and rosbridge.

```bash
cd /home/sunrise/ros_car
source /opt/ros/humble/setup.bash
source /opt/tros/humble/setup.bash
colcon build --packages-select r3plus_manager yahboomcar_ctrl --symlink-install
source install/setup.bash
sudo systemctl restart r3plus-manager
python3 tools/verify_r3plus_runtime.py
```

The systemd units are `weixin/r3plus-manager.service` and `weixin/rosbridge.service`. Rosbridge uses a 20-second service timeout so that expected mode transitions are not mistaken for immediate failures.

## Controlled Release

```powershell
$env:R3PLUS_SSH_PASSWORD = '<robot sudo password>'
python weixin/tools/release_r3plus.py --host <robot-ip>
```

The release tool creates a remote backup, updates the baseline files, builds both packages, restarts the manager and runs a read-only health check. Build or health-check failure automatically restores the backup.

## WeChat Mini-Program and Verification

Open `weixin/ant/` in WeChat DevTools. Edit `weixin/miniprogram_core/` first, then synchronize it to `weixin/ant/miniprogram/`. The app uses rosbridge on port 9090 and UDP discovery on 9091. Manual disconnect stops active robot functions; when all TCP clients are gone past the configured safety timeout, the robot stops active functions.

```bash
python3 -m py_compile src/yahboomcar_ctrl/yahboomcar_ctrl/*.py
python3 -m py_compile src/r3plus_manager/r3plus_manager/*.py
python3 -m unittest discover -s src/yahboomcar_ctrl/yahboomcar_ctrl -p 'test_*.py'
```

Run physical regression for manual/emergency control, mapping, localization, navigation, guide, voice/TTS/music, follow, gesture, OCR, background and network loss. Manual control must always win; automatic modes stay paused after manual takeover.

## License

Released under the [MIT License](LICENSE). Astra and YDLidar upstream components retain their own license terms.

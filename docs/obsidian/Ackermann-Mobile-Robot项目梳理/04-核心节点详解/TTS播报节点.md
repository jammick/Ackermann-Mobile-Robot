---
tags:
  - 核心节点
  - TTS
  - 语音合成
---

# TTS播报节点

`yahboomcar_ctrl/yahboomcar_ctrl/tts_player_node.py`

豆包 TTS V3 双向流式 WebSocket 语音合成 + espeak-ng 离线回退。

## 双引擎架构

```
/tts_text → tts_player ─┬── 豆包 TTS V3 (在线，优先)
                        └── espeak-ng (离线，回退)
                              │
                              └── aplay/paplay → 扬声器
```

## 豆包 TTS V3 协议

### 连接参数

| 参数 | 值 |
|---|---|
| URL | `wss://openspeech.bytedance.com/api/v3/tts/bidirection` |
| Resource ID | `seed-tts-2.0` |
| 音频格式 | WAV, 24kHz |
| 协议库 | `/home/sunrise/ros_car/src/voice/TTS Websocket Bidirection protocols/` |

### 双向流式流程

```
1. start_connection → ConnectionStarted
2. start_session (只传配置) → SessionStarted
3. task_request (传文本) → TTSResponse... → TTSEnded
4. finish_session → SessionFinished
5. finish_connection
```

### 会话配置

```json
{
  "user": {"uid": "smart_car"},
  "event": 100,
  "req_params": {
    "speaker": "zh_female_vv_uranus_bigtts",
    "audio_params": {
      "format": "wav",
      "sample_rate": 24000,
      "speech_rate": 0,      // [-50, 100]
      "loudness_rate": 0     // [-50, 100]
    }
  }
}
```

## 音色预设

| 别名 | Speaker ID |
|---|---|
| vivi | zh_female_vv_uranus_bigtts |
| 大壹 | zh_male_dayi_saturn_bigtts |
| 儒雅逸辰 | zh_male_ruyayichen_saturn_bigtts |
| 咪仔 | zh_female_mizai_saturn_bigtts |
| 鸡汤女 | zh_female_jitangnv_saturn_bigtts |
| 魅力女友 | zh_female_meilinvyou_bigtts |
| 流畅女声 | zh_female_santongyongns_saturn_bigtts |

## espeak-ng 离线回退

```bash
espeak-ng -v zh -s 160 -a 100 -w /tmp/_tts_espeak.wav "文本"
aplay -D plughw:2,0 /tmp/_tts_espeak.wav -q
```

## 音频播放

播放优先级（解决 PulseAudio 占用 ES8326 问题）：

1. `aplay -D plughw:2,0` — 直接硬件输出（ES8326 card 2）
2. `paplay` — PulseAudio
3. `aplay -D pulse` — PulseAudio ALSA 插件
4. `aplay -D default` — dmix
5. `mpg123` — MP3 专用

## 运行时配置

通过 `/tts_config` 话题接收 JSON 配置：

```json
{
  "speaker": "大壹",        // 音色别名或ID
  "speed": 0,              // [-50, 100] 或旧版 [-5, 5]
  "volume": 0,             // [-50, 100] 或旧版 [-5, 5]
  "api_key": "xxx"         // TTS API密钥
}
```

旧版范围兼容：`[-5, 5]` 映射到 `[-50, 100]`（负值×10，正值×20）。

## TTS 完成信号

播放完成后发布 `/tts_done` (String)，通知 mic_asr_node 恢复录音。

## 参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| tts_api_key | "" | 豆包 TTS API 密钥 |
| tts_speaker | zh_female_vv_uranus_bigtts | 默认音色 |
| tts_resource_id | seed-tts-2.0 | TTS 资源 ID |
| tts_format | wav | 音频格式 |
| tts_speed | 0 | 语速 [-50, 100] |
| tts_volume | 0 | 音量 [-50, 100] |
| espeak_speed | 160 | espeak 语速 |
| espeak_volume | 100 | espeak 音量 |
| audio_device | plughw:2,0 | 音频输出设备 |

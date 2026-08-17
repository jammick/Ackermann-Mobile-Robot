---
tags:
  - 核心节点
  - ASR
  - VAD
  - 麦克风
---

# 麦克风ASR节点

`yahboomcar_ctrl/yahboomcar_ctrl/mic_asr_node.py`

麦克风录音 + 能量 VAD + 火山引擎云端 ASR，TTS 互斥设计。

## 核心设计

**麦克风和扬声器互斥**：TTS 播放时停止录音，播放结束后恢复，防止 ASR 录入 TTS 回声。

## 工作流程

```
主循环
    │
    ├── 检查 TTS 互斥 → 不应录音则等待
    │
    ├── 启动 arecord (S16_LE, 16kHz, 单声道)
    │
    └── VAD 循环
        ├── 读取 200ms 音频帧 (6400 bytes)
        ├── 计算 RMS 能量
        │
        ├── RMS > 阈值 (800)
        │   └── 语音开始 → 缓存音频
        │
        ├── RMS < 阈值 + 已在说话
        │   └── 静音计数
        │       └── 静音 > 1.5s → 说话结束
        │           ├── 帧数 < 最短时长 (0.5s) → 丢弃
        │           ├── ASR 冷却中 → 丢弃
        │           └── 发送云端 ASR
        │
        └── TTS 开始 → 立即停止录音
            └── 丢弃未完成语音
```

## VAD 参数

| 参数 | 值 | 说明 |
|---|---|---|
| vad_threshold | 800 | RMS 阈值（说话 > 此值） |
| vad_silence_sec | 1.5s | 静音多久认为说话结束 |
| vad_min_speech_sec | 0.5s | 最短说话时长 |
| vad_max_speech_sec | 15.0s | 最长说话时长（超时强制发送） |
| FRAME_MS | 200ms | 每帧时长 |
| FRAME_SAMPLES | 3200 | 每帧采样数 |
| FRAME_BYTES | 6400 | 每帧字节数 |

## 火山引擎 ASR 协议

### 连接参数

| 参数 | 值 |
|---|---|
| URL | `wss://openspeech.bytedance.com/api/v3/sauc/bigmodel_nostream` |
| Resource ID | `volc.seedasr.sauc.duration` |
| 音频格式 | PCM, 16kHz, 16bit, 单声道 |
| 语言 | zh-CN |
| 模型 | bigmodel |

### 协议流程

```
1. 建立 WebSocket 连接（带 X-Api-Key 等头部）
2. 发送 full_client_request（配置：格式/语言/模型）
3. 分帧发送音频数据（gzip 压缩）
4. 最后一帧标记 is_last=True
5. 接收识别结果（解析二进制协议帧）
6. 返回识别文本
```

### 二进制协议

```
帧头: [0x11, (msg_type<<4|flags), (serial<<4|compress), 0x00]
长度: 4 bytes big-endian
载荷: gzip 压缩的 JSON

msg_type: 1=full_request, 2=audio, 0xF=error
flags: 0x01=has_serial, 0x02=is_last
compress: 1=gzip
```

## TTS 互斥机制

```python
# TTS 开始 → 停止录音
def _on_tts_start(msg):
    tts_active = True

# TTS 结束 → 延迟 1.5s 后恢复录音
def _on_tts_end(msg):
    tts_active = False
    tts_done_time = time.monotonic()

# 是否应该录音
def _should_record():
    if tts_active: return False
    if time.monotonic() - tts_done_time < 1.5: return False
    return True
```

## ASR 冷却

- 识别成功后冷却 3 秒，防止同一句话被多个 chunk 重复识别
- 识别失败冷却 1 秒

## 输出

- 发布 `/asr_text` (String) — 识别文本
- voice_control_node 订阅此话题处理指令

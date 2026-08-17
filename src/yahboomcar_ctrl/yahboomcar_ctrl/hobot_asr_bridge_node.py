#!/usr/bin/env python3
"""Bridge Horizon's BPU ASR topic into the robot's existing voice protocol.

``hobot_audio`` owns Newmine capture and BPU inference.  The rest of the
robot already consumes ``/asr/raw_text`` and ``/asr_status``; keeping that
contract intact prevents voice, guide, music, and UI regressions.
"""

import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class HobotAsrBridge(Node):
    def __init__(self):
        super().__init__('hobot_asr_bridge')
        self.declare_parameter('input_topic', '/hobot_audio/asr')
        self.declare_parameter('backend', 'hobot_audio_bpu')
        self.declare_parameter('post_tts_guard_sec', 0.25)
        self.declare_parameter('asr_debounce_sec', 0.18)

        self._backend = str(self.get_parameter('backend').value)
        self._post_tts_guard_sec = max(
            0.0, float(self.get_parameter('post_tts_guard_sec').value))
        self._asr_debounce_sec = max(
            0.05, float(self.get_parameter('asr_debounce_sec').value))
        self._asr_pub = self.create_publisher(String, '/asr/raw_text', 10)
        self._status_pub = self.create_publisher(String, '/asr_status', 10)

        self._tts_active = False
        self._tts_text = ''
        self._tts_done_at = 0.0
        self._last_text = ''
        self._last_text_at = 0.0
        self._candidate_text = ''
        self._flush_timer = None
        self._flush_generation = 0

        self.create_subscription(
            String, str(self.get_parameter('input_topic').value),
            self._on_asr, 10)
        self.create_subscription(String, '/tts_started', self._on_tts_started, 10)
        self.create_subscription(String, '/tts_done', self._on_tts_done, 10)
        self.create_subscription(
            String, '/tts/playback_state', self._on_tts_playback_state, 10)

        self._publish_status('starting', '正在加载地平线 BPU 语音识别模型')
        self._ready_timer = self.create_timer(1.0, self._announce_ready)
        self.get_logger().info('Hobot BPU ASR bridge ready')

    def _publish_status(self, state, message='', error_code='', **extra):
        payload = {
            'state': state,
            'message': message,
            'errorCode': error_code,
            'backend': self._backend,
            'audioMode': 'bpu',
            'at': int(time.time() * 1000),
        }
        payload.update(extra)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _announce_ready(self):
        self._publish_status('listening', 'BPU 中文语音识别就绪')
        self._ready_timer.cancel()

    def _on_tts_started(self, msg):
        self._tts_active = True
        self._tts_text = str(msg.data or '')

    def _on_tts_done(self, _msg):
        self._tts_active = False
        self._tts_done_at = time.monotonic()

    def _on_tts_playback_state(self, msg):
        try:
            state = json.loads(msg.data or '{}')
        except Exception:
            return
        if not isinstance(state, dict):
            return
        playback_state = str(state.get('state') or '')
        if playback_state in ('queued', 'playing'):
            self._tts_active = True
            self._tts_text = str(state.get('text') or self._tts_text)
        elif playback_state in ('done', 'failed', 'canceled'):
            self._tts_active = False
            self._tts_done_at = time.monotonic()

    def _on_asr(self, msg):
        text = str(msg.data or '').strip()
        if not text:
            return

        # hobot_audio already owns microphone capture and VAD.  Subscribing to
        # /hobot_audio/smart here copied a 60 Hz PCM array through Python just
        # to find VAD boundaries, consuming a CPU core and starving ASR.  The
        # ASR topic contains provisional/final hypotheses only, so debounce
        # its low-rate text stream and forward the newest stable sentence.
        self._candidate_text = text
        self._publish_status('recognizing', '正在识别语音')
        self._schedule_flush(self._asr_debounce_sec)

    def _cancel_flush(self):
        if self._flush_timer is not None:
            self._flush_timer.cancel()
            self._flush_timer = None

    def _schedule_flush(self, delay_sec):
        self._cancel_flush()
        self._flush_generation += 1
        generation = self._flush_generation
        timer = threading.Timer(
            max(0.01, float(delay_sec)),
            lambda: self._flush_utterance(generation))
        timer.daemon = True
        self._flush_timer = timer
        timer.start()

    def _flush_utterance(self, generation):
        if generation != self._flush_generation:
            return
        self._flush_timer = None
        text = self._candidate_text.strip()
        self._candidate_text = ''
        if not text:
            return

        # Newmine is a single microphone without the array reference channel
        # needed by hobot_audio's acoustic echo cancellation.  Never pass
        # speaker playback into the command path.  The short tail guard also
        # catches sound still travelling through the enclosure after TTS ends.
        now = time.monotonic()
        if self._tts_active:
            self._publish_status('muted', '播报中，已屏蔽扬声器回声')
            return
        if (self._tts_done_at > 0 and
                now - self._tts_done_at < self._post_tts_guard_sec):
            self._publish_status('muted', '播报结束，正在过滤回声')
            return

        # hobot_audio occasionally repeats a completed sentence.  Do not send
        # the duplicate into command processing or the conversation history.
        if text == self._last_text and now - self._last_text_at < 0.8:
            return
        self._last_text = text
        self._last_text_at = now

        recent_tts_reference = (
            self._tts_text if self._tts_done_at > 0 and
            now - self._tts_done_at < 5.0 else '')
        payload = {
            'text': text,
            'backend': self._backend,
            'utteranceId': 'hobot_%d' % int(time.time() * 1000),
            'duringTts': False,
            'ttsReference': recent_tts_reference,
            'audioMode': 'bpu',
            'at': int(time.time() * 1000),
        }
        out = String()
        out.data = json.dumps(payload, ensure_ascii=False)
        self._asr_pub.publish(out)
        self._publish_status('listening', '等待语音输入', latencyMs=0)


def main(args=None):
    rclpy.init(args=args)
    node = HobotAsrBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

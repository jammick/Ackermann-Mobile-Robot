#!/usr/bin/env python3
"""On-demand exhibit sign OCR.

The node is deliberately read-only: it shares the Astra color stream and
never publishes movement commands.  OCR runs only after an explicit request.
"""

import json
import os
import re
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


EXHIBIT_CODE_RE = re.compile(r'\b([A-Z][A-Z0-9]{0,7}\s*[-_—–−]\s*\d{3})\b')


def normalize_code(value):
    """Normalize typography variants without guessing letters or digits."""
    value = str(value or '').upper().strip()
    value = re.sub(r'[\s_—–−]+', '-', value)
    return value


class ExhibitVisionNode(Node):
    def __init__(self):
        super().__init__('exhibit_vision')
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        self.declare_parameter('navigation_image_topic', '/navigation/color/image_raw')
        self.declare_parameter('ocr_min_votes', 1)
        self.declare_parameter('ocr_frame_count', 1)
        self.declare_parameter('ocr_text_score_threshold', 0.55)
        self.declare_parameter('ocr_camera_wait_sec', 0.9)

        self._bridge = CvBridge()
        self._lock = threading.RLock()
        self._latest_image = None
        self._image_at = 0.0
        self._image_sequence = 0
        self._busy = False
        self._ocr = None
        self._ocr_error = ''
        self._ocr_load_lock = threading.Lock()
        self._ocr_ready_event = threading.Event()
        self._ocr_loading = False
        self._ocr_warmup_started_at = 0.0
        self._ocr_warmup_latency_ms = 0
        self._ocr_catalog = {}
        self._status_state = 'waiting_camera'
        self._status_message = '正在等待相机画面'

        transient = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(String, '/exhibit/status', transient)
        self._result_pub = self.create_publisher(String, '/exhibit/recognition', transient)
        self._tts_pub = self.create_publisher(String, '/tts_text', 10)
        camera_qos = QoSProfile(
            # Astra publishes its image stream with sensor-data QoS. A
            # RELIABLE reader is incompatible with a BEST_EFFORT publisher,
            # leaving OCR permanently waiting for a frame.
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        catalog_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self._image_cb, camera_qos)
        # Navigation's image gate is already proven live before its BPU body
        # detector runs.  Keeping it as a fallback avoids a false camera timeout
        # when the camera driver's raw DDS endpoint is temporarily unavailable.
        self.create_subscription(
            Image, self.get_parameter('navigation_image_topic').value,
            self._image_cb, camera_qos)
        self.create_subscription(String, '/exhibit/command', self._command_cb, 10)
        # rosbridge publishes normal volatile messages. Do not require a
        # transient publisher here or the catalog can never be delivered.
        self.create_subscription(String, '/exhibit/catalog', self._catalog_cb, catalog_qos)
        # Do not claim readiness until an actual camera frame arrives. A ROS
        # topic may retain its publisher after the camera process has exited.
        self._publish_status('waiting_camera', '正在等待相机画面')
        # A retained first status can arrive before a page has installed its
        # start timeout. Heartbeats make readiness observable and recoverable.
        self.create_timer(0.5, self._publish_status_heartbeat)
        # PaddleOCR used to initialize only after a visitor pressed
        # recognition. Warm it in the background so the first real request
        # only needs a camera frame and one inference pass.
        threading.Thread(target=self._warmup_ocr, daemon=True).start()

    def _publish_status(self, state, message):
        self._status_state = str(state)
        self._status_message = str(message)
        payload = {
            'state': state,
            'message': message,
            'backend': 'paddleocr_local',
            'ocrReady': self._ocr is not None,
            'ocrWarmupLatencyMs': self._ocr_warmup_latency_ms,
            'busy': self._busy,
            'error': self._ocr_error,
            'cameraReady': bool(
                self._latest_image is not None and
                time.monotonic() - self._image_at <= 2.0),
            'frameAgeMs': int(max(0.0, time.monotonic() - self._image_at) * 1000)
                if self._image_at else -1,
            'at': int(time.time() * 1000),
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _publish_status_heartbeat(self):
        self._publish_status(self._status_state, self._status_message)

    def _publish_result(self, payload):
        payload['at'] = int(time.time() * 1000)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._result_pub.publish(msg)

    def _speak_retry(self, reason):
        """Give a single useful prompt for an explicit visitor request."""
        text = str(reason or '')
        if '相机' in text:
            prompt = '相机画面还没有准备好，请稍后再试。'
        elif 'OCR' in text or '模型' in text:
            prompt = '展牌识别暂时不可用，请稍后重试。'
        elif '添加展牌编号' in text:
            prompt = '请先在功能页面配置展牌编号和讲解内容。'
        else:
            prompt = '没有识别到已登记的展牌，请正对展牌靠近后再试一次。'
        message = String()
        message.data = prompt
        self._tts_pub.publish(message)

    def _publish_failure(self, payload):
        self._publish_result(payload)
        self._speak_retry(payload.get('reason'))

    def _image_cb(self, message):
        # Keep only ROS messages. Conversion is deliberately deferred until a
        # visitor requests recognition, so idle OCR has effectively no CPU use.
        with self._lock:
            self._latest_image = message
            self._image_at = time.monotonic()
            self._image_sequence += 1
            should_publish_ready = (
                not self._busy and self._ocr is not None and
                self._status_state != 'ready')
        if should_publish_ready:
            self._publish_status('ready', '本地展牌识别服务已就绪')

    def _catalog_cb(self, message):
        try:
            data = json.loads(message.data or '{}')
            if isinstance(data, list):
                data = {'ocrItems': data}
            ocr_items = data.get('ocrItems', data.get('items', []))
            ocr_catalog = {}
            for item in ocr_items:
                code = normalize_code(item.get('code'))
                if not EXHIBIT_CODE_RE.fullmatch(code):
                    continue
                if code in ocr_catalog:
                    continue
                name = str(item.get('name') or '').strip()
                if not name:
                    continue
                ocr_catalog[code] = {
                    'id': str(item.get('id') or ('exhibit_' + code.replace('-', '_'))),
                    'code': code,
                    'name': name,
                    'aliases': [str(alias).strip() for alias in (item.get('aliases') or []) if str(alias).strip()],
                    'explainText': str(item.get('explainText') or '').strip(),
                    'enabled': item.get('enabled') is not False,
                }
            with self._lock:
                self._ocr_catalog = ocr_catalog
        except Exception as exc:
            self.get_logger().warning('Ignoring exhibit catalog: %s' % exc)

    def _command_cb(self, message):
        try:
            command = json.loads(message.data or '{}')
        except ValueError:
            command = {'action': str(message.data or '')}
        action = str(command.get('action') or '').lower()
        if action not in ('recognize', 'recognize_ocr', 'recognize_sign'):
            return
        request_id = str(command.get('requestId') or ('exhibit_%d' % int(time.time() * 1000)))
        with self._lock:
            if self._busy:
                self._publish_failure({
                    'requestId': request_id,
                    'state': 'rejected',
                    'reason': '展品识别正在进行，请稍候',
                })
                return
            self._busy = True
            image_sequence = self._image_sequence
        self._publish_status('waiting_camera', '正在获取展牌画面')
        threading.Thread(
            target=self._run_recognition,
            args=(request_id, image_sequence),
            daemon=True,
        ).start()

    def _collect_frames(self, start_sequence):
        count = max(1, int(self.get_parameter('ocr_frame_count').value))
        frames = []
        seen = start_sequence
        deadline = time.monotonic() + max(
            0.2, float(self.get_parameter('ocr_camera_wait_sec').value))
        while time.monotonic() < deadline and rclpy.ok() and len(frames) < count:
            with self._lock:
                current = self._image_sequence
                image = self._latest_image
                image_at = self._image_at
            if image is not None and current > seen and time.monotonic() - image_at <= 2.0:
                frames.append(image)
                seen = current
            else:
                time.sleep(0.04)
        if not frames:
            with self._lock:
                if self._latest_image is not None and time.monotonic() - self._image_at <= 2.0:
                    frames.append(self._latest_image)
        return frames

    @staticmethod
    def _image_quality(image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        exposure = float(np.mean(gray))
        # Do not reject imperfect labels. The score only picks the clearest
        # frames in a short burst, then OCR voting handles remaining noise.
        return sharpness - abs(exposure - 140.0) * 0.15

    def _run_recognition(self, request_id, image_sequence):
        request_started = time.monotonic()
        try:
            frames = self._collect_frames(image_sequence)
            if not frames:
                self._publish_failure({
                    'requestId': request_id,
                    'state': 'error',
                    'reason': '相机画面未就绪，请稍后重试',
                })
                return
            capture_latency = int((time.monotonic() - request_started) * 1000)
            images = []
            for message in frames:
                try:
                    images.append(self._bridge.imgmsg_to_cv2(message, desired_encoding='bgr8'))
                except Exception as exc:
                    self.get_logger().warning('Camera frame conversion failed: %s' % exc)
            if not images:
                self._publish_result({
                    'requestId': request_id,
                    'state': 'error',
                    'reason': '相机画面格式不支持',
                })
                return
            self._publish_status('recognizing', '正在识别展牌')
            result = self._recognize_ocr(images, request_id)
            result['captureLatencyMs'] = capture_latency
            result['totalLatencyMs'] = int(
                (time.monotonic() - request_started) * 1000)
            self._publish_result(result)
            narration = result.get('narration', '') if result.get('state') == 'recognized' else ''
            if narration:
                tts = String()
                tts.data = narration
                self._tts_pub.publish(tts)
            elif result.get('state') in ('not_found', 'error'):
                self._speak_retry(result.get('reason'))
        except Exception as exc:
            self.get_logger().error('Exhibit recognition failed: %s' % exc)
            self._publish_failure({
                'requestId': request_id,
                'state': 'error',
                'reason': '展品识别失败，请重试',
            })
        finally:
            with self._lock:
                self._busy = False
            self._publish_status('ready', '本地展牌识别已就绪')

    def _ensure_ocr(self):
        if self._ocr is not None:
            return True
        with self._ocr_load_lock:
            if self._ocr is not None:
                return True
            wait_for_existing_load = self._ocr_loading
            if not wait_for_existing_load:
                self._ocr_loading = True
                self._ocr_ready_event.clear()
        if wait_for_existing_load:
            self._ocr_ready_event.wait(timeout=20.0)
            return self._ocr is not None
        self._publish_status('loading_ocr', '正在加载本地 OCR 模型')
        try:
            import paddleocr
            from paddleocr import PaddleOCR
            major = int(str(getattr(paddleocr, '__version__', '2')).split('.')[0])
            if major >= 3:
                self._ocr = PaddleOCR(
                    lang='ch',
                    use_doc_orientation_classify=False,
                    use_doc_unwarping=False,
                    use_textline_orientation=False,
                )
            else:
                # PaddleOCR 2.x is used on this ARM runtime. It keeps the
                # deployment small enough for an on-demand kiosk OCR task.
                self._ocr = PaddleOCR(
                    use_angle_cls=False, lang='ch', show_log=False,
                    cpu_threads=2)
            self._ocr_error = ''
            return True
        except Exception as exc:
            self._ocr = None
            self._ocr_error = str(exc)
            self.get_logger().error('Unable to initialize PaddleOCR: %s' % exc)
            return False
        finally:
            with self._ocr_load_lock:
                self._ocr_loading = False
                self._ocr_ready_event.set()

    def _warmup_ocr(self):
        self._ocr_warmup_started_at = time.monotonic()
        if self._ensure_ocr():
            self._ocr_warmup_latency_ms = int(
                (time.monotonic() - self._ocr_warmup_started_at) * 1000)
            self.get_logger().info(
                'PaddleOCR warmup complete: %dms' % self._ocr_warmup_latency_ms)
            if not self._busy:
                with self._lock:
                    camera_ready = (self._latest_image is not None and
                                    time.monotonic() - self._image_at <= 2.0)
                self._publish_status(
                    'ready' if camera_ready else 'waiting_camera',
                    '本地展牌识别已就绪' if camera_ready else '正在等待相机画面')

    @staticmethod
    def _extract_ocr_lines(result):
        lines = []
        if isinstance(result, dict):
            texts = result.get('rec_texts') or result.get('texts') or []
            scores = result.get('rec_scores') or result.get('scores') or []
            for index, text in enumerate(texts):
                score = scores[index] if index < len(scores) else 1.0
                lines.append((str(text), float(score)))
            return lines
        if isinstance(result, (list, tuple)):
            if (len(result) == 2 and isinstance(result[0], (list, tuple, np.ndarray)) and
                    isinstance(result[1], (list, tuple)) and len(result[1]) >= 2 and
                    isinstance(result[1][0], str)):
                return [(result[1][0], float(result[1][1]))]
            for item in result:
                lines.extend(ExhibitVisionNode._extract_ocr_lines(item))
        return lines

    def _ocr_lines(self, image):
        if hasattr(self._ocr, 'predict'):
            raw = self._ocr.predict(image)
        else:
            raw = self._ocr.ocr(image, cls=False)
        lines = []
        for item in raw:
            if hasattr(item, 'json'):
                try:
                    item = json.loads(item.json)
                except Exception:
                    pass
            lines.extend(self._extract_ocr_lines(item))
        return lines

    def _recognize_ocr(self, images, request_id):
        started = time.monotonic()
        if not self._ensure_ocr():
            return {
                'requestId': request_id,
                'state': 'error',
                'reason': '本地 OCR 模型不可用',
                'detail': self._ocr_error,
            }
        with self._lock:
            catalog = dict(self._ocr_catalog)
        if not catalog:
            return {
                'requestId': request_id,
                'state': 'not_found',
                'reason': '请先在功能页添加展牌编号和讲解词',
                'latencyMs': int((time.monotonic() - started) * 1000),
                'ocrLatencyMs': int((time.monotonic() - started) * 1000),
            }
        votes = {}
        observed = []
        score_threshold = float(self.get_parameter('ocr_text_score_threshold').value)
        for image in sorted(images, key=self._image_quality, reverse=True):
            try:
                for text, score in self._ocr_lines(image):
                    observed.append({'text': text, 'confidence': round(score, 3)})
                    if score < score_threshold:
                        continue
                    for match in EXHIBIT_CODE_RE.finditer(str(text).upper()):
                        code = normalize_code(match.group(1))
                        if code in catalog and catalog[code].get('enabled', True):
                            entry = votes.setdefault(code, {'count': 0, 'score': 0.0})
                            entry['count'] += 1
                            entry['score'] += score
            except Exception as exc:
                self.get_logger().warning('OCR frame failed: %s' % exc)
        required = min(max(1, int(self.get_parameter('ocr_min_votes').value)), len(images))
        candidates = [
            (code, vote) for code, vote in votes.items() if vote['count'] >= required
        ]
        latency = int((time.monotonic() - started) * 1000)
        if not candidates:
            return {
                'requestId': request_id,
                'state': 'not_found',
                'recognitionType': 'ocr',
                'reason': '未能确认展品，请靠近展牌后再试',
                'latencyMs': latency,
                'ocrLatencyMs': latency,
                'observedText': observed[:20],
            }
        code, vote = max(candidates, key=lambda item: (item[1]['count'], item[1]['score']))
        exhibit = catalog[code]
        narration = exhibit.get('explainText', '')
        return {
            'requestId': request_id,
            'state': 'recognized',
            'recognitionType': 'ocr',
            'exhibitId': exhibit['id'],
            'code': code,
            'name': exhibit['name'],
            'displayName': exhibit['name'],
            'hasNarration': bool(narration),
            'narration': narration,
            'confidence': round(vote['score'] / max(vote['count'], 1), 3),
            'voteCount': vote['count'],
            'frameCount': len(images),
            'latencyMs': latency,
            'ocrLatencyMs': latency,
        }


def main(args=None):
    rclpy.init(args=args)
    node = ExhibitVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

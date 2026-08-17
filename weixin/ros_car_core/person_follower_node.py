#!/usr/bin/env python3
"""Bound-person follower using RGB/depth tracking and forward arc safety."""

import json
import math
import threading
import time
from collections import deque
from enum import Enum

import numpy as np
import rclpy
from ai_msgs.msg import PerceptionTargets
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String

try:
    from .person_tracking_core import (
        MultiPersonTracker, ThreeArcPlanner, appearance_descriptor,
        cosine_similarity, depth_at_bbox, depth_to_obstacle_points,
        filter_body_detections, limit_detections,
    )
except ImportError:  # Direct execution and local py_compile/import.
    from person_tracking_core import (
        MultiPersonTracker, ThreeArcPlanner, appearance_descriptor,
        cosine_similarity, depth_at_bbox, depth_to_obstacle_points,
        filter_body_detections, limit_detections,
    )


class FollowState(str, Enum):
    BINDING = 'binding'
    TRACKING = 'tracking'
    REASSOCIATING = 'reassociating'
    TARGET_LOST = 'target_lost'
    AVOIDING = 'avoiding'
    BLOCKED = 'blocked'
    PAUSED = 'paused'
    STOPPED = 'stopped'


class PersonFollowerNode(Node):
    """Keep the first bound track and stop whenever it is not observed."""

    def __init__(self):
        super().__init__('person_follower')
        defaults = {
            'target_distance': 0.9, 'binding_distance_min': 0.6,
            'binding_distance_max': 2.5, 'binding_frames': 4,
            'binding_center_min': 0.25, 'binding_center_max': 0.75,
            'binding_prompt_delay': 3.0, 'reassociate_timeout': 3.0,
            'template_similarity_min': 0.62, 'template_update_alpha': 0.08,
            'target_lost_timeout': 0.70, 'detection_stale_timeout': 0.80,
            'rgb_stale_timeout': 0.50, 'depth_stale_timeout': 0.50,
            'depth_processing_hz': 10.0, 'score_threshold': 0.20,
            'track_high_threshold': 0.55, 'track_confirm_hits': 3,
            'track_max_missed': 14, 'max_association_objects': 8,
            'nms_iou_threshold': 0.55,
            'body_min_height_ratio': 0.12, 'camera_hfov': 1.047,
            'detect_image_width': 960, 'detect_image_height': 544,
            'max_linear_vel': 0.18, 'max_accel': 0.40,
            'max_angular_vel': 0.70, 'max_angular_accel': 0.90,
            'wheelbase': 0.1433, 'max_steer_degrees': 22.25,
            'min_turn_radius': 0.35,
            'safety_horizon': 0.80, 'front_stop_clearance': 0.10,
            'footprint_front': 0.18, 'footprint_rear': 0.16,
            'vehicle_width': 0.204, 'footprint_margin': 0.038,
            'footprint_half_width': 0.14, 'camera_height': 0.25,
            'camera_pitch_degrees': 0.0, 'obstacle_height': 0.55,
            'depth_obstacle_stride': 8,
            'scan_topic': '/scan', 'scan_stale_timeout': 0.50,
            'monocular_distance_scale': 0.30,
            'reverse_enabled': True, 'reverse_start_distance': 0.65,
            'reverse_max_speed': 0.12, 'reverse_clearance': 0.38,
            'cmd_vel_topic': '/cmd_vel_follow',
            'detection_topic': '/perception/detection/follow_body',
            'rgb_topic': '/follow/color/image_raw',
            'depth_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/depth/camera_info',
            'poi_arrival_radius': 1.00, 'poi_stable_samples': 2,
            'map_pose_timeout': 2.00,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        self._target_distance = float(p('target_distance'))
        self._bind_min, self._bind_max = float(p('binding_distance_min')), float(p('binding_distance_max'))
        self._binding_frames = max(3, int(p('binding_frames')))
        self._center_min, self._center_max = float(p('binding_center_min')), float(p('binding_center_max'))
        self._binding_prompt_delay = float(p('binding_prompt_delay'))
        self._reassociate_timeout = min(4.0, max(0.5, float(p('reassociate_timeout'))))
        self._template_min = float(p('template_similarity_min'))
        self._same_track_min = max(0.48, self._template_min - 0.12)
        self._template_alpha = min(0.1, max(0.0, float(p('template_update_alpha'))))
        self._lost_timeout = float(p('target_lost_timeout'))
        self._detection_stale = float(p('detection_stale_timeout'))
        self._rgb_stale, self._depth_stale = float(p('rgb_stale_timeout')), float(p('depth_stale_timeout'))
        self._depth_period = 1.0 / max(1.0, float(p('depth_processing_hz')))
        self._score_threshold, self._nms_iou = float(p('score_threshold')), float(p('nms_iou_threshold'))
        self._min_height_ratio = float(p('body_min_height_ratio'))
        self._detect_w, self._detect_h = float(p('detect_image_width')), float(p('detect_image_height'))
        self._hfov = float(p('camera_hfov'))
        self._max_v, self._max_accel = min(0.18, float(p('max_linear_vel'))), float(p('max_accel'))
        self._max_w, self._max_w_accel = float(p('max_angular_vel')), float(p('max_angular_accel'))
        self._wheelbase = float(p('wheelbase'))
        radius_limit = math.atan(self._wheelbase/max(0.35, float(p('min_turn_radius'))))
        self._max_steer = min(math.radians(float(p('max_steer_degrees'))), radius_limit)
        self._horizon = float(p('safety_horizon'))
        self._camera_height = float(p('camera_height'))
        self._camera_pitch = math.radians(float(p('camera_pitch_degrees')))
        self._obstacle_height = float(p('obstacle_height'))
        self._obstacle_stride = max(2, int(p('depth_obstacle_stride')))
        self._poi_radius, self._poi_samples = float(p('poi_arrival_radius')), max(1, int(p('poi_stable_samples')))
        self._map_pose_timeout = float(p('map_pose_timeout'))
        self._scan_stale = float(p('scan_stale_timeout'))
        self._monocular_scale = float(p('monocular_distance_scale'))
        self._reverse_enabled = bool(p('reverse_enabled'))
        self._reverse_start_distance = min(
            self._target_distance - 0.05, max(0.35, float(p('reverse_start_distance'))))
        self._max_reverse_v = min(0.12, max(0.03, float(p('reverse_max_speed'))))
        self._reverse_clearance = max(0.25, float(p('reverse_clearance')))

        self._max_association = max(2, min(8, int(p('max_association_objects'))))
        self._tracker = MultiPersonTracker(
            high_score=float(p('track_high_threshold')), low_score=self._score_threshold,
            confirm_hits=int(p('track_confirm_hits')), max_missed=int(p('track_max_missed')),
            max_association=self._max_association)
        half_width = float(p('vehicle_width'))*0.5 + float(p('footprint_margin'))
        self._planner = ThreeArcPlanner(
            self._wheelbase, self._max_steer, float(p('footprint_front')),
            float(p('footprint_rear')), half_width,
            float(p('front_stop_clearance')))
        self._lock = threading.RLock()
        self._publish_lock = threading.Lock()
        self._control_epoch = 0
        self._bridge = CvBridge()
        self._state, self._reason = FollowState.BINDING, '请让目标站在车前 1–2 米中央'
        self._session_id, self._bound_track_id, self._template = '', None, None
        self._bind_track_id, self._bind_count = None, 0
        self._binding_samples = []
        self._binding_started_at, self._binding_prompted = time.monotonic(), False
        self._candidate, self._last_target_at, self._reassociate_started_at = None, 0.0, 0.0
        self._last_detection_at, self._last_tracker_at = 0.0, 0.0
        self._detection_times = deque(maxlen=60)
        self._rgb, self._rgb_at = None, 0.0
        self._depth, self._depth_at, self._depth_scale = None, 0.0, 0.001
        self._scan_points, self._scan_at = None, 0.0
        self._intrinsics, self._camera_info_at, self._last_depth_decode_at = None, 0.0, 0.0
        self._candidate_count = self._visible_count = self._depth_valid_count = 0
        self._detector_track_ids = []
        self._reject_reason, self._last_clearance, self._selected_arc = 'waiting_for_detection', 0.0, 'none'
        self._user_active = self._paused_by_user = False
        self._motion_source = 'unknown'
        self._last_v = self._last_w = 0.0
        self._last_control_at = time.monotonic()
        self._follow_context, self._poi_candidates, self._poi_triggered_ids = {}, [], set()
        self._map_pose, self._map_pose_at = None, 0.0
        self._poi_candidate_id, self._poi_candidate_samples = '', 0
        self._poi_state, self._poi_current, self._poi_expected_tts = 'disabled', None, ''
        # Distinguish an automatic POI pause from a deliberate user pause.
        self._poi_pause_active = False

        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        detection_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                   history=HistoryPolicy.KEEP_LAST, depth=5)
        group = ReentrantCallbackGroup()
        self.create_subscription(PerceptionTargets, p('detection_topic'), self._detection_cb,
                                 detection_qos, callback_group=group)
        self.create_subscription(Image, p('rgb_topic'), self._rgb_cb, sensor_qos, callback_group=group)
        self.create_subscription(Image, p('depth_topic'), self._depth_cb, sensor_qos, callback_group=group)
        self.create_subscription(CameraInfo, p('camera_info_topic'), self._camera_info_cb,
                                 sensor_qos, callback_group=group)
        self.create_subscription(LaserScan, p('scan_topic'), self._scan_cb,
                                 sensor_qos, callback_group=group)
        self.create_subscription(String, '/follow/command', self._command_cb, 10)
        self.create_subscription(String, '/follow/context', self._follow_context_cb, 10)
        self.create_subscription(String, '/motion/arbiter_status', self._arbiter_status_cb, 10)
        self.create_subscription(PoseStamped, '/map_pose', self._map_pose_cb, 10)
        self.create_subscription(String, '/tts_done', self._tts_done_cb, 10)
        self.create_subscription(String, '/user_control', self._user_control_cb, 10)
        self._cmd_pub = self.create_publisher(Twist, p('cmd_vel_topic'), 10)
        status_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                history=HistoryPolicy.KEEP_LAST, depth=1)
        self._status_pub = self.create_publisher(String, '/follow/status', status_qos)
        self._tts_pub = self.create_publisher(String, '/tts_text', 10)
        self.create_timer(0.05, self._control_cb, callback_group=group)
        self.create_timer(0.50, self._publish_status,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info('RGB/depth person follower ready; awaiting first-track binding')
        self._publish_status()

    def _rgb_cb(self, msg):
        try:
            image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self._lock:
                self._rgb, self._rgb_at = image, time.monotonic()
        except Exception:
            return

    def _depth_cb(self, msg):
        now = time.monotonic()
        if now - self._last_depth_decode_at < self._depth_period:
            return
        self._last_depth_decode_at = now
        try:
            image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            with self._lock:
                self._depth, self._depth_at = image, now
                self._depth_scale = 0.001 if msg.encoding in ('16UC1', 'mono16') else 1.0
        except Exception:
            return

    def _camera_info_cb(self, msg):
        try:
            with self._lock:
                self._intrinsics = (float(msg.k[0]), float(msg.k[4]),
                                    float(msg.k[2]), float(msg.k[5]))
                self._camera_info_at = time.monotonic()
        except (AttributeError, TypeError, ValueError):
            return

    def _scan_cb(self, msg):
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(ranges.size, dtype=np.float32) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= max(0.05, msg.range_min)) & (ranges <= msg.range_max)
        points = np.column_stack((ranges[valid] * np.cos(angles[valid]),
                                  ranges[valid] * np.sin(angles[valid])))
        with self._lock:
            self._scan_points, self._scan_at = points.astype(np.float32), time.monotonic()

    @staticmethod
    def _is_person_target(target):
        return str(getattr(target, 'type', '')).strip().lower() in (
            'person', 'body', 'human', 'pedestrian')

    @staticmethod
    def _is_body_roi(roi):
        # ai_msgs person targets also contain head/face/hand ROIs. Only a
        # full-body ROI is a person observation; person/human are retained for
        # detector variants that label the same full-body box differently.
        return str(getattr(roi, 'type', '')).strip().lower() in (
            'body', 'person', 'human')

    def _raw_detections(self, msg):
        # The vendor multitask detector emits body, head, face and hand as
        # separate Target messages sharing one track_id.  Aggregate those
        # messages before creating person observations: one body track must
        # never become four people during binding.
        grouped = {}
        for target_index, target in enumerate(msg.targets):
            if not self._is_person_target(target):
                continue
            detector_track_id = int(getattr(target, 'track_id', 0) or 0)
            # A zero track id cannot safely group separate people.
            group_key = detector_track_id if detector_track_id > 0 else -target_index - 1
            group = grouped.setdefault(group_key, {
                'trackId': detector_track_id, 'body': [], 'untyped': []})
            for roi in list(getattr(target, 'rois', []) or []):
                label = str(getattr(roi, 'type', '')).strip().lower()
                if self._is_body_roi(roi):
                    group['body'].append(roi)
                elif not label:
                    # Compatibility fallback only for an untyped ROI. Never
                    # reinterpret an explicit head/face/hand box as a body.
                    group['untyped'].append(roi)

        raw = []
        for group in grouped.values():
            selected_rois = group['body']
            if not selected_rois and group['untyped']:
                selected_rois = [max(
                    group['untyped'],
                    key=lambda roi: max(0, int(roi.rect.width)) *
                    max(0, int(roi.rect.height)))]
            for roi in selected_rois:
                rect = roi.rect
                confidence = float(getattr(roi, 'confidence', 0.0) or 0.0)
                # mono2d_body_detection on this TROS image publishes an
                # explicit body target but leaves confidence at 0.0. Treat it
                # as unavailable metadata, not a rejected detection.
                if not math.isfinite(confidence) or confidence <= 0.0:
                    confidence = 1.0
                raw.append({'bbox': [rect.x_offset, rect.y_offset,
                                     rect.x_offset + rect.width, rect.y_offset + rect.height],
                            'score': confidence,
                            # Diagnostic only; the session tracker remains the
                            # sole authority for binding and association.
                            'detectorTrackId': group['trackId']})
        return raw, len(raw)

    def _arbiter_status_cb(self, msg):
        try:
            payload = json.loads(msg.data or '{}')
            source = str(payload.get('source') or 'unknown')
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        with self._lock:
            self._motion_source = source

    def _detection_cb(self, msg):
        now = time.monotonic()
        with self._lock:
            rgb, rgb_at = self._rgb, self._rgb_at
            depth, depth_at, scale = self._depth, self._depth_at, self._depth_scale
        raw, visible = self._raw_detections(msg)
        detections = filter_body_detections(
            raw, (int(self._detect_h), int(self._detect_w)), self._score_threshold,
            self._min_height_ratio, self._nms_iou)
        with self._lock:
            anchor = None
            bound = self._tracker.get(self._bound_track_id) if self._bound_track_id else None
            if bound is not None:
                anchor = bound.bbox
        detections = limit_detections(detections, self._max_association, anchor)
        rgb_fresh = rgb is not None and now - rgb_at <= self._rgb_stale
        depth_fresh = depth is not None and now - depth_at <= self._depth_stale
        depth_valid = 0
        for item in detections:
            box = item['bbox']
            if rgb_fresh:
                rh, rw = rgb.shape[:2]
                rgb_box = box * np.array([rw/self._detect_w, rh/self._detect_h,
                                          rw/self._detect_w, rh/self._detect_h])
                item['descriptor'] = appearance_descriptor(rgb, rgb_box)
            if depth_fresh:
                dh, dw = depth.shape[:2]
                depth_box = box * np.array([dw/self._detect_w, dh/self._detect_h,
                                            dw/self._detect_w, dh/self._detect_h])
                item['distance'] = depth_at_bbox(depth, depth_box, scale)
                depth_valid += item['distance'] is not None
            if item.get('distance') is None:
                height_ratio = max(0.08, (box[3] - box[1]) / self._detect_h)
                item['distance'] = max(self._bind_min, min(
                    self._bind_max, self._monocular_scale / height_ratio))
                item['distanceSource'] = 'monocular'
            else:
                item['distanceSource'] = 'depth'
        with self._lock:
            dt = now - self._last_tracker_at if self._last_tracker_at else 1.0/6.0
            tracks = self._tracker.update(detections, now, dt, anchor_bbox=anchor)
            self._last_tracker_at = self._last_detection_at = now
            self._detection_times.append(now)
            while self._detection_times and now - self._detection_times[0] > 2.0:
                self._detection_times.popleft()
            self._candidate_count, self._visible_count = len(detections), visible
            self._detector_track_ids = sorted({
                int(item.get('detectorTrackId', 0)) for item in detections
                if int(item.get('detectorTrackId', 0)) > 0
            })
            self._depth_valid_count = int(depth_valid)
            if self._state == FollowState.BINDING:
                self._process_binding(tracks, now)
            elif (not self._paused_by_user and
                  self._state not in (FollowState.STOPPED, FollowState.TARGET_LOST)):
                self._process_bound_track(tracks, now)

    def _process_binding(self, tracks, now):
        # Binding uses the camera's body box and appearance descriptor. Depth
        # is preferred, while a bounded monocular estimate keeps RGB-only
        # camera sessions bindable; the laser remains the safety source.
        observed = [t for t in tracks if t.missed == 0 and t.distance is not None]
        centered = [t for t in observed if self._center_min <=
                    ((t.bbox[0]+t.bbox[2])*0.5/self._detect_w) <= self._center_max and
                    self._bind_min <= t.distance <= self._bind_max]
        if len(centered) != 1:
            self._bind_track_id, self._bind_count = None, 0
            self._binding_samples.clear()
            self._state = FollowState.BINDING
            if not observed:
                self._reject_reason, self._reason = 'no_valid_body', '未检测到居中的完整人体，请站到车前中央'
            else:
                self._reject_reason, self._reason = 'ambiguous_body', '请仅让一名目标站在车前中央'
            return
        track = centered[0]
        if track.descriptor is None:
            self._bind_track_id, self._bind_count = None, 0
            self._binding_samples.clear()
            self._reject_reason, self._reason = 'rgb_unavailable', '门控 RGB 未就绪，已停止绑定'
            return
        if self._bind_track_id != track.track_id:
            self._bind_track_id, self._bind_count = track.track_id, 1
            self._binding_samples.clear()
        else:
            self._bind_count += 1
        self._binding_samples.append({
            'descriptor': track.descriptor.copy(), 'bbox': track.bbox.copy(),
            'distance': float(track.distance), 'time': now,
        })
        self._binding_samples = self._binding_samples[-max(self._binding_frames*2, 12):]
        self._state, self._reject_reason = FollowState.BINDING, ''
        self._reason = '正在绑定首次目标 %d/%d' % (self._bind_count, self._binding_frames)
        if self._bind_count < self._binding_frames:
            return
        descriptors = np.stack([sample['descriptor'] for sample in self._binding_samples])
        prototype = np.median(descriptors, axis=0)
        prototype /= max(float(np.linalg.norm(prototype)), 1e-6)
        distances = np.asarray([sample['distance'] for sample in self._binding_samples])
        sizes = np.asarray([[sample['bbox'][2]-sample['bbox'][0],
                             sample['bbox'][3]-sample['bbox'][1]]
                            for sample in self._binding_samples])
        times = np.asarray([sample['time'] for sample in self._binding_samples])
        depth_trend = (float(np.polyfit(times-times[0], distances, 1)[0])
                       if len(times) >= 2 and times[-1] > times[0] else 0.0)
        self._bound_track_id = track.track_id
        self._template = {
            'descriptor': prototype, 'depth': float(np.median(distances)),
            'size': np.median(sizes, axis=0), 'depthTrend': depth_trend,
            'createdAt': now, 'bbox': track.bbox.copy(),
        }
        self._candidate, self._last_target_at = self._track_candidate(track), now
        self._session_id = 'follow_' + str(int(time.time()*1000))
        self._state, self._reason = FollowState.TRACKING, '已锁定首次目标，正在跟随'
        self._binding_prompted = False

    def _process_bound_track(self, tracks, now):
        track = self._tracker.get(self._bound_track_id)
        if track is not None and track.missed == 0 and track.distance is not None:
            similarity = cosine_similarity(
                self._template['descriptor'] if self._template else None,
                track.descriptor)
            if track.descriptor is not None and similarity >= self._same_track_min:
                self._accept_track(track, now)
                return
            # An IoU continuation with conflicting appearance is not the bound
            # person. Do not accept it or contaminate the session template.
        if self._reassociate_started_at <= 0.0:
            self._reassociate_started_at = now
        self._candidate = None
        self._state, self._reason = FollowState.REASSOCIATING, '目标暂时不可见，减速并重关联'
        self._reject_reason = 'target_not_observed'
        if now - self._reassociate_started_at > self._reassociate_timeout:
            self._state = FollowState.TARGET_LOST
            self._reason, self._reject_reason = '重关联超时，请重新绑定', 'reassociate_timeout'
            return
        candidates = []
        for other in tracks:
            if other.missed or other.distance is None or other.descriptor is None:
                continue
            similarity = cosine_similarity(self._template['descriptor'], other.descriptor)
            predicted_depth = (self._template['depth'] + self._template['depthTrend']*
                               max(0.0, now-self._template['createdAt']))
            box = other.bbox
            size = np.array([box[2]-box[0], box[3]-box[1]])
            size_ratio = np.max(np.abs(size-self._template['size']) /
                                np.maximum(self._template['size'], 1.0))
            previous = self._template.get('bbox')
            if previous is not None:
                previous_center = np.array([
                    (previous[0] + previous[2]) * 0.5 / self._detect_w,
                    (previous[1] + previous[3]) * 0.5 / self._detect_h])
                center = np.array([
                    (box[0] + box[2]) * 0.5 / self._detect_w,
                    (box[1] + box[3]) * 0.5 / self._detect_h])
                nearby = float(np.linalg.norm(center - previous_center)) <= 0.28
            else:
                nearby = False
            # A same, nearby person may briefly have a weaker colour descriptor
            # as they step sideways or turn. This never chooses among multiple
            # ambiguous candidates: the usual ReID threshold still wins there.
            similarity_ok = similarity >= self._template_min
            if (len(tracks) == 1 and nearby and similarity >= self._same_track_min):
                similarity_ok = True
            if (similarity_ok and abs(other.distance-predicted_depth) <= 0.90 and
                    size_ratio <= 0.80):
                candidates.append((-similarity, other.track_id, other))
        candidates.sort(key=lambda value: (value[0], value[1]))
        if candidates and (len(candidates) == 1 or candidates[1][0]-candidates[0][0] > 0.04):
            self._bound_track_id = candidates[0][2].track_id
            self._accept_track(candidates[0][2], now)
            self._reason = '已在 2 秒窗口内重关联原目标'

    def _accept_track(self, track, now):
        self._candidate, self._last_target_at = self._track_candidate(track), now
        self._reassociate_started_at, self._reject_reason = 0.0, ''
        self._state = FollowState.TRACKING
        self._reason = '正在跟随首次绑定目标'
        if track.descriptor is not None and self._template_alpha > 0:
            updated = ((1-self._template_alpha)*self._template['descriptor'] +
                       self._template_alpha*track.descriptor)
            self._template['descriptor'] = updated / max(float(np.linalg.norm(updated)), 1e-6)
            self._template['depth'] = ((1-self._template_alpha)*self._template['depth'] +
                                       self._template_alpha*float(track.distance))
            self._template['createdAt'] = now
        self._template['bbox'] = track.bbox.copy()

    def _track_candidate(self, track):
        box = track.bbox
        return {'trackId': track.track_id, 'bbox': box.copy(),
                'cx': float((box[0]+box[2])*0.5/self._detect_w),
                'distance': float(track.distance),
                'templateSimilarity': cosine_similarity(
                    self._template['descriptor'] if self._template else None,
                    track.descriptor)}

    def _depth_points(self, target):
        now = time.monotonic()
        with self._lock:
            depth, at, scale, intrinsics = self._depth, self._depth_at, self._depth_scale, self._intrinsics
        if (depth is None or intrinsics is None or now-at > self._depth_stale or
                now-self._camera_info_at > self._depth_stale):
            with self._lock:
                scan_points, scan_at = self._scan_points, self._scan_at
            if scan_points is not None and now - scan_at <= self._scan_stale:
                return scan_points
            return None
        # The followed person remains an obstacle. Distance control normally
        # stops at target_distance, while retaining these points ensures a bad
        # target estimate can never make the planner drive through the person.
        return depth_to_obstacle_points(
            depth, intrinsics, scale, self._obstacle_stride, target_bbox=None,
            camera_height=self._camera_height, camera_pitch=self._camera_pitch,
            obstacle_height=self._obstacle_height)

    def _safe_command(self, target, points):
        # The target is too close only when it crosses the explicit safety
        # boundary. Back out in a straight line after checking the rear lidar
        # corridor; never use camera-only data for reverse motion.
        if (self._reverse_enabled and
                target['distance'] < self._reverse_start_distance):
            rear_clearance = self._rear_clearance()
            if rear_clearance >= self._reverse_clearance:
                speed = min(self._max_reverse_v,
                            0.45 * (self._reverse_start_distance - target['distance']))
                return -max(0.03, speed), 0.0, rear_clearance, 0.0
        lateral = -(target['cx']-.5)*2*target['distance']*math.tan(self._hfov/2)
        desired = max(-self._max_steer, min(self._max_steer,
                      math.atan2(lateral, max(target['distance'], .2))))
        desired_v = min(self._max_v, max(0.0, .50*(target['distance']-self._target_distance)))
        selected = self._planner.choose(points, desired, max(.38, desired_v*self._horizon+.30))
        if selected is None:
            return None
        steer, clearance = selected
        if not math.isfinite(clearance):
            scale = 1.0
        else:
            scale = max(0.0, min(1.0, (clearance-self._planner.stop_clearance)/.45))
        velocity = desired_v*scale
        omega = velocity*math.tan(steer)/max(self._wheelbase, 1e-4)
        return velocity, max(-self._max_w, min(self._max_w, omega)), clearance, steer

    def _rear_clearance(self):
        with self._lock:
            points = self._scan_points
            scan_at = self._scan_at
        if points is None or time.monotonic() - scan_at > self._scan_stale:
            return 0.0
        corridor = max(0.14, self._planner.half_width)
        rear = points[(points[:, 0] < -0.05) & (np.abs(points[:, 1]) <= corridor)]
        if rear.shape[0] < 3:
            return 0.0
        return float(np.min(-rear[:, 0]))

    def _control_cb(self):
        now = time.monotonic()
        with self._lock:
            state = self._state; target = dict(self._candidate) if self._candidate else None
            paused, user_active = self._paused_by_user, self._user_active
            target_age, detection_age = now-self._last_target_at, now-self._last_detection_at
            epoch = self._control_epoch
        dt = max(.01, min(.20, now-self._last_control_at)); self._last_control_at = now
        if state == FollowState.BINDING:
            self._maybe_prompt_binding(now); self._set_motion(0, 0, dt); return
        if paused or user_active or state in (FollowState.STOPPED, FollowState.TARGET_LOST):
            self._set_motion(0, 0, dt); return
        # POI narration belongs to the vehicle pose, not the current video
        # track.  Check it before a transient visual re-association so a
        # momentary target occlusion cannot skip a nearby explanation point.
        if self._maybe_pause_for_poi(now):
            self._set_motion(0, 0, dt); return
        if state == FollowState.REASSOCIATING:
            if (self._reassociate_started_at > 0 and
                    now-self._reassociate_started_at > self._reassociate_timeout):
                with self._lock:
                    self._state = FollowState.TARGET_LOST
                    self._reason = '重关联超时，请重新绑定'
                    self._reject_reason = 'reassociate_timeout'
                self._set_motion(0, 0, dt)
                return
            # Controlled 0.3--0.5 s deceleration; never steer without a visible
            # target. Hard stops below remain reserved for sensor/obstacle faults.
            self._set_motion(max(0.0, self._last_v-self._max_accel*dt), 0.0, dt)
            return
        if target is None or target_age > self._lost_timeout or detection_age > self._detection_stale:
            with self._lock:
                if self._reassociate_started_at <= 0: self._reassociate_started_at = now
                self._candidate = None; self._state = FollowState.REASSOCIATING
                self._reason = '目标不可见，减速并重关联'
            self._set_motion(
                max(0.0, self._last_v-self._max_accel*dt), 0.0, dt)
            return
        points = self._depth_points(target)
        if points is None:
            with self._lock:
                self._state, self._reason = FollowState.BLOCKED, '避障激光数据未就绪，已停车'
                self._reject_reason = 'safety_scan_unavailable'
            self._set_motion(0, 0, dt); return
        command = self._safe_command(target, points)
        if command is None:
            with self._lock:
                self._state, self._reason = FollowState.BLOCKED, '直/左/右三条前进弧均受阻'
                self._selected_arc = 'none'
            self._set_motion(0, 0, dt); return
        velocity, omega, clearance, steer = command
        arc = 'reverse' if velocity < 0 else (
            'straight' if abs(steer) < 1e-4 else ('left' if steer > 0 else 'right'))
        with self._lock:
            self._last_clearance, self._selected_arc = clearance, arc
            self._state = FollowState.AVOIDING if arc != 'straight' else FollowState.TRACKING
            self._reject_reason = ''
            if arc == 'reverse':
                self._reason = '目标过近，后方安全，正在后退保持距离'
            elif arc != 'straight':
                self._reason = '选择%s前进弧避障' % ('左' if arc == 'left' else '右')
            else:
                self._reason = '正在跟随首次绑定目标'
        self._set_motion(velocity, omega, dt, epoch=epoch)

    def _set_motion(self, velocity, omega, dt, epoch=None):
        velocity = max(-self._max_reverse_v, min(self._max_v, velocity))
        if abs(velocity) <= 1e-4:
            velocity, omega = 0.0, 0.0
        dv = max(-self._max_accel*dt, min(self._max_accel*dt, velocity-self._last_v))
        dw = max(-self._max_w_accel*dt, min(self._max_w_accel*dt, omega-self._last_w))
        self._last_v = max(-self._max_reverse_v, min(self._max_v, self._last_v+dv))
        self._last_w = max(-self._max_w, min(self._max_w, self._last_w+dw)) if self._last_v > 0 else 0.0
        if velocity == 0: self._last_v = self._last_w = 0.0
        msg = Twist(); msg.linear.x, msg.angular.z = self._last_v, self._last_w
        with self._publish_lock:
            with self._lock:
                if epoch is not None and epoch != self._control_epoch:
                    return
                if (self._state in (FollowState.STOPPED, FollowState.PAUSED,
                                    FollowState.TARGET_LOST, FollowState.BLOCKED) or
                        self._paused_by_user or self._user_active):
                    msg = Twist(); self._last_v = self._last_w = 0.0
            self._cmd_pub.publish(msg)

    def _command_cb(self, msg):
        try: command = str(json.loads(msg.data).get('command', '')).strip().lower()
        except Exception: command = str(msg.data or '').strip().lower()
        with self._lock:
            if command in ('bind', 'rebind'):
                self._reset_binding('请让目标站在车前 1–2 米中央')
            elif command == 'pause':
                self._control_epoch += 1
                self._poi_pause_active = False
                self._paused_by_user = True; self._candidate = None
                self._state = FollowState.PAUSED; self._reason = '已暂停'
            elif command == 'resume':
                if self._poi_state in ('asking_explanation', 'explaining'):
                    self._reason = '请先选择讲解或跳过'; return
                self._paused_by_user = False
                if self._bound_track_id is None: self._reset_binding('请重新绑定跟随目标')
                else:
                    self._candidate = None; self._reassociate_started_at = time.monotonic()
                    self._state, self._reason = FollowState.REASSOCIATING, '继续前先确认原目标'
                if self._poi_state == 'awaiting_resume':
                    self._poi_state, self._poi_current, self._poi_expected_tts = 'completed', None, ''
                self._poi_pause_active = False
            elif command == 'explain': self._start_poi_explanation()
            elif command == 'skip': self._skip_poi_explanation()
            elif command == 'stop': self._clear_session('已停止跟随')
        if command == 'stop': self._stop()

    def _reset_binding(self, reason):
        self._tracker.reset(); self._state, self._reason = FollowState.BINDING, reason
        self._session_id, self._bound_track_id, self._template = '', None, None
        self._bind_track_id, self._bind_count = None, 0
        self._binding_samples.clear()
        self._candidate, self._last_target_at, self._reassociate_started_at = None, 0.0, 0.0
        self._reject_reason, self._binding_started_at, self._binding_prompted = 'waiting_for_detection', time.monotonic(), False
        self._reset_poi_session()

    def _clear_session(self, reason):
        self._tracker.reset(); self._state, self._reason = FollowState.STOPPED, reason
        self._session_id, self._bound_track_id, self._template = '', None, None
        self._binding_samples.clear()
        self._candidate, self._bind_count, self._reject_reason = None, 0, 'stopped'
        self._reset_poi_session()

    def _stop(self):
        with self._publish_lock:
            with self._lock:
                self._control_epoch += 1
                self._last_v = self._last_w = 0.0
            self._cmd_pub.publish(Twist())

    def _maybe_prompt_binding(self, now):
        with self._lock:
            if self._binding_prompted or now-self._binding_started_at < self._binding_prompt_delay: return
            self._binding_prompted = True
        msg = String(); msg.data = '请让目标站在车前一到两米中央'; self._tts_pub.publish(msg)

    def _user_control_cb(self, msg):
        active = str(msg.data or '').strip() == 'active'
        with self._lock:
            if active:
                self._control_epoch += 1
                self._poi_pause_active = False
                self._user_active = self._paused_by_user = True
                self._candidate = None
                self._state, self._reason = FollowState.PAUSED, '手动遥控已接管，请明确继续跟随'
            elif self._user_active: self._user_active = False
        if active: self._stop()

    # POI integration intentionally remains independent of tracking internals.
    def _follow_context_cb(self, msg):
        try: payload = json.loads(msg.data or '{}')
        except Exception: return
        if not isinstance(payload, dict): return
        ready = payload.get('mapLoaded') is True and payload.get('localizationReady') is True and bool(payload.get('mapName')) and bool(payload.get('sessionId'))
        candidates = []
        if ready:
            for item in payload.get('items') or []:
                try:
                    if str(item.get('mapName', '')) != str(payload.get('mapName')) or str(item.get('calibrationState', 'valid')) != 'valid': continue
                    text = str(item.get('explainText') or '').strip()
                    if text: candidates.append({'id': str(item.get('id') or ''), 'name': str(item.get('name') or '点位'), 'x': float(item['x']), 'y': float(item['y']), 'explainText': text})
                except (KeyError, TypeError, ValueError): continue
        with self._lock:
            previous = (self._follow_context.get('mapName'), self._follow_context.get('sessionId'))
            self._follow_context, self._poi_candidates = (payload if ready else {}), candidates
            if previous != (payload.get('mapName'), payload.get('sessionId')): self._reset_poi_session()
            self._poi_state = 'monitoring' if ready and self._poi_state == 'disabled' else ('disabled' if not ready else self._poi_state)

    def _reset_poi_session(self):
        self._poi_triggered_ids.clear(); self._poi_candidate_id = ''; self._poi_candidate_samples = 0
        self._poi_current = None; self._poi_expected_tts = ''
        self._poi_pause_active = False
        self._poi_state = 'monitoring' if self._follow_context else 'disabled'

    def _map_pose_cb(self, msg):
        try:
            with self._lock: self._map_pose, self._map_pose_at = (float(msg.pose.position.x), float(msg.pose.position.y)), time.monotonic()
        except (AttributeError, TypeError, ValueError): return

    def _maybe_pause_for_poi(self, now):
        with self._lock:
            if self._poi_state not in ('monitoring', 'completed') or self._map_pose is None or now-self._map_pose_at > self._map_pose_timeout: return False
            nearest = None
            for item in self._poi_candidates:
                distance = math.hypot(item['x']-self._map_pose[0], item['y']-self._map_pose[1])
                if item['id'] and item['id'] not in self._poi_triggered_ids and distance <= self._poi_radius and (nearest is None or distance < nearest[0]): nearest = (distance, item)
            if nearest is None:
                self._poi_candidate_id, self._poi_candidate_samples = '', 0
                if self._poi_state == 'completed': self._poi_state = 'monitoring'
                return False
            distance, item = nearest
            if item['id'] != self._poi_candidate_id:
                self._poi_candidate_id, self._poi_candidate_samples = item['id'], 1; return False
            self._poi_candidate_samples += 1
            if self._poi_candidate_samples < self._poi_samples: return False
            self._poi_triggered_ids.add(item['id']); self._poi_current = dict(item, distance=distance)
            self._poi_state, self._paused_by_user, self._state = 'asking_explanation', True, FollowState.PAUSED
            self._poi_pause_active = True
            self._reason = '已到达%s，等待是否讲解' % item['name']
        question = String(); question.data = '已到达%s，是否需要讲解？' % item['name']; self._tts_pub.publish(question)
        return True

    def _start_poi_explanation(self):
        if self._poi_state != 'asking_explanation' or not self._poi_current: return
        self._poi_state, self._poi_expected_tts = 'explaining', self._poi_current['explainText']
        self._reason = '正在讲解%s' % self._poi_current['name']
        msg = String(); msg.data = self._poi_expected_tts; self._tts_pub.publish(msg)

    def _skip_poi_explanation(self):
        if self._poi_state == 'asking_explanation':
            self._resume_after_poi_resolution('已跳过讲解，继续跟随')

    def _resume_after_poi_resolution(self, reason):
        """Release only the automatic pause introduced for a POI prompt."""
        if not self._poi_pause_active:
            return
        self._poi_pause_active = False
        self._poi_state, self._poi_expected_tts = 'completed', ''
        if self._user_active or self._state != FollowState.PAUSED:
            return
        self._paused_by_user = False
        if self._bound_track_id is None:
            self._reset_binding('请重新绑定跟随目标')
            return
        self._candidate = None
        self._reassociate_started_at = time.monotonic()
        self._state, self._reason = FollowState.REASSOCIATING, reason

    def _tts_done_cb(self, msg):
        text = str(msg.data or '').strip()
        with self._lock:
            if self._poi_state != 'explaining' or not self._poi_expected_tts or (text and text != self._poi_expected_tts): return
            self._resume_after_poi_resolution('讲解完成，继续跟随')

    def _publish_status(self):
        now = time.monotonic()
        with self._lock:
            candidate = dict(self._candidate) if self._candidate else {}
            fps = 0.0 if len(self._detection_times) < 2 else (len(self._detection_times)-1)/max(.01, self._detection_times[-1]-self._detection_times[0])
            rgb_ready = self._rgb is not None and now-self._rgb_at <= self._rgb_stale
            depth_ready = self._depth is not None and now-self._depth_at <= self._depth_stale
            info_ready = (self._intrinsics is not None and
                          now-self._camera_info_at <= self._depth_stale)
            detection_ready = self._last_detection_at > 0 and now-self._last_detection_at <= self._detection_stale
            occlusion_elapsed = (max(0.0, now-self._reassociate_started_at)
                                 if self._state in (FollowState.REASSOCIATING,
                                                    FollowState.TARGET_LOST) and
                                 self._reassociate_started_at > 0 else 0.0)
            if not depth_ready:
                depth_state = 'stale' if self._depth is not None else 'missing'
            elif not info_ready:
                depth_state = 'camera_info_stale'
            else:
                depth_state = 'ready'
            bound = self._tracker.get(self._bound_track_id) if self._bound_track_id else None
            track_fresh = bool(bound is not None and bound.missed == 0 and
                               now-bound.last_seen <= self._detection_stale and
                               candidate and now-self._last_target_at <= self._lost_timeout)
            target_depth_ready = bool(track_fresh and bound.distance is not None)
            scan_ready = self._scan_points is not None and now-self._scan_at <= self._scan_stale
            payload = {
                'protocolVersion': 2, 'state': self._state.value, 'reason': self._reason,
                'sessionId': self._session_id, 'bindingProgress': self._bind_count,
                'bindingRequired': self._binding_frames, 'boundTrackId': self._bound_track_id or 0,
                'trackVisible': track_fresh, 'reassociateRemaining': round(max(0.0, self._reassociate_timeout-(now-self._reassociate_started_at)), 2) if self._state == FollowState.REASSOCIATING else 0.0,
                'occlusionElapsed': round(occlusion_elapsed, 2),
                'distance': round(float(candidate.get('distance', 0)), 2),
                'matchConfidence': round(float(candidate.get('templateSimilarity', 0)), 3),
                'depthState': depth_state, 'failureReason': self._reject_reason,
                'candidateCount': self._candidate_count, 'visiblePersonCount': self._visible_count,
                'detectorTrackIds': list(self._detector_track_ids),
                'depthValidCount': self._depth_valid_count, 'detectionFps': round(fps, 1),
                'pipelineStage': 'ready' if rgb_ready and detection_ready and (depth_ready or scan_ready) else 'sensors',
                'rgbReady': rgb_ready, 'cameraReady': rgb_ready,
                'depthReady': depth_ready, 'cameraInfoReady': info_ready, 'detectionReady': detection_ready,
                'scanReady': scan_ready, 'distanceSource': 'depth' if self._depth_valid_count else 'monocular',
                'distanceReady': target_depth_ready,
                'motionSource': self._motion_source,
                'motionPermitted': (not self._user_active and
                                    self._motion_source not in ('manual', 'emergency')),
                'rejectReason': self._reject_reason, 'selectedArc': self._selected_arc,
                'clearance': round(float(self._last_clearance), 2) if math.isfinite(self._last_clearance) else 9.99,
                'canResume': self._state in (FollowState.PAUSED, FollowState.BLOCKED),
                'poiState': self._poi_state, 'poiId': str((self._poi_current or {}).get('id', '')),
                'poiName': str((self._poi_current or {}).get('name', '')),
                'poiDistance': round(float((self._poi_current or {}).get('distance', 0)), 2),
                'canExplain': self._poi_state == 'asking_explanation', 'at': int(time.time()*1000),
            }
        msg = String(); msg.data = json.dumps(payload, ensure_ascii=False); self._status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args); node = PersonFollowerNode(); executor = MultiThreadedExecutor(); executor.add_node(node)
    try: executor.spin()
    except KeyboardInterrupt: pass
    finally:
        node._stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

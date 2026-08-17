#!/usr/bin/env python3
"""ROS-independent person tracking and depth-arc planning primitives."""

import math
from dataclasses import dataclass, field

try:
    import cv2
except ImportError:  # Geometry/tracking tests remain runnable without OpenCV.
    cv2 = None
import numpy as np


def iou(a, b):
    """Intersection over union for xyxy boxes."""
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    return inter / max(area_a + area_b - inter, 1e-6)


def filter_body_detections(detections, image_shape, score_min=0.20,
                           min_height_ratio=0.12, nms_iou=0.55):
    """Validate, clip and NMS full-body xyxy detections.

    Entries are dicts containing ``bbox`` and ``score``. The stable input index
    is the final tie-break, making output deterministic across Python versions.
    """
    height, width = image_shape[:2]
    valid = []
    for index, item in enumerate(detections):
        try:
            box = np.asarray(item['bbox'], dtype=np.float32).reshape(4)
            score = float(item['score'])
        except (KeyError, TypeError, ValueError):
            continue
        if not np.all(np.isfinite(box)) or not math.isfinite(score) or score < score_min:
            continue
        x1, y1 = max(0.0, float(box[0])), max(0.0, float(box[1]))
        x2, y2 = min(float(width), float(box[2])), min(float(height), float(box[3]))
        bw, bh = x2 - x1, y2 - y1
        if bw < 8 or bh < max(12, height * min_height_ratio):
            continue
        aspect = bw / max(bh, 1.0)
        if aspect < 0.12 or aspect > 1.35:
            continue
        copy = dict(item)
        copy['bbox'] = np.array([x1, y1, x2, y2], dtype=np.float32)
        copy['_index'] = index
        valid.append(copy)
    valid.sort(key=lambda d: (-d['score'], d['_index']))
    kept = []
    for item in valid:
        if all(iou(item['bbox'], other['bbox']) <= nms_iou for other in kept):
            item.pop('_index', None)
            kept.append(item)
    return kept


def limit_detections(detections, maximum=8, anchor_bbox=None):
    """Bound association work while retaining likely bound-target neighbours."""
    maximum = max(1, int(maximum))
    if len(detections) <= maximum:
        return list(detections)
    ranked = []
    for index, item in enumerate(detections):
        overlap = iou(anchor_bbox, item['bbox']) if anchor_bbox is not None else 0.0
        # Anchor overlap is authoritative, then detector confidence and input order.
        ranked.append((-overlap, -float(item.get('score', 0.0)), index, item))
    ranked.sort(key=lambda value: value[:3])
    return [value[3] for value in ranked[:maximum]]


def appearance_descriptor(image, bbox):
    """Compact illumination-tolerant HSV/edge descriptor for a body crop."""
    if image is None or image.size == 0 or cv2 is None:
        return None
    h, w = image.shape[:2]
    x1, y1, x2, y2 = [int(round(v)) for v in bbox]
    x1, y1, x2, y2 = max(0, x1), max(0, y1), min(w, x2), min(h, y2)
    crop = image[y1:y2, x1:x2]
    if crop.shape[0] < 12 or crop.shape[1] < 6:
        return None
    # Drop background-prone edges and split torso/legs to retain layout.
    margin = max(1, crop.shape[1] // 8)
    crop = crop[:, margin:-margin] if crop.shape[1] > 2 * margin else crop
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    parts = (hsv[:hsv.shape[0] // 2], hsv[hsv.shape[0] // 2:])
    values = []
    for part in parts:
        hist = cv2.calcHist([part], [0, 1], None, [12, 8], [0, 180, 0, 256]).ravel()
        hist /= max(float(np.linalg.norm(hist)), 1e-6)
        values.append(hist)
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    gray = cv2.resize(gray, (8, 16), interpolation=cv2.INTER_AREA).astype(np.float32)
    gray = (gray - gray.mean()) / max(float(gray.std()), 8.0)
    descriptor = np.concatenate(values + [gray.ravel() * 0.08]).astype(np.float32)
    descriptor /= max(float(np.linalg.norm(descriptor)), 1e-6)
    return descriptor


def cosine_similarity(a, b):
    if a is None or b is None or a.shape != b.shape:
        return 0.0
    return float(np.clip(np.dot(a, b), -1.0, 1.0))


def deterministic_assignment(cost, maximum):
    """Globally optimal gated assignment without SciPy.

    The objective is maximum cardinality, then minimum total cost, then the
    lexicographically smallest tuple of pairs. Person counts are small, so a
    row-wise bitmask DP is preferable to a greedy approximation.
    """
    cost = np.asarray(cost, dtype=np.float64)
    if cost.ndim != 2 or cost.size == 0:
        return []
    rows, cols = cost.shape
    states = {0: (0, 0.0, ())}  # mask -> (cardinality, total, pairs)
    for row in range(rows):
        updated = dict(states)  # this row may remain unmatched
        for mask, (count, total, pairs) in states.items():
            for col in range(cols):
                value = float(cost[row, col])
                if mask & (1 << col) or not math.isfinite(value) or value > maximum:
                    continue
                candidate = (count + 1, total + value, pairs + ((row, col),))
                new_mask = mask | (1 << col)
                previous = updated.get(new_mask)
                if (previous is None or candidate[0] > previous[0] or
                        (candidate[0] == previous[0] and
                         (round(candidate[1], 12), candidate[2]) <
                         (round(previous[1], 12), previous[2]))):
                    updated[new_mask] = candidate
        states = updated
    best = max(states.values(), key=lambda item: (
        item[0], -round(item[1], 12), tuple((-r, -c) for r, c in item[2])))
    return list(best[2])


@dataclass
class Track:
    track_id: int
    mean: np.ndarray
    covariance: np.ndarray
    score: float
    descriptor: np.ndarray = None
    hits: int = 1
    age: int = 1
    missed: int = 0
    confirmed: bool = False
    distance: float = None
    distance_velocity: float = 0.0
    last_seen: float = 0.0
    depth_history: list = field(default_factory=list)

    @property
    def bbox(self):
        cx, cy, width, height = self.mean[:4]
        return np.array([cx-width/2, cy-height/2, cx+width/2, cy+height/2], dtype=np.float32)


class MultiPersonTracker:
    """Constant-velocity Kalman multi-tracker with ByteTrack-style stages."""

    def __init__(self, high_score=0.55, low_score=0.20, confirm_hits=3,
                 max_missed=12, match_iou=0.15, max_association=8):
        self.high_score = high_score
        self.low_score = low_score
        self.confirm_hits = confirm_hits
        self.max_missed = max_missed
        self.match_iou = match_iou
        self.max_association = max(1, int(max_association))
        self.tracks = []
        self._next_id = 1

    def reset(self):
        self.tracks = []
        self._next_id = 1

    @staticmethod
    def _measurement(box):
        return np.array([(box[0]+box[2])/2, (box[1]+box[3])/2,
                         box[2]-box[0], box[3]-box[1]], dtype=np.float64)

    def _predict(self, track, dt):
        dt = max(0.01, min(0.5, float(dt)))
        transition = np.eye(8); transition[:4, 4:] = np.eye(4) * dt
        process = np.diag([2, 2, 3, 3, 15, 15, 20, 20]) * dt
        track.mean = transition @ track.mean
        track.covariance = transition @ track.covariance @ transition.T + process
        track.age += 1; track.missed += 1

    @staticmethod
    def _update(track, detection, now):
        measurement = MultiPersonTracker._measurement(detection['bbox'])
        observe = np.zeros((4, 8)); observe[:4, :4] = np.eye(4)
        noise = np.diag([4, 4, 9, 9])
        innovation = measurement - observe @ track.mean
        covariance = observe @ track.covariance @ observe.T + noise
        gain = track.covariance @ observe.T @ np.linalg.inv(covariance)
        track.mean += gain @ innovation
        track.covariance = (np.eye(8) - gain @ observe) @ track.covariance
        track.score = float(detection['score'])
        desc = detection.get('descriptor')
        if desc is not None:
            if track.descriptor is None:
                track.descriptor = desc.copy()
            else:
                track.descriptor = 0.9 * track.descriptor + 0.1 * desc
                track.descriptor /= max(float(np.linalg.norm(track.descriptor)), 1e-6)
        previous_distance, previous_seen = track.distance, track.last_seen
        distance = detection.get('distance')
        if distance is not None:
            if previous_distance is not None and now > previous_seen:
                observed_velocity = (distance-previous_distance)/max(now-previous_seen, 1e-3)
                track.distance_velocity = 0.7*track.distance_velocity + 0.3*observed_velocity
            track.distance = distance
            track.depth_history.append((now, float(distance)))
            track.depth_history = track.depth_history[-12:]
        track.hits += 1; track.missed = 0; track.last_seen = now

    def _cost(self, tracks, detections, use_appearance):
        matrix = np.full((len(tracks), len(detections)), np.inf)
        for row, track in enumerate(tracks):
            for col, detection in enumerate(detections):
                overlap = iou(track.bbox, detection['bbox'])
                similarity = cosine_similarity(track.descriptor, detection.get('descriptor'))
                measurement = self._measurement(detection['bbox'])
                innovation = measurement-track.mean[:4]
                innovation_scale = np.sqrt(np.maximum(np.diag(track.covariance)[:4], 1.0))
                motion = float(np.linalg.norm(innovation[:2]/innovation_scale[:2]))
                depth = detection.get('distance')
                predicted_depth = (track.distance + track.distance_velocity*
                                   max(0.0, detection.get('timestamp', track.last_seen)-track.last_seen)
                                   if track.distance is not None else None)
                depth_gap = (abs(depth-predicted_depth) if depth is not None and
                             predicted_depth is not None else 0.0)
                # Hard gates: appearance is mandatory whenever both sides have
                # a descriptor, even at high IoU (crossing people can overlap).
                appearance_conflict = (use_appearance and track.descriptor is not None and
                                       detection.get('descriptor') is not None and
                                       similarity < 0.55)
                if (appearance_conflict or motion > 5.0 or depth_gap > 0.75 or
                        (overlap < self.match_iou and
                         (not use_appearance or similarity < 0.72))):
                    continue
                matrix[row, col] = 0.45*(1.0-overlap) + 0.25*min(motion/5.0, 1.0)
                matrix[row, col] += 0.15*min(depth_gap/0.75, 1.0)
                if use_appearance and track.descriptor is not None:
                    matrix[row, col] += 0.15*(1.0-similarity)
        return matrix

    def update(self, detections, now, dt, anchor_bbox=None):
        detections = limit_detections(detections, self.max_association, anchor_bbox)
        for detection in detections:
            detection['timestamp'] = now
        for track in self.tracks:
            self._predict(track, dt)
        high = [d for d in detections if d['score'] >= self.high_score]
        low = [d for d in detections if self.low_score <= d['score'] < self.high_score]
        # Only the bounded active set enters exponential assignment. Old stale
        # tracks remain for expiry but cannot make the DP unbounded.
        active_indices = sorted(
            range(len(self.tracks)),
            key=lambda index: (self.tracks[index].missed,
                               -self.tracks[index].score,
                               self.tracks[index].track_id))[:self.max_association]
        active_tracks = [self.tracks[index] for index in active_indices]
        unmatched = list(active_indices)
        matched_high = set()
        if high and active_tracks:
            pairs = deterministic_assignment(self._cost(active_tracks, high, True), 0.82)
            for active_row, col in pairs:
                row = active_indices[active_row]
                self._update(self.tracks[row], high[col], now)
                unmatched.remove(row); matched_high.add(col)
        matched_low = set()
        if low and unmatched:
            subset = [self.tracks[index] for index in unmatched]
            pairs = deterministic_assignment(self._cost(subset, low, False), 0.85)
            for subrow, col in pairs:
                row = unmatched[subrow]
                self._update(self.tracks[row], low[col], now)
                matched_low.add(col)
            unmatched = [row for row in unmatched if self.tracks[row].missed > 0]
        for col, detection in enumerate(high):
            if col in matched_high:
                continue
            measurement = self._measurement(detection['bbox'])
            mean = np.r_[measurement, np.zeros(4)]
            track = Track(self._next_id, mean, np.diag([10, 10, 20, 20, 100, 100, 100, 100]),
                          float(detection['score']), detection.get('descriptor'),
                          distance=detection.get('distance'), last_seen=now,
                          depth_history=([(now, float(detection['distance']))]
                                         if detection.get('distance') is not None else []))
            self._next_id += 1; self.tracks.append(track)
        for track in self.tracks:
            track.confirmed = track.confirmed or track.hits >= self.confirm_hits
        self.tracks = [track for track in self.tracks if track.missed <= self.max_missed]
        self.tracks.sort(key=lambda track: track.track_id)
        return self.tracks

    def get(self, track_id):
        return next((track for track in self.tracks if track.track_id == track_id), None)


def depth_at_bbox(depth, bbox, unit_scale=0.001, minimum_samples=12):
    """Robust registered-depth range from the central body region."""
    if depth is None:
        return None
    h, w = depth.shape[:2]
    x1, y1, x2, y2 = bbox
    x1 = int(max(0, x1 + (x2-x1)*0.30)); x2 = int(min(w, x2 - (x2-x1)*0.30))
    y1 = int(max(0, y1 + (y2-y1)*0.20)); y2 = int(min(h, y2 - (y2-y1)*0.25))
    values = np.asarray(depth[y1:y2, x1:x2], dtype=np.float32).ravel() * unit_scale
    values = values[np.isfinite(values) & (values >= 0.25) & (values <= 4.0)]
    return float(np.median(values)) if values.size >= minimum_samples else None


def depth_to_obstacle_points(depth, intrinsics, unit_scale=0.001, stride=8,
                             target_bbox=None, min_depth=0.20, max_depth=2.5,
                             camera_height=0.32, camera_pitch=0.0,
                             obstacle_height=0.55):
    """Deproject registered Astra depth into forward/lateral ground-plane points."""
    if depth is None or intrinsics is None:
        return np.empty((0, 2), dtype=np.float32)
    fx, fy, cx, cy = intrinsics
    if fx <= 0 or fy <= 0:
        return np.empty((0, 2), dtype=np.float32)
    rows = np.arange(0, depth.shape[0], stride)
    cols = np.arange(0, depth.shape[1], stride)
    uu, vv = np.meshgrid(cols, rows)
    z = np.asarray(depth[::stride, ::stride], dtype=np.float32) * unit_scale
    valid = np.isfinite(z) & (z >= min_depth) & (z <= max_depth)
    if target_bbox is not None:
        # Kept for API compatibility. The target is deliberately not removed:
        # a followed person is still a collision obstacle.
        pass
    lateral = (uu - cx) * z / fx
    camera_down = (vv - cy) * z / fy
    cp, sp = math.cos(camera_pitch), math.sin(camera_pitch)
    forward = cp*z - sp*camera_down
    down = sp*z + cp*camera_down
    height_above_ground = camera_height-down
    # Retain points intersecting the vehicle's collision-height envelope. This
    # removes the floor via calibrated camera pose rather than image-row guesses.
    valid &= (height_above_ground >= 0.03) & (height_above_ground <= obstacle_height)
    return np.column_stack((forward[valid], -lateral[valid])).astype(np.float32)


class ThreeArcPlanner:
    """Evaluate only left, straight and right forward Ackermann arcs."""

    def __init__(self, wheelbase=0.1433, max_steer=math.radians(30),
                 front=0.18, rear=0.16, half_width=0.14, stop_clearance=0.10):
        self.wheelbase = wheelbase; self.max_steer = max_steer
        self.front = front; self.rear = rear; self.half_width = half_width
        self.stop_clearance = stop_clearance

    def _pose(self, distance, steer):
        curvature = math.tan(steer) / max(self.wheelbase, 1e-4)
        if abs(curvature) < 1e-6:
            return distance, 0.0, 0.0
        yaw = distance * curvature
        return math.sin(yaw)/curvature, (1-math.cos(yaw))/curvature, yaw

    def clearance(self, points, steer, horizon):
        # A missing frame and an empty projected obstacle set are both unsafe
        # for autonomous following. The latter can be caused by a depth-unit,
        # camera alignment or projection failure, so it must not be treated as
        # an infinitely clear trajectory.
        if points is None or len(points) == 0:
            return None
        minimum = float('inf')
        steps = max(6, int(horizon / 0.04))
        for step in range(1, steps + 1):
            x, y, yaw = self._pose(horizon * step / steps, steer)
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = points[:, 0] - x, points[:, 1] - y
            local_x, local_y = c*dx + s*dy, -s*dx + c*dy
            gap_x = np.maximum.reduce((local_x-self.front, -self.rear-local_x,
                                       np.zeros_like(local_x)))
            gap_y = np.maximum(np.abs(local_y)-self.half_width, 0.0)
            distance = np.hypot(gap_x, gap_y)
            minimum = min(minimum, float(distance.min()))
            if minimum < self.stop_clearance:
                return None
        return minimum

    def choose(self, points, desired_steer, horizon):
        choices = (-self.max_steer, 0.0, self.max_steer)
        ranked = []
        for order, steer in enumerate(choices):
            clearance = self.clearance(points, steer, horizon)
            if clearance is None:
                continue
            capped = min(clearance, 1.0)
            score = 2.0*capped - 0.9*abs(steer-desired_steer) - 0.08*abs(steer)
            ranked.append((-score, order, steer, clearance))
        if not ranked:
            return None
        _, _, steer, clearance = min(ranked)
        return steer, clearance

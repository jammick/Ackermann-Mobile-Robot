import math
import unittest

import numpy as np

import person_tracking_core as tracking_core
from person_tracking_core import (
    MultiPersonTracker, ThreeArcPlanner, appearance_descriptor,
    depth_at_bbox, deterministic_assignment, filter_body_detections,
    limit_detections,
)


class TrackingCoreTest(unittest.TestCase):
    def test_body_filter_clips_and_nms_is_deterministic(self):
        detections = [
            {'bbox': [-2, 4, 42, 96], 'score': .80},
            {'bbox': [0, 5, 41, 95], 'score': .90},
            {'bbox': [70, 70, 74, 76], 'score': .99},
            {'bbox': [60, 10, 95, 98], 'score': .70},
        ]
        kept = filter_body_detections(detections, (100, 100), .2, .12, .5)
        self.assertEqual(len(kept), 2)
        self.assertEqual([item['score'] for item in kept], [.9, .7])
        np.testing.assert_array_equal(kept[0]['bbox'], [0, 5, 41, 95])

    def test_assignment_has_stable_tie_break(self):
        cost = np.array([[.1, .1], [.1, .1]])
        self.assertEqual(deterministic_assignment(cost, .2), [(0, 0), (1, 1)])

    def test_detection_limit_keeps_anchor_neighbour(self):
        detections = [{'bbox': np.array([i*10, 0, i*10+8, 50], np.float32),
                       'score': .99-i*.01} for i in range(12)]
        anchor = np.array([100, 0, 108, 50], np.float32)
        limited = limit_detections(detections, 8, anchor)
        self.assertEqual(len(limited), 8)
        self.assertTrue(any(np.array_equal(item['bbox'], anchor) for item in limited))

    def test_high_iou_appearance_conflict_is_rejected(self):
        tracker = MultiPersonTracker(confirm_hits=1)
        first = {'bbox': np.array([10, 10, 40, 90], np.float32), 'score': .9,
                 'descriptor': np.array([1., 0.], np.float32), 'distance': 1.2}
        tracker.update([first], 0.0, .1)
        conflict = {'bbox': np.array([10, 10, 40, 90], np.float32), 'score': .9,
                    'descriptor': np.array([0., 1.], np.float32), 'distance': 1.2}
        tracker.update([conflict], .1, .1)
        self.assertEqual(tracker.get(1).missed, 1)
        self.assertEqual(len(tracker.tracks), 2)

    def test_assignment_beats_greedy_failure(self):
        cost = np.array([[1.0, 2.0], [1.1, 100.0]])
        self.assertEqual(deterministic_assignment(cost, 100.0), [(0, 1), (1, 0)])

    @unittest.skipUnless(tracking_core.cv2 is not None,
                         'OpenCV is not installed locally')
    def test_template_descriptor_separates_colours(self):
        red = np.zeros((100, 50, 3), np.uint8); red[:] = (0, 0, 255)
        blue = np.zeros_like(red); blue[:] = (255, 0, 0)
        red_a = appearance_descriptor(red, [0, 0, 50, 100])
        red_b = appearance_descriptor(red.copy(), [0, 0, 50, 100])
        blue_a = appearance_descriptor(blue, [0, 0, 50, 100])
        self.assertGreater(float(np.dot(red_a, red_b)), .99)
        self.assertLess(float(np.dot(red_a, blue_a)), .8)

    def test_tracker_keeps_ids_when_detection_order_changes(self):
        tracker = MultiPersonTracker(confirm_hits=2)
        def det(box, colour):
            image = np.zeros((100, 100, 3), np.uint8); image[:] = colour
            return {'bbox': np.array(box, np.float32), 'score': .9,
                    'descriptor': appearance_descriptor(image, box), 'distance': 1.2}
        tracks = tracker.update([det([10, 10, 30, 90], (0, 0, 255)),
                                 det([60, 10, 80, 90], (255, 0, 0))], 0.0, .1)
        ids = [track.track_id for track in tracks]
        tracker.update([det([58, 10, 78, 90], (255, 0, 0)),
                        det([12, 10, 32, 90], (0, 0, 255))], .1, .1)
        self.assertEqual([track.track_id for track in tracker.tracks], ids)
        self.assertTrue(all(track.confirmed for track in tracker.tracks))

    def test_depth_uses_body_centre_median(self):
        depth = np.full((100, 100), 1500, np.uint16)
        depth[:10] = 0
        self.assertAlmostEqual(depth_at_bbox(depth, [10, 0, 90, 100]), 1.5, places=6)

    def test_empty_depth_points_are_unknown_and_blocked(self):
        planner = ThreeArcPlanner()
        self.assertIsNone(planner.clearance(np.empty((0, 2)), 0.0, .5))
        self.assertIsNone(planner.choose(np.empty((0, 2)), 0.0, .5))

    def test_planner_uses_only_three_arcs_and_blocks_straight(self):
        planner = ThreeArcPlanner(stop_clearance=.08)
        points = np.array([[.50, 0.0]], np.float32)
        chosen = planner.choose(points, 0.0, .5)
        self.assertIsNotNone(chosen)
        self.assertIn(chosen[0], (-planner.max_steer, planner.max_steer))
        all_blocked = np.array([[.30, y] for y in np.linspace(-.45, .45, 19)], np.float32)
        self.assertIsNone(planner.choose(all_blocked, 0.0, .5))


if __name__ == '__main__':
    unittest.main()

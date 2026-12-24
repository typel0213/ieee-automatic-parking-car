import unittest
from pathlib import Path

import cv2 as cv
import numpy as np

from camera_code.lane_and_parking_detection import getError


def lane_frame(offset=0, color=(20, 20, 20)):
    frame = np.full((360, 640, 3), 185, dtype=np.uint8)
    cv.line(frame, (230 + offset, 0), (110 + offset, 359), color, 18)
    cv.line(frame, (410 + offset, 0), (530 + offset, 359), color, 12)
    return frame


class LaneDetectionTests(unittest.TestCase):
    def test_green_tape_visible_only_at_top_of_view(self):
        frame = np.full((360, 640, 3), 185, np.uint8)
        for x in (140, 460):
            cv.line(frame, (x, 0), (x, 50), (29, 75, 44), 12)
        offset, parking, turn, overlay = getError(frame, returnOverlay=True)
        self.assertAlmostEqual(offset, -20, delta=1)
        self.assertFalse(parking or turn)
        # The status label shouldn't paint over the whole top of the image.
        np.testing.assert_array_equal(overlay[0, 0], frame[0, 0])

    def test_green_tape_at_edges_and_near_center_beats_dark_seams(self):
        for left, right, thickness in ((0, 639, 16), (150, 332, 10), (110, 530, 96)):
            with self.subTest(left=left, right=right):
                frame = np.full((360, 640, 3), 185, np.uint8)
                for x in (left, right):
                    cv.line(frame, (x, 0), (x, 359), (29, 75, 44), thickness)
                for x in (200, 410):
                    cv.line(frame, (x, 0), (x, 359), (10, 10, 10), 6)
                self.assertAlmostEqual(getError(frame)[0], (left + right - 640) / 2, delta=1)

    def test_blue_parking_tape_at_top_right_corner(self):
        frame = lane_frame(color=(29, 75, 44))
        cv.rectangle(frame, (500, 0), (639, 8), (255, 0, 0), -1)
        self.assertEqual(getError(frame)[1:], (True, False))
        self.assertEqual(getError(frame, turn_line=0.02)[1:], (True, True))

    def test_bottom_edge_can_trigger_turn(self):
        frame = lane_frame(color=(29, 75, 44))
        frame[:300] = 185
        cv.rectangle(frame, (545, 350), (639, 359), (255, 0, 0), -1)
        self.assertEqual(getError(frame, turn_line=0.999)[1:], (True, True))

    def test_green_lanes_exit_both_sides_before_bottom_of_frame(self):
        # Approximate the IMX708 view with the blue parking strip in the distance.
        frame = np.full((360, 640, 3), 185, np.uint8)
        cv.line(frame, (230, 66), (-60, 270), (39, 78, 51), 21)
        cv.line(frame, (357, 61), (700, 250), (29, 75, 44), 22)
        cv.line(frame, (468, 97), (639, 91), (92, 52, 42), 5)
        offset, parking, turn = getError(frame)
        self.assertAlmostEqual(offset, -14, delta=3)
        self.assertEqual((parking, turn), (True, False))

    def test_green_lanes_take_priority_over_dark_floor_seams(self):
        # The lighter green is the same brightness as the floor in grayscale.
        for color in ((12, 30, 18), (29, 75, 44), (85, 230, 135), (0, 255, 0)):
            with self.subTest(color=color):
                frame = lane_frame(offset=30, color=color)
                cv.line(frame, (40, 0), (40, 359), (10, 10, 10), 6)
                cv.line(frame, (570, 0), (570, 359), (10, 10, 10), 6)
                offset, parking, turn = getError(frame)
                self.assertAlmostEqual(offset, 30, delta=3)
                self.assertFalse(parking or turn)

    def test_single_green_boundary_does_not_pair_with_dark_seam(self):
        frame = np.full((360, 640, 3), 185, np.uint8)
        cv.line(frame, (130, 0), (130, 359), (29, 75, 44), 16)
        cv.line(frame, (520, 0), (520, 359), (10, 10, 10), 6)
        self.assertIsNone(getError(frame))

    def test_saved_right_lane_failure(self):
        # The original diagnostic put the threshold mask next to the camera view.
        path = Path(__file__).parent / "fixtures" / "lane_failure_debug.jpg"
        diagnostic = cv.imread(str(path))
        camera = diagnostic[:, :diagnostic.shape[1] // 2]
        offset, parking, turn = getError(camera)
        self.assertAlmostEqual(offset, 63, delta=4)
        self.assertFalse(parking or turn)

    def test_offset_is_positive_to_the_right(self):
        for expected in (-45, 0, 45):
            with self.subTest(offset=expected):
                offset, parking, turn = getError(lane_frame(expected))
                self.assertAlmostEqual(offset, expected, delta=3)
                self.assertEqual((parking, turn), (False, False))

    def test_faint_right_boundary_on_unevenly_lit_floor(self):
        # Approximate the wide black tape and faint narrow line in the camera sample.
        gray = np.tile(np.linspace(190, 128, 640, dtype=np.uint8), (360, 1))
        tape = np.array([[245, 0], [271, 0], [150, 359], [90, 359]], np.int32)
        cv.fillConvexPoly(gray, tape, 20)
        contrast = np.zeros_like(gray)
        cv.line(contrast, (510, 0), (648, 359), 22, 6)
        gray = cv.GaussianBlur(gray - contrast, (5, 5), 0)
        frame = cv.cvtColor(gray, cv.COLOR_GRAY2BGR)
        self.assertAlmostEqual(getError(frame)[0], 64, delta=5)

    def test_lower_half_alone_can_support_lane(self):
        frame = lane_frame(-20)
        frame[:180] = 185
        self.assertAlmostEqual(getError(frame)[0], -20, delta=3)

    def test_center_seam_does_not_replace_broken_right_stripe(self):
        frame = lane_frame()
        frame[155:196, 400:] = 185
        cv.line(frame, (320, 0), (320, 359), (140, 140, 140), 2)
        self.assertAlmostEqual(getError(frame)[0], 0, delta=3)

    def test_reflective_tape_and_offset_floor_seam(self):
        frame = np.full((360, 640, 3), 175, np.uint8)
        # The left tape catches a window reflection between two dark sections.
        cv.line(frame, (185, 76), (0, 204), (55, 55, 55), 9)
        cv.line(frame, (156, 96), (55, 166), (235, 235, 235), 10)
        cv.line(frame, (410, 100), (639, 201), (25, 25, 25), 11)
        cv.line(frame, (260, 70), (163, 359), (150, 150, 150), 3)
        offset, _, _ = getError(frame)
        self.assertAlmostEqual(offset, -37, delta=4)

    def test_no_lane_from_noise_or_one_stripe(self):
        blank = np.full((360, 640, 3), 185, dtype=np.uint8)
        rng = np.random.default_rng(42)
        noise = rng.integers(155, 215, blank.shape, dtype=np.uint8)
        stripe = cv.line(blank.copy(), (250, 0), (390, 359), (20, 20, 20), 16)
        static = rng.integers(0, 255, blank.shape, dtype=np.uint8)
        for name, frame in (("blank", blank), ("noise", noise), ("static", static),
                            ("stripe", stripe)):
            with self.subTest(scene=name):
                self.assertIsNone(getError(frame))

    def test_parking_requires_blue_outside_right_boundary(self):
        frame = lane_frame()
        cv.rectangle(frame, (10, 220), (75, 300), (255, 0, 0), -1)
        cv.rectangle(frame, (270, 220), (370, 300), (255, 0, 0), -1)
        cv.rectangle(frame, (555, 220), (620, 300), (0, 0, 255), -1)
        self.assertEqual(getError(frame)[1:], (False, False))

    def test_turn_at_70_percent_and_overlay_leaves_camera_frame_untouched(self):
        for bottom, should_turn in ((230, False), (252, True)):
            with self.subTest(bottom=bottom):
                frame = lane_frame()
                cv.rectangle(frame, (555, 165), (620, bottom), (255, 0, 0), -1)
                raw = frame.copy()
                offset, parking, turn, overlay = getError(frame, returnOverlay=True)
                self.assertEqual((parking, turn), (True, should_turn))
                self.assertAlmostEqual(offset, 0, delta=3)
                np.testing.assert_array_equal(frame, raw)
                self.assertEqual(frame.shape, overlay.shape)
                self.assertFalse(np.array_equal(frame, overlay))

    def test_thin_blue_tape_and_adjustable_turn_line(self):
        frame = lane_frame()
        cv.line(frame, (490, 145), (610, 138), (105, 55, 55), 3)
        self.assertEqual(getError(frame)[1:], (True, False))
        self.assertEqual(getError(frame, turn_line=0.4)[1:], (True, True))

"""Deterministic camera-only replays: no GPIO, motor socket or wall-clock sleeps."""

import json
from pathlib import Path
import socket
import subprocess
import tempfile
import unittest

import cv2 as cv
import numpy as np

from camera_code.cam_socket import CameraSession, read_state
from camera_code.parking_approach import Marker, ParkingTracker
from camera_code.settings import ApproachConfig, load_settings


def stripe(t):
    # Flat floor, horizon at -10%, fixed speed. The virtual 70% row is
    # reached when 3.6 - 2*t = 1/0.8, i.e. t = 1.175 s.
    row = -0.1 + 1 / (3.6 - 2 * t)
    return Marker(0.65 + 0.7 * row, row)


def approach(**settings):
    tracker = ParkingTracker(ApproachConfig(use_second_line=False, **settings))
    for i in range(13):
        tracker.update(i / 20, [stripe(i / 20)], -0.1, 0)
    return tracker


def lane_image(t, blue=True):
    frame = np.full((360, 640, 3), 185, np.uint8)
    cv.line(frame, (262, 0), (-320, 359), (28, 76, 35), 15)
    cv.line(frame, (378, 0), (960, 359), (28, 76, 35), 15)
    if blue:
        point = stripe(t)
        row = round(point.row * 360) - 2
        cv.line(frame, (round(point.x * 640), row), (639, row), (255, 0, 0), 4)
    return frame


class ApproachTests(unittest.TestCase):
    def test_confirmation_requires_distinct_consistent_frames(self):
        tracker = ParkingTracker()
        a, b = Marker(.75, .25), Marker(.95, .55)
        for i, markers in enumerate(([a], [a], [], [b], [a], [a], [a])):
            tracker.update(i / 20, markers, None, 0)
            self.assertFalse(tracker.remembered)
        tracker.update(.30, [a], None, 0)  # same timestamp is not a new frame
        self.assertFalse(tracker.remembered)
        for i in range(7, 10):
            tracker.update(i / 20, [a], None, 0)
        self.assertTrue(tracker.remembered)
        tracker.update(.50, [Marker(.75, .25, 1)], None, 0)
        self.assertEqual(tracker.orientation, -1)
        self.assertEqual(tracker.state, "OCCLUDED")
        self.assertFalse(tracker.turn)

    def test_visible_turn_requires_progress_and_sustained_crossing(self):
        tracker = ParkingTracker(ApproachConfig(use_second_line=False, turn_line=.45))
        for i, row in enumerate((.32, .34, .36, .39, .42, .45, .44, .46)):
            tracker.update(i / 20, [Marker(.82, row)], None, 0)
            self.assertFalse(tracker.turn)
        tracker.update(.40, [Marker(.82, .47)], None, 0)
        self.assertTrue(tracker.turn)
        self.assertEqual(tracker.source, "visible")

    def test_predicts_crossing_only_after_trusted_motion_and_a_blind_interval(self):
        tracker = approach()
        self.assertAlmostEqual(tracker.deadline, 1.175)
        for i in range(13, 24):
            # A second, more distant stripe must not replace the tracked one.
            tracker.update(i / 20, [Marker(.72, .14)], -.1, .02)
            self.assertEqual(tracker.state, "PREDICTING")
            self.assertIsNone(tracker.current)
            self.assertEqual(tracker.orientation, -1)
        tracker.update(1.2, [], -.1, 0)
        self.assertEqual(tracker.source, "predicted")
        self.assertTrue(tracker.turn)

    def test_reacquisition_cancels_a_pending_deadline(self):
        tracker = approach()
        tracker.update(.65, [], -.1, 0)
        for i in range(14, 26):
            tracker.update(i / 20, [stripe(.70)], -.1, 0)
        self.assertEqual(tracker.state, "APPROACHING")
        self.assertIsNone(tracker.deadline)

    def test_early_side_exit_with_a_second_visible_stripe(self):
        # Approximate the Pi view: horizon -11%, nearest stripe starts at
        # (80%, 13%) and falls below the width filter near (90%, 22%).
        session = CameraSession(True, approach=ApproachConfig(use_second_line=False))
        for i in range(26):
            t = i / 20
            frame = np.full((360, 640, 3), 185, np.uint8)
            cv.line(frame, (268, 0), (-256, 359), (28, 76, 35), 15)
            cv.line(frame, (389, 0), (959, 359), (28, 76, 35), 15)
            for distance in (4.15, 6.6):
                scale = 1 / (distance - 2.4 * t)
                x = round(640 * (.509 + 1.2 * scale))
                y = round(360 * (scale - .111)) - 2
                if x < 640:
                    cv.line(frame, (x, y), (639, y - 12), (255, 0, 0), 3)
            _, _, status = session.process(frame, t)
            if 11 <= i < 25:
                self.assertTrue(status["visible"])  # farther stripe
                self.assertIsNone(status["row"])  # tracked stripe is gone
                self.assertLess(status["last_row"], .25)
                self.assertEqual(status["state"], "PREDICTING")
            # The 70% row is reached at (4.15 - 1/.811) / 2.4 = 1.215 s.
            self.assertEqual(status["turn"], i == 25)
        self.assertEqual(status["source"], "predicted")

    def test_trailing_stripe_cannot_steal_the_deadline(self):
        tracker = approach()
        for i in range(13, 25):
            tracker.update(i / 20, [stripe(i / 20 - .35)], -.1, 0)
            self.assertIsNone(tracker.current)
        self.assertTrue(tracker.turn)

    def test_reappearing_near_projected_position_cancels_after_longer_gap(self):
        tracker = approach()
        for i in range(13, 26):
            markers = [Marker(.86, .40)] if i >= 17 else []
            tracker.update(i / 20, markers, -.1, 0)
        self.assertEqual(tracker.state, "APPROACHING")
        self.assertIsNone(tracker.deadline)

    def test_stall_before_loss_disarms_an_earlier_good_estimate(self):
        tracker = approach()
        for i in range(13, 16):
            tracker.update(i / 20, [stripe(.6)], -.1, 0)
        tracker.update(.80, [], -.1, 0)
        self.assertEqual(tracker.state, "OCCLUDED")

    def test_measured_bias_changes_only_a_bounded_motion_prediction(self):
        tracker = approach(prediction_bias_s=.15)
        self.assertAlmostEqual(tracker.deadline, 1.325)
        for i in range(13, 27):
            tracker.update(i / 20, [], -.1, 0)
            self.assertFalse(tracker.turn)
        tracker.update(1.35, [], -.1, 0)
        self.assertTrue(tracker.turn)
        self.assertIsNone(approach(prediction_bias_s=.5).deadline)
        self.assertIsNone(approach(min_exit_row=.5, prediction_bias_s=.15).deadline)

    def test_fixed_horizon_still_rejects_camera_pitch_changes(self):
        tracker = approach(horizon=-.10)
        self.assertIsNotNone(tracker.deadline)
        tracker.update(.65, [], .10, 0)
        self.assertEqual(tracker.state, "STOPPED")

    def test_occlusion_without_motion_confidence_expires_stopped(self):
        for settings in (dict(prediction=False), dict(min_exit_row=.4),
                         dict(min_exit_x=.95), dict(max_blind_s=.4)):
            with self.subTest(settings=settings):
                tracker = approach(**settings)
                for i in range(13, 41):
                    tracker.update(i / 20, [], -.1, 0)
                    self.assertFalse(tracker.turn)
                self.assertEqual(tracker.state, "STOPPED")
                self.assertTrue(tracker.remembered)

    def test_stationary_marker_never_triggers_and_total_timeout_is_terminal(self):
        tracker = ParkingTracker(ApproachConfig(approach_timeout_s=1))
        for i in range(26):
            tracker.update(i / 20, [Marker(.9, .74)], -.1, 0)
            self.assertFalse(tracker.turn)
        self.assertEqual(tracker.reason, "Approach timeout")
        for i in range(13):
            tracker.update(2 + i / 20, [stripe(i / 20)], -.1, 0)
        self.assertEqual(tracker.state, "STOPPED")

    def test_invalid_or_unstable_geometry_never_arms_prediction(self):
        for horizon in (lambda i: None, lambda i: .2, lambda i: -.1 + .09 * (i % 2)):
            tracker = ParkingTracker(ApproachConfig(use_second_line=False))
            for i in range(13):
                tracker.update(i / 20, [stripe(i / 20)], horizon(i), 0)
            self.assertIsNone(tracker.deadline)
            self.assertTrue(tracker.remembered)

    def test_prediction_is_cancelled_by_lane_loss_change_gaps_or_late_frame(self):
        for t, horizon, offset in ((.65, -.1, None), (.65, -.1, .3),
                                   (.65, .2, 0), (.96, -.1, 0), (1.3, -.1, 0)):
            with self.subTest(time=t, horizon=horizon, offset=offset):
                tracker = approach()
                if t == 1.3:
                    for i in range(13, 23):
                        tracker.update(i / 20, [], -.1, 0)
                tracker.update(t, [], horizon, offset)
                self.assertEqual(tracker.state, "STOPPED")
                self.assertFalse(tracker.turn)

    def test_image_to_packet_and_rotation_acknowledgement(self):
        session = CameraSession(False, approach=ApproachConfig(use_second_line=False))
        for i in range(25):
            t = i / 20
            state = "TRACK_LANE" if i < 4 else "TRACK_PARKING"
            packet, overlay, status = session.process(lane_image(t, i <= 12), t, state)
            self.assertEqual(overlay.shape, (360, 640, 3))
            self.assertEqual(status["visible"], i <= 12)
            self.assertEqual(status["remembered"], i >= 3)
            self.assertEqual(status["turn"], i == 24)
            if i >= 3:
                self.assertEqual(packet.split(b",")[2:], [b"1", b"1", b"1" if i == 24 else b"0", b"-1\n"])
        self.assertEqual(status["source"], "predicted")
        for state in ("ROTATING", "PARKING_GUIDE", "COMPLETE"):
            packet, _, status = session.process(np.zeros_like(overlay), 1.3, state)
            self.assertFalse(status["turn"])
            self.assertEqual(status["state"], state)
            self.assertNotEqual(packet, b"STOP\n")

    def test_settings_override_and_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            path.write_text(json.dumps({"approach": {"confirm_frames": 6, "turn_line": .3},
                                        "vision": {"blue_low": [99, 100, 55]}}))
            vision, cfg = load_settings(path, .4)
            self.assertEqual((cfg.confirm_frames, cfg.pivot_row, cfg.turn_line), (6, .4, .3))
            path.write_text(json.dumps({"approach": {"use_second_line": False}}))
            self.assertEqual(load_settings(path, .4)[1].turn_line, .4)
            self.assertEqual(vision.blue_low, (99, 100, 55))
            self.assertTrue(CameraSession(True, vision, cfg).process(lane_image(0), 0)[2]["visible"])
        for settings in (dict(confirm_frames=1), dict(turn_line=1), dict(fit_span_s=2),
                         dict(use_second_line=1), dict(min_line_gap=.02), dict(pivot_row=.03),
                         dict(pivot_grace_s=-.1),
                         dict(prediction_bias_s=10),
                         dict(max_blind_s=2), dict(min_r2=float("nan"))):
            with self.assertRaises(ValueError):
                ApproachConfig(**settings)


class SecondLineTests(unittest.TestCase):
    def setUp(self):
        self.tracker = ParkingTracker()
        self.near = Marker(.91, .25)
        self.far = Marker(.69, .06)
        self.now = 0

    def step(self, *markers, ends=(.05, .03), offset=0):
        self.now += .05
        self.tracker.update(self.now, markers, -.14, offset, ends)

    def lock(self):
        for i in range(4):
            # Contour enumeration order should not affect stripe identity.
            self.step(*((self.near, self.far) if i % 2 else (self.far, self.near)))
        self.assertTrue(self.tracker.second_locked)
        self.assertEqual(self.tracker.current, self.far)

    def handoff(self):
        self.lock()
        for i in range(1, 9):
            self.step(Marker(.69 + .025 * i, .06 + .02 * i))
        self.assertEqual(self.tracker.state, "TRACKING_ENDS")
        self.assertFalse(self.tracker.turn)

    def test_only_a_consistent_same_side_pair_selects_second(self):
        for other in (Marker(.9, .23), Marker(.69, .06, 1), self.far, self.far,
                      self.far, self.near, self.far, self.far, self.far):
            self.step(self.near, other)
            self.assertFalse(self.tracker.second_locked)
        confirmed = self.tracker.confirmed_at
        self.step(self.near, self.far)
        self.assertTrue(self.tracker.second_locked)
        self.assertEqual(self.tracker.confirmed_at, confirmed)
        self.step(self.near)
        self.assertIsNone(self.tracker.current)
        self.assertEqual(self.tracker.state, "OCCLUDED")
        self.step(self.far)
        self.assertEqual(self.tracker.state, "TRACKING_SECOND")

    def test_no_first_stripe_turn_or_unpaired_replacement(self):
        for i in range(13):
            self.step(stripe(i / 20))
        self.assertIsNone(self.tracker.deadline)
        for _ in range(28):
            self.step(self.far, ends=(.18, .16))
            self.assertFalse(self.tracker.turn)
        self.assertEqual(self.tracker.state, "STOPPED")
        self.assertFalse(self.tracker.second_locked)

    def test_second_must_reach_exit_with_both_ends_already_in_view(self):
        self.lock()
        for i in range(1, 9):
            self.step(Marker(.69 + .025 * i, .06 + .02 * i), ends=(.02, 0))
        self.step(Marker(.90, .23))  # only one good overlap frame
        for _ in range(28):
            self.step(ends=(.18, .16))
            self.assertFalse(self.tracker.turn)
        self.assertEqual(self.tracker.state, "STOPPED")

    def test_sustained_pivot_crossing_after_blue_disappears(self):
        self.handoff()
        for row in (.06, .08, .10, .12, .14, .161, .165, .176, .168, .177):
            self.step(ends=(row + .01, row - .01))
            self.assertFalse(self.tracker.turn)
        self.step(ends=(.19, .17))
        self.assertTrue(self.tracker.turn)
        self.assertEqual(self.tracker.orientation, -1)
        self.assertEqual(self.tracker.source, "second stripe + lane ends")

    def test_lane_ends_stall_or_bad_measurements_stop_without_guessing(self):
        for ends in (None, (.05, .12), (.18, .16), (.05, .03)):
            with self.subTest(ends=ends):
                self.tracker = ParkingTracker()
                self.handoff()
                for _ in range(28):
                    self.step(ends=ends)
                    self.assertFalse(self.tracker.turn)
                self.assertEqual(self.tracker.state, "STOPPED")
                self.assertTrue(self.tracker.remembered)

    def test_off_center_at_pivot_cannot_turn(self):
        self.handoff()
        for row in (.06, .08, .10, .12, .14, .16, .176, .18):
            self.step(ends=(row, row), offset=.2)
        self.assertEqual(self.tracker.reason, "Off center at turn position")
        self.assertFalse(self.tracker.turn)

    def test_pivot_grace_requires_progress_and_expires(self):
        for moving, grace, expected in ((True, .5, "TURN_REQUESTED"),
                                        (True, 0, "STOPPED"), (False, .5, "STOPPED")):
            with self.subTest(moving=moving, grace=grace):
                self.tracker = ParkingTracker(ApproachConfig(approach_timeout_s=.73,
                                                             pivot_grace_s=grace))
                self.handoff()
                for row in (.06, .08, .10, .12, .14, .16, .165):
                    self.step(ends=(row, row))
                for _ in range(12):
                    row = .18 if moving else .165
                    self.step(ends=(row, row))
                self.assertEqual(self.tracker.state, expected)
                if not self.tracker.turn:
                    self.assertEqual(self.tracker.reason, "Approach timeout")


PEER = Path(__file__).resolve().parents[2] / "build" / "controllerTests"


@unittest.skipUnless(PEER.is_file(), "Build the hardware-free controllerTests peer first")
class LoopbackTests(unittest.TestCase):
    def replay(self, moving):
        # The test peer has no GPIO or motor code. It binds an ephemeral
        # loopback port, never the car's port, and exits at ROTATING or ERROR.
        session = CameraSession(False, approach=ApproachConfig(use_second_line=False))
        with subprocess.Popen([PEER, "--serve"], stdout=subprocess.PIPE) as peer:
            port = int(peer.stdout.readline())
            with socket.create_connection(("127.0.0.1", port), timeout=2) as client:
                state, buffer = "CONNECTED", b""
                def exchange(frame, t, expected=None):
                    nonlocal state, buffer
                    packet, _, _ = session.process(frame, t, state)
                    client.sendall(packet)
                    if expected:
                        state, buffer = read_state(client, state, buffer)
                        if state == "IDLE":
                            state, buffer = read_state(client, state, buffer)
                        self.assertEqual(state, expected)

                exchange(lane_image(0), -.05, "TRACK_LANE")
                for i in range(13):
                    exchange(lane_image(i / 20 if moving else 0), i / 20,
                             "TRACK_PARKING" if i == 3 else None)
                last = 24 if moving else 37  # predicted crossing vs. 1.25 s loss timeout
                for i in range(13, last + 1):
                    terminal = "ROTATING" if moving else "ERROR"
                    exchange(lane_image(0, False), i / 20, terminal if i == last else None)
                self.assertEqual(peer.wait(timeout=2), 0 if moving else 1)

    def test_projected_turn(self):
        self.replay(True)

    def test_unreliable_loss_stops(self):
        self.replay(False)

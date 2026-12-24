import unittest
from unittest.mock import Mock, patch

import cv2 as cv
import numpy as np

from camera_code import cam_socket


class CameraSetupTests(unittest.TestCase):
    def test_full_sensor_crop_and_steering_resolution(self):
        camera = Mock()
        camera.sensor_resolution = (4608, 2592)
        full = (0, 0, 4608, 2592)
        zoomed = (768, 432, 3072, 1728)
        camera.camera_controls = {"ScalerCrop": ((0, 0, 128, 128), full, zoomed)}
        camera.capture_metadata.return_value = {"ScalerCrop": full}
        with patch.object(cam_socket.time, "sleep"), patch("builtins.print") as output:
            cam_socket.start_camera(camera)
            output.assert_not_called()
            camera.create_video_configuration.assert_called_once_with(
                main={"size": (640, 360), "format": "RGB888"},
                sensor={"output_size": (2304, 1296), "bit_depth": 10},
            )
            camera.configure.assert_called_once_with(camera.create_video_configuration.return_value)
            camera.set_controls.assert_called_once_with({"ScalerCrop": full})
            camera.start.assert_called_once()

            camera.capture_metadata.return_value = {"ScalerCrop": zoomed}
            cam_socket.start_camera(camera)
            output.assert_called_once()
            self.assertIn("camera crop", output.call_args.args[0])


class CameraLoopTests(unittest.TestCase):
    def setUp(self):
        self.camera = Mock()
        self.feed = Mock()
        self.connect = self.enterContext(patch.object(cam_socket.socket, "create_connection"))
        self.connect.return_value.recv.side_effect = BlockingIOError
        self.blank = np.full((360, 640, 3), 185, np.uint8)
        self.track = self.blank.copy()
        cv.line(self.track, (170, 0), (170, 359), (29, 75, 44), 10)
        cv.line(self.track, (490, 0), (490, 359), (29, 75, 44), 10)
        cv.rectangle(self.track, (535, 185), (600, 260), (255, 0, 0), -1)

    def run_frames(self, *frames, preview_only=False):
        self.camera.capture_array.side_effect = [*frames, KeyboardInterrupt]
        with self.assertRaises(KeyboardInterrupt):
            cam_socket.run_camera(self.camera, self.feed, preview_only=preview_only)
        self.assertEqual(self.feed.publish.call_count, len(frames))

    def test_preview_never_connects_and_keeps_showing_lost_lane(self):
        self.run_frames(self.track, self.blank, preview_only=True)
        self.connect.assert_not_called()
        raw, overlay = self.feed.publish.call_args.args
        np.testing.assert_array_equal(raw, self.blank)
        self.assertFalse(np.array_equal(raw, overlay))
        np.testing.assert_array_equal(overlay[0, 0], raw[0, 0])

    def test_headless_drive_sends_guidance_without_rendering(self):
        self.camera.capture_array.side_effect = [self.track, KeyboardInterrupt]
        with patch.object(cam_socket.cam, "draw_overlay") as draw:
            with self.assertRaises(KeyboardInterrupt):
                cam_socket.run_camera(self.camera, preview_only=False)
        draw.assert_not_called()
        self.connect.return_value.sendall.assert_called_once_with(b"10.0000,0.0000,1,0,0,0\n")
        self.connect.return_value.close.assert_called_once()

    def test_single_line_is_visible_but_never_used_for_steering(self):
        for x in (170, 490):
            with self.subTest(x=x):
                frame = self.blank.copy()
                cv.line(frame, (x, 60), (x, 300), (29, 75, 44), 10)
                original = frame.copy()
                message, overlay, _ = cam_socket.CameraSession(True).process(frame, 0)
                self.assertEqual(message, b"0.0000,0.0000,0,0,0,0\n")
                np.testing.assert_array_equal(frame, original)
                np.testing.assert_array_equal(overlay[180, x], (255, 90, 235))
                # Don't extrapolate a line past its visible ends or draw a target.
                np.testing.assert_array_equal(overlay[320:330], frame[320:330])
                np.testing.assert_array_equal(overlay[100:120, 300:340], frame[100:120, 300:340])

    def test_controller_loses_lane_when_only_dark_seams_remain(self):
        seams = self.blank.copy()
        for x in (200, 410):
            cv.line(seams, (x, 0), (x, 359), (10, 10, 10), 6)
        shadowed = seams.copy()
        for x in (150, 550):
            cv.line(shadowed, (x, 0), (x, 359), (12, 30, 18), 12)
        self.connect.return_value.recv.side_effect = [BlockingIOError, b"STATE:TRACK_LANE\n"]
        self.run_frames(shadowed, seams)
        first, lost = [call.args[0] for call in self.connect.return_value.sendall.call_args_list]
        self.assertEqual(first, b"30.0000,0.0000,1,0,0,0\n")
        self.assertEqual(lost, b"STOP\n")

    def test_send_first_frame_and_clear_all_guidance_on_loss(self):
        self.run_frames(self.track, self.blank)
        client = self.connect.return_value
        first, lost = [call.args[0] for call in client.sendall.call_args_list]
        offset, remaining = first.split(b",", 1)
        self.assertAlmostEqual(float(offset), 10, delta=0.5)
        self.assertEqual(remaining, b"0.0000,1,0,0,0\n")
        self.assertEqual(lost, b"0.0000,0.0000,0,0,0,0\n")
        client.close.assert_called_once()

    def test_preview_continues_until_server_reconnects(self):
        client = Mock()
        client.recv.side_effect = BlockingIOError
        self.connect.side_effect = [ConnectionRefusedError(), client]
        with patch.object(cam_socket.time, "monotonic", side_effect=[0, 0.1, 1.1]):
            self.run_frames(self.track, self.track, self.blank)
        self.assertEqual(self.connect.call_count, 2)
        client.sendall.assert_called_once_with(b"0.0000,0.0000,0,0,0,0\n")

    def test_no_reconnect_or_stale_trigger_after_a_drive_starts(self):
        self.connect.return_value.recv.side_effect = [BlockingIOError, b"STATE:TRACK_LANE\n", b""]
        with patch.object(cam_socket.time, "monotonic", side_effect=[0, 0.05, 0.1, 2]):
            self.run_frames(*[self.track] * 4)
        self.connect.assert_called_once()
        self.assertEqual(self.feed.publish.call_args.kwargs["status"]["state"], "STOPPED")

    def test_fragmented_state_replies_and_memory_during_lane_following(self):
        client = self.connect.return_value
        client.recv.side_effect = [b"STATE:IDLE\nSTATE:TR", b"ACK_LANE\n",
                                   BlockingIOError, BlockingIOError, BlockingIOError,
                                   b"STATE:TRACK_PARKING\n", BlockingIOError]
        # A stationary blue rectangle already beyond the line isn't a crossing.
        clear_lane = self.track.copy()
        clear_lane[:, 520:] = 185
        with patch.object(cam_socket.time, "monotonic", side_effect=[i / 20 for i in range(7)]):
            self.run_frames(*[self.track] * 5, clear_lane, clear_lane)
        flags = [call.args[0].split(b",", 2)[2] for call in client.sendall.call_args_list]
        self.assertEqual(flags, [b"1,0,0,0\n"] * 4 + [b"1,1,0,-1\n"] * 3)
        status = self.feed.publish.call_args.kwargs["status"]
        self.assertFalse(status["visible"])
        self.assertTrue(status["remembered"])
        self.assertEqual(status["state"], "OCCLUDED")

    def test_missing_controller_ack_stops_instead_of_driving_indefinitely(self):
        session = cam_socket.CameraSession(False)
        session.process(self.track, 0, "CONNECTED")
        message, _, status = session.process(self.track, 1, "CONNECTED")
        self.assertEqual(message, b"STOP\n")
        self.assertIn("acknowledgement", status["reason"])

    def test_preview_reset_cannot_rearm_a_drive(self):
        for preview in (True, False):
            with self.subTest(preview=preview):
                session = cam_socket.CameraSession(preview)
                state = "" if preview else "TRACK_LANE"
                for i in range(4):
                    _, _, status = session.process(self.track, i / 20, state)
                self.assertIsNone(status["horizon"])  # vertical parallel fits
                self.assertTrue(status["remembered"])
                for now in (.2, .3, 1.4):
                    session.process(self.blank, now, state)
                message, _, status = session.process(self.track, 1.45, state)
                if preview:
                    self.assertEqual(status["state"], "CONFIRMING")
                    self.assertFalse(status["remembered"])
                else:
                    self.assertEqual(message, b"STOP\n")
                    self.assertTrue(status["remembered"])

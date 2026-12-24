import json
import unittest
from http.client import HTTPConnection, parse_headers
from unittest.mock import patch

import cv2 as cv
import numpy as np

from camera_code.live_feed import LiveFeed


def read_frame(response):
    boundary = response.readline()
    if boundary != b"--frame\r\n":
        raise AssertionError(f"Unexpected MJPEG boundary {boundary!r}")
    headers = parse_headers(response)
    jpeg = response.read(int(headers["Content-Length"]))
    response.readline()  # trailing CRLF
    return jpeg


class LiveFeedTests(unittest.TestCase):
    def setUp(self):
        self.feed = self.enterContext(LiveFeed("127.0.0.1", 0))
        self.raw = np.full((36, 64, 3), (200, 50, 30), np.uint8)
        self.overlay = np.full_like(self.raw, (10, 100, 230))

    def get(self, path):
        client = HTTPConnection("127.0.0.1", self.feed.port, timeout=2)
        self.addCleanup(client.close)
        client.request("GET", path)
        return self.enterContext(client.getresponse())

    def assert_image(self, jpeg, expected):
        image = cv.imdecode(np.frombuffer(jpeg, np.uint8), cv.IMREAD_COLOR)
        np.testing.assert_allclose(image, expected, atol=3)

    def test_index_and_snapshots(self):
        page = self.get("/").read()
        self.assertIn(b'src="/raw_feed"', page)
        self.assertIn(b'src="/video_feed"', page)
        self.assertIn(b'/status.json', page)
        self.assertEqual(self.get("/unknown").status, 404)
        self.assertEqual(self.get("/frame.jpg").status, 503)
        self.feed.publish(self.raw, self.overlay)
        self.assert_image(self.get("/raw.jpg").read(), self.raw)
        self.assert_image(self.get("/frame.jpg?t=123").read(), self.overlay)

    def test_status_tracks_latest_frame_and_never_reuses_old_guidance(self):
        self.assertEqual(self.get("/status.json").status, 503)
        status = dict(visible=False, remembered=True, orientation=-1, state="PREDICTING",
                      turn=False, source="", row=None, eta=0.45, reason="",
                      preview_only=True, controller="")
        with patch("camera_code.live_feed.monotonic", return_value=10) as now:
            self.feed.publish(self.raw, self.overlay, status)
            expected = status.copy()
            status.update(turn=True, source="predicted", eta=0, state="TURN_REQUESTED")
            now.return_value = 12
            response = self.get("/status.json")
            self.assertEqual(response.getheader("Content-Type"), "application/json")
            self.assertEqual(response.getheader("Cache-Control"), "no-store")
            self.assertEqual(response.getheader("X-Frame-Age-Ms"), "2000")
            self.assertEqual(json.load(response), expected)

            self.feed.publish(self.overlay, self.raw, status)
            latest = self.get("/status.json?t=456")
            self.assertEqual(latest.getheader("X-Frame-Age-Ms"), "0")
            self.assertEqual(json.load(latest), status)

        self.feed.publish(self.raw, self.overlay)
        self.assertEqual(self.get("/status.json").status, 503)

    def test_both_streams_wait_for_new_frames(self):
        raw = self.get("/raw_feed")
        overlay = self.get("/video_feed")
        for response in (raw, overlay):
            self.assertEqual(response.getheader("Content-Type"),
                             "multipart/x-mixed-replace; boundary=frame")
        self.feed.publish(self.raw, self.overlay)
        self.assert_image(read_frame(raw), self.raw)
        self.assert_image(read_frame(overlay), self.overlay)
        self.feed.publish(self.overlay, self.raw)
        self.assert_image(read_frame(raw), self.overlay)
        self.assert_image(read_frame(overlay), self.raw)

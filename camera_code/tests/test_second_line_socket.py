"""Replay the two-stripe approach through the motor-free C++ socket peer."""

from pathlib import Path
import socket
import subprocess
import unittest

import cv2 as cv
import numpy as np

from camera_code.cam_socket import CameraSession, read_state


PEER = Path(__file__).resolve().parents[2] / "build" / "controllerTests"


def approach_frame(i):
    frame = np.full((360, 640, 3), 185, np.uint8)
    cv.line(frame, (260, 0), (-99, 359), (28, 76, 35), 15)
    cv.line(frame, (380, 0), (739, 359), (28, 76, 35), 15)
    # Once the second stripe exits, both green endpoints advance from
    # row 16 past the old 58 px reference, then stay at the new 63 px pivot.
    top = min(63, 16 + 4 * max(0, i - 15))
    frame[:top] = 185
    for start, last in ((.18, 7), (.06, 15)):
        if 0 <= i <= last:
            row = start + .01 * i
            x, y = round(640 * (.65 + row)), round(360 * row)
            cv.rectangle(frame, (x, y - 8), (639, y), (255, 0, 0), -1)
    return frame


@unittest.skipUnless(PEER.is_file(), "Build the hardware-free controllerTests peer first")
class SecondLineSocketTests(unittest.TestCase):
    def test_only_turn_after_second_stripe_and_sustained_green_pivot(self):
        session = CameraSession(False)
        turn_frame = 28
        transitions = {-1: "TRACK_LANE", 3: "TRACK_PARKING", turn_frame: "ROTATING"}
        with subprocess.Popen([PEER, "--serve"], stdout=subprocess.PIPE) as peer:
            port = int(peer.stdout.readline())
            self.assertNotEqual(port, 5050)
            with socket.create_connection(("127.0.0.1", port), timeout=2) as client:
                state, buffer = "CONNECTED", b""
                for i in range(-1, turn_frame + 1):
                    packet, _, status = session.process(approach_frame(i), i / 20, state)
                    self.assertEqual(status["visible"], 0 <= i <= 15, i)
                    self.assertEqual(status["remembered"], i >= 3, i)
                    self.assertEqual(status["second_locked"], i >= 3, i)
                    if 15 <= i < turn_frame:
                        self.assertEqual(status["state"], "TRACKING_ENDS", i)
                    self.assertEqual(status["turn"], i == turn_frame, i)
                    self.assertNotEqual(packet, b"STOP\n", status)
                    self.assertEqual(packet.split(b",")[4], b"1" if i == turn_frame else b"0", i)
                    client.sendall(packet)
                    if i in transitions:
                        previous = state
                        while state in (previous, "IDLE"):
                            state, buffer = read_state(client, state, buffer)
                        self.assertEqual(state, transitions[i])
                self.assertEqual(peer.wait(timeout=2), 0)
                # Acknowledgement clears the request even with the same pivot in view.
                i = turn_frame + 1
                _, _, status = session.process(approach_frame(i), i / 20, state)
                self.assertFalse(status["turn"])

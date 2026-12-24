"""Run the Pi camera, live browser preview and parking controller connection."""

import argparse
import socket
import time

if __package__:
    from . import lane_and_parking_detection as cam
    from .live_feed import LiveFeed
    from .parking_approach import ParkingTracker
    from .settings import ApproachConfig, VisionConfig, load_settings
else:  # Also support python3 camera_code/cam_socket.py on the Pi.
    import lane_and_parking_detection as cam
    from live_feed import LiveFeed
    from parking_approach import ParkingTracker
    from settings import ApproachConfig, VisionConfig, load_settings


ADDR = ("127.0.0.1", 5050)
HTTP_PORT = 8765
CAMERA_SIZE = (640, 360)  # Match the sensor aspect ratio and the steering pixel scale.
SENSOR_SIZE = (2304, 1296)  # IMX708 full-width 2x2 binning. The 1536x864 mode crops.


def start_camera(camera):
    config = camera.create_video_configuration(
        main={"size": CAMERA_SIZE, "format": "RGB888"},
        sensor={"output_size": SENSOR_SIZE, "bit_depth": 10},
    )
    camera.configure(config)
    # ScalerCrop is in native sensor pixels, even in the binned video mode.
    full_crop = camera.camera_controls["ScalerCrop"][1]
    camera.set_controls({"ScalerCrop": full_crop})
    camera.start()
    time.sleep(1)  # Let exposure and white balance settle before sending data.
    crop = camera.capture_metadata().get("ScalerCrop")
    if crop != (0, 0, *camera.sensor_resolution):
        print(f"Warning: camera crop {crop} differs from full sensor {camera.sensor_resolution}",
              flush=True)


class CameraSession:
    """Keep tracking state for a single drive or an offline camera replay."""

    def __init__(self, preview_only, vision=VisionConfig(), approach=ApproachConfig()):
        self.preview_only = preview_only
        self.vision = vision
        self.tracker = ParkingTracker(approach)
        self.reset_since = None
        self.waiting_since = None
        self.started = False

    def process(self, frame, now, controller="", *, with_overlay=True):
        observation = cam.observe(frame, self.vision)
        lane = observation.target is not None
        offset = observation.target[1] if lane else 0.0
        tracker = self.tracker
        cfg = tracker.cfg

        # Only the non-actuating preview can be rearmed by covering the lens.
        if self.preview_only and not lane and (tracker.turn or tracker.state == "STOPPED"):
            if self.reset_since is None:
                self.reset_since = now
            elif now - self.reset_since >= cfg.preview_reset_s:
                self.tracker = tracker = ParkingTracker(cfg)
        else:
            self.reset_since = None

        tracking = controller in ("TRACK_LANE", "TRACK_PARKING")
        if self.preview_only or tracking:
            if tracking and not lane:
                tracker.stop("Lane lost while tracking")
            ends = ((observation.left.top / frame.shape[0], observation.right.top / frame.shape[0])
                    if lane and cfg.use_second_line else None)
            tracker.update(now, observation.markers, observation.horizon,
                           offset / frame.shape[1] if lane else None, ends)
        elif controller in ("ROTATING", "PARKING_GUIDE", "COMPLETE") and tracker.state != "STOPPED":
            tracker.state = controller  # Acknowledged: don't issue another turn.
            tracker.current = None
        elif controller == "ERROR" and tracker.state != "STOPPED":
            tracker.stop("Controller stopped")

        if not self.preview_only:
            # A valid lane starts the C++ drive. Wait for its actual state
            # before counting confirmations or acting on a turn request.
            if controller and lane:
                self.started = True
            waiting = ((controller in ("CONNECTED", "IDLE") and self.started)
                       or (controller == "TRACK_LANE" and tracker.remembered)
                       or (controller == "TRACK_PARKING" and tracker.turn))
            if not waiting:
                self.waiting_since = None
            elif self.waiting_since is None:
                self.waiting_since = now
            elif now - self.waiting_since >= cfg.ack_timeout_s:
                tracker.stop("Controller acknowledgement timeout")
            if tracker.turn and controller != "TRACK_PARKING":
                tracker.stop("Turn reached before controller was armed")

        status = tracker.status(now, bool(observation.markers), self.preview_only, controller)
        if self.preview_only and (tracker.turn or tracker.state == "STOPPED"):
            reset_hint = f"Cover lens for {cfg.preview_reset_s:g} s to reset preview."
            status["reason"] = f"{tracker.reason}. {reset_hint}" if tracker.reason else reset_hint
        if tracker.state == "STOPPED":
            message = b"STOP\n"
        else:
            # Same six CSV fields. Send a level, not a one-frame pulse: the
            # controller may drain multiple frames on one nonblocking read.
            message = (f"{offset:.4f},0.0000,{int(lane)},{int(tracker.remembered)},"
                       f"{int(tracker.turn)},{tracker.orientation}\n").encode("ascii")
        if not with_overlay:
            return message, None, status
        label = (f"Blue:{int(status['visible'])}  Saved:{int(tracker.remembered)}  "
                 f"{tracker.state}  Turn:{int(tracker.turn)}")
        overlay = cam.draw_overlay(frame, observation, status["turn_line"], label,
                                   lane_ends=cfg.use_second_line,
                                   second=tracker.current if tracker.second_locked else None)
        return message, overlay, status


def read_state(client, state, buffer):
    """Consume newline-delimited C++ state replies without blocking camera capture."""
    try:
        chunk = client.recv(1024)
    except BlockingIOError:
        return state, buffer
    if not chunk:
        raise ConnectionError("Controller disconnected")
    *lines, buffer = (buffer + chunk).split(b"\n")
    for line in lines:
        if not line.startswith(b"STATE:"):
            raise ConnectionError("Invalid state reply")
        state = line[6:].decode("ascii", errors="replace")
        if state not in ("IDLE", "TRACK_LANE", "TRACK_PARKING", "ROTATING",
                         "PARKING_GUIDE", "COMPLETE", "ERROR"):
            raise ConnectionError("Unknown controller state")
    if len(buffer) > 64:
        raise ConnectionError("Invalid state reply")
    return state, buffer


def run_camera(camera, feed=None, *, preview_only, vision=VisionConfig(), approach=ApproachConfig()):
    session = CameraSession(preview_only, vision, approach)
    client = None
    state, buffer = "", b""
    retry_at = 0.0
    try:
        while True:
            # Picamera2 RGB888 already returns B, G, R bytes in capture_array().
            frame = camera.capture_array()
            now = time.monotonic()
            try:
                if not preview_only and client is None and not session.started and now >= retry_at:
                    client = socket.create_connection(ADDR, timeout=0.2)
                    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    client.setblocking(False)
                    state, buffer = "CONNECTED", b""
                    print("Connected to the motor controller", flush=True)
                if client is not None:
                    state, buffer = read_state(client, state, buffer)
                message, overlay, status = session.process(frame, now, state, with_overlay=feed is not None)
                if client is not None and state not in ("ERROR", "COMPLETE"):
                    client.sendall(message)
            except OSError:
                if client is not None:
                    client.close()
                    client = None
                retry_at = now + 1.0
                if state not in ("COMPLETE", "ERROR"):
                    state = ""
                    if session.started:
                        session.tracker.stop("Controller disconnected; restart to rearm")
                _, overlay, status = session.process(frame, now, state, with_overlay=feed is not None)
            if feed is not None:
                feed.publish(frame, overlay, status=status)
    finally:
        if client is not None:
            client.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview-only", action="store_true",
                        help="Show both feeds without connecting to the motor controller")
    parser.add_argument("--feed-host", default="127.0.0.1",
                        help="Bind address for the preview (default: local access only)")
    parser.add_argument("--feed-port", type=int, default=HTTP_PORT)
    parser.add_argument("--config", help="JSON overrides for vision and approach thresholds")
    parser.add_argument("--turn-line", type=float,
                        help="Override the green pivot row (blue row in single-stripe mode)")
    args = parser.parse_args()
    try:
        vision, approach = load_settings(args.config, args.turn_line)
    except (OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))

    from picamera2 import Picamera2

    try:
        with LiveFeed(args.feed_host, args.feed_port) as feed, Picamera2() as camera:
            start_camera(camera)

            host = socket.gethostname() + ".local" if args.feed_host == "0.0.0.0" else args.feed_host
            print(f"Camera and detection preview at http://{host}:{feed.port}/", flush=True)
            if args.preview_only:
                print("Preview only. Motor controller disconnected.", flush=True)
            else:
                print("Motor control enabled. Waiting for the C++ server.", flush=True)
            run_camera(camera, feed, preview_only=args.preview_only, vision=vision, approach=approach)
    except KeyboardInterrupt:
        print("\nCamera stopped.")


if __name__ == "__main__":
    main()

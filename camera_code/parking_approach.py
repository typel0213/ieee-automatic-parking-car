"""Temporal parking decisions, independent of OpenCV, sockets and motors."""

from collections import deque
from dataclasses import dataclass
from statistics import median

import numpy as np

if __package__:
    from .settings import ApproachConfig
else:
    from settings import ApproachConfig


@dataclass(frozen=True)
class Marker:
    x: float    # inner end of the stripe, as a fraction of image width
    row: float  # lowest edge, as a fraction of image height
    orientation: int = -1


@dataclass(frozen=True)
class Sample:
    time: float
    marker: Marker
    horizon: float | None


def _arrival(samples, cfg):
    """Absolute arrival time under constant forward speed on a flat floor.

    Inverse height below the horizon, unlike pixel row, is affine in
    ground distance. Fit relative times to avoid large monotonic timestamps.
    """
    first, last = samples[0], samples[-1]
    if (len(samples) < cfg.fit_samples or last.time - first.time < cfg.fit_span_s
            or last.marker.row - first.marker.row < cfg.min_progress):
        return None
    values = [s.horizon for s in samples if s.horizon is not None]
    if values and max(values) - min(values) > cfg.horizon_tolerance:
        return None
    if cfg.horizon is None and len(values) != len(samples):
        return None
    horizon = cfg.horizon if cfg.horizon is not None else median(values)
    rows = np.array([s.marker.row for s in samples])
    if rows.min() - horizon < cfg.horizon_clearance or rows.max() >= cfg.turn_line:
        return None
    times = np.array([s.time - last.time for s in samples])
    distance = 1 / (rows - horizon)
    slope, intercept = np.polyfit(times, distance, 1)
    fitted = slope * times + intercept
    if slope >= 0 or fitted.min() <= 0:
        return None
    residual = np.sum((distance - fitted) ** 2)
    total = np.sum((distance - distance.mean()) ** 2)
    if (residual > (1 - cfg.min_r2) * total
            or np.max(abs(rows - (horizon + 1 / fitted))) > cfg.max_row_error):
        return None
    # Don't coast on a good historical fit if the last frames show a stall.
    recent = np.searchsorted(times, -cfg.fit_span_s / 2, side="right") - 1
    ratio = (distance[recent] - distance[-1]) / (slope * times[recent])
    if not cfg.min_speed_ratio <= ratio <= 1 / cfg.min_speed_ratio:
        return None
    remaining = (1 / (cfg.turn_line - horizon) - intercept) / slope
    return float(last.time + remaining) if remaining > 0 else None


class ParkingTracker:
    """One approach per drive. Only a fresh session can clear a stop or turn."""

    def __init__(self, config=ApproachConfig()):
        self.cfg = config
        self.state = "SEARCHING"
        self.orientation = 0
        self.reason = ""
        self.source = ""
        self.current = None
        self.samples = deque()
        self.confirmed_at = None
        self.last_frame = None
        self.missing_since = None
        self.crossings = 0
        self.start_row = None
        self.estimate = None
        self.deadline = None
        self.pair = deque(maxlen=config.confirm_frames)
        self.second_locked = False
        self.end_row = None
        self.last_ends = None
        self.last_progress = None

    @property
    def remembered(self):
        return self.confirmed_at is not None

    @property
    def turn(self):
        return self.state == "TURN_REQUESTED"

    def stop(self, reason):
        if self.state == "STOPPED":
            return  # retain the original cause even when the socket then closes
        self.state = "STOPPED"
        self.reason = reason
        self.deadline = None
        self.current = None

    def _match(self, now, markers):
        """Acquire the nearest stripe, then keep the identity of the selected stripe."""
        if not self.samples:
            return max(markers, key=lambda m: m.row, default=None)
        last = self.samples[-1]
        old, cfg = last.marker, self.cfg
        step = cfg.second_match_y if self.second_locked else cfg.match_y
        expected, lower, upper = old.row, old.row - cfg.backtrack, old.row + step
        if self.missing_since is not None:
            if self.deadline is not None:
                # A trailing stripe may reach the LAST observed position long
                # after the first one leaves. Match the moving projection instead.
                h = cfg.horizon if cfg.horizon is not None else last.horizon
                fraction = min(1, (now - last.time) / (self.estimate - last.time))
                expected = h + 1 / ((1 - fraction) / (old.row - h)
                                    + fraction / (cfg.turn_line - h))
                tolerance = cfg.max_row_error + cfg.backtrack
                lower, upper = expected - tolerance, expected + tolerance
            elif now - last.time > cfg.frame_gap_s:
                return None  # no trustworthy association after a long, unmodelled gap
        candidates = (m for m in markers if m.orientation == old.orientation
                      and abs(m.x - old.x) <= cfg.match_x and lower <= m.row <= upper)
        return min(candidates, key=lambda m: abs(m.row - expected) + abs(m.x - old.x),
                   default=None)

    def _pair_second(self, near, markers):
        """Only switch to a stripe seen consistently *alongside* the first."""
        cfg = self.cfg
        farther = (m for m in markers if m.orientation == near.orientation
                   and near.row - m.row >= cfg.min_line_gap)
        second = max(farther, key=lambda m: m.row, default=None)
        if self.pair:
            prev = self.pair[-1]
            if (second is None or abs(second.x - prev.x) > cfg.match_x
                    or not -cfg.backtrack <= second.row - prev.row <= cfg.second_match_y):
                self.pair.clear()
        if second is not None:
            self.pair.append(second)

    def _handoff(self, now, marker, markers, ends):
        """Overlap the second stripe with two visible lane ends before losing blue."""
        cfg = self.cfg
        self.state = "TRACKING_SECOND"
        at_exit = (marker.row >= cfg.min_exit_row and marker.x >= cfg.min_exit_x
                   and marker.row - self.start_row >= cfg.min_progress
                   and not any(m.row - marker.row >= cfg.min_line_gap for m in markers))
        ready = (at_exit and self.end_row is not None
                 and self.end_row <= cfg.pivot_row - cfg.min_progress)
        self.crossings = self.crossings + 1 if ready else 0
        if self.crossings >= cfg.crossing_frames:
            self.state = "TRACKING_ENDS"
            self.last_ends = ends
            self.last_progress = (now, self.end_row)
            self.crossings = 0

    def _track_ends(self, now, ends, offset):
        """Measure the remaining travel directly, with no blue-loss timer to turn."""
        cfg = self.cfg
        if self.end_row is None or any(
                not -cfg.backtrack <= cur - old <= cfg.max_end_step
                for cur, old in zip(ends, self.last_ends)):
            return self.stop("Lane ends lost or jumped")
        self.last_ends = ends
        last_time, last_row = self.last_progress
        if now - last_time >= cfg.lost_timeout_s:
            return self.stop("Lane ends stopped advancing")
        if self.end_row >= last_row + cfg.min_end_advance:
            self.last_progress = (now, self.end_row)
        self.crossings = self.crossings + 1 if self.end_row >= cfg.pivot_row else 0
        if self.crossings >= cfg.crossing_frames:
            if abs(offset) > cfg.max_offset:
                return self.stop("Off center at turn position")
            self.state, self.source = "TURN_REQUESTED", "second stripe + lane ends"

    def update(self, now, markers, horizon, offset, ends=None):
        """Advance exactly once per camera frame; offset is normalized, None on lane loss."""
        cfg = self.cfg
        self.current = None
        self.end_row = None
        if (ends is not None and min(ends) >= cfg.min_end_row
                and abs(ends[0] - ends[1]) <= cfg.end_tolerance):
            self.end_row = sum(ends) / 2
        if self.state in ("STOPPED", "ROTATING", "PARKING_GUIDE", "COMPLETE") or self.turn:
            return
        gap = self.last_frame is not None and not 0 < now - self.last_frame <= cfg.frame_gap_s
        self.last_frame = now
        if self.remembered:
            if offset is None or gap:
                return self.stop("Lane lost" if offset is None else "Stale camera frame")
            # Allow the final few pixels only after measured progress. The
            # lane-end checks below still reject jumps, loss and stalls.
            limit = cfg.approach_timeout_s
            if (self.state == "TRACKING_ENDS"
                    and self.last_progress[1] > cfg.pivot_row - cfg.min_progress):
                limit += cfg.pivot_grace_s
            if now - self.confirmed_at >= limit:
                return self.stop("Approach timeout")
            if self.state == "TRACKING_ENDS":
                return self._track_ends(now, ends, offset)
            if now - self.samples[-1].time >= cfg.lost_timeout_s:
                return self.stop("Marker lost without a reliable turn")
        elif gap or offset is None:
            self.samples.clear()
            self.pair.clear()
            self.state = "SEARCHING"
            if offset is None:
                return

        marker = self._match(now, markers)
        if marker is None and not self.remembered:
            self.samples.clear()
            self.pair.clear()
            self.state = "SEARCHING"
            marker = self._match(now, markers)
        if marker is None:
            self.pair.clear()
            if self.remembered:
                self._blind(now, horizon, offset)
            return

        self.current = marker
        if not self.samples:
            self.start_row = marker.row
        if self.missing_since is not None:
            # Never reuse an old deadline across a reacquisition.
            self.estimate = None
            self.samples.clear()
            self.missing_since = None
        self.deadline = None
        self.samples.append(Sample(now, marker, horizon))
        if cfg.use_second_line and not self.second_locked:
            self._pair_second(marker, markers)
        if not self.remembered:
            self.state = "CONFIRMING"
            if len(self.samples) < cfg.confirm_frames:
                return
            self.confirmed_at = now
            self.orientation = marker.orientation

        self.state = "APPROACHING"
        while now - self.samples[0].time > cfg.fit_window_s:
            self.samples.popleft()
        if cfg.use_second_line:
            if not self.second_locked:
                if len(self.pair) < cfg.confirm_frames:
                    return
                # Keep the original orientation and approach deadline. Never
                # substitute the near stripe or predict a turn in this mode.
                self.second_locked = True
                self.start_row = self.pair[0].row
                self.current = marker = self.pair[-1]
                self.samples.clear()
                self.samples.append(Sample(now, marker, horizon))
            return self._handoff(now, marker, markers, ends)

        # A stripe first seen at or beyond the line is not a measured crossing.
        self.crossings = self.crossings + 1 if marker.row >= cfg.turn_line else 0
        if (self.crossings >= cfg.crossing_frames
                and self.start_row <= cfg.turn_line - cfg.min_progress):
            if abs(offset) > cfg.max_offset:
                return self.stop("Off center at turn position")
            self.state, self.source = "TURN_REQUESTED", "visible"
            return

        previous = self.estimate
        self.estimate = _arrival(self.samples, cfg) if cfg.prediction else None
        # A valid loss prediction needs two agreeing fits while the stripe
        # is still in view, close to the side exit, and the car is aligned.
        if previous is None or self.estimate is None:
            return
        pivot = self.estimate + cfg.prediction_bias_s
        if (abs(previous - self.estimate) <= cfg.eta_tolerance_s
                and self.estimate - now <= cfg.max_blind_s
                and cfg.min_blind_s <= pivot - now <= cfg.max_blind_s
                and marker.row >= cfg.min_exit_row and marker.x >= cfg.min_exit_x
                and abs(offset) <= cfg.max_offset):
            self.deadline = pivot

    def _blind(self, now, horizon, offset):
        cfg = self.cfg
        self.crossings = 0
        if self.missing_since is None:
            self.missing_since = now
        if self.deadline is None:
            self.state = "OCCLUDED"
            return
        self.state = "PREDICTING"
        last = self.samples[-1]
        changed = (last.horizon is not None and
                   (horizon is None or abs(horizon - last.horizon) > cfg.horizon_tolerance))
        if abs(offset) > cfg.max_offset or changed:
            return self.stop("Lane geometry changed during prediction")
        if now - last.time > cfg.max_blind_s or now - self.deadline > cfg.max_late_s:
            return self.stop("Prediction expired")
        if now >= self.deadline and now - self.missing_since >= cfg.min_blind_s:
            self.state, self.source = "TURN_REQUESTED", "predicted"

    def status(self, now, visible, preview_only, controller):
        eta = self.deadline if self.state in ("APPROACHING", "PREDICTING") else None
        last = self.samples[-1] if self.samples else None
        return dict(visible=visible, remembered=self.remembered, orientation=self.orientation,
                    state=self.state, turn=self.turn, source=self.source,
                    row=self.current.row if self.current else None,
                    last_row=last.marker.row if last else None,
                    last_x=last.marker.x if last else None,
                    use_second_line=self.cfg.use_second_line, second_locked=self.second_locked,
                    end_row=self.end_row,
                    turn_line=self.cfg.pivot_row if self.cfg.use_second_line else self.cfg.turn_line,
                    horizon=self.cfg.horizon if self.cfg.horizon is not None else
                            (last.horizon if last else None),
                    eta=max(0.0, eta - now) if eta is not None else None,
                    reason=self.reason, preview_only=preview_only, controller=controller)

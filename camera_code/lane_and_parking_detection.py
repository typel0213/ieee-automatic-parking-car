"""Find green lane boundaries and blue parking tape in a full OpenCV BGR frame."""

from dataclasses import dataclass
from math import cos, hypot, sin

import cv2 as cv
import numpy as np

if __package__:
    from .parking_approach import Marker
    from .settings import ApproachConfig, VisionConfig
else:
    from parking_approach import Marker
    from settings import ApproachConfig, VisionConfig

TURN_LINE_FRACTION = ApproachConfig.turn_line
MIN_CONTRAST = 0.14      # Fraction darker than the local floor under the same lighting.


@dataclass(frozen=True)
class Boundary:
    slope: float
    intercept: float
    top: int
    bottom: int

    def x_at(self, y):
        return self.slope * y + self.intercept


def _dark_stripes(frame, blue):
    """Support the original dark track when neither green boundary is visible."""
    width = frame.shape[1]
    gray = cv.GaussianBlur(cv.cvtColor(frame, cv.COLOR_BGR2GRAY), (3, 3), 0)
    floor = cv.blur(gray, (int(width * 0.16) | 1, 5))
    dark = cv.compare(gray, cv.convertScaleAbs(floor, alpha=1 - MIN_CONTRAST), cv.CMP_LT)
    # Glossy black tape turns bright in window reflections. A horizontal
    # top-hat isolates those narrow highlights from broad areas of sunlight.
    kernel = np.ones((1, int(width * 0.045) | 1), np.uint8)
    highlights = cv.morphologyEx(gray, cv.MORPH_TOPHAT, kernel)
    stripes = cv.bitwise_or(dark, cv.threshold(highlights, 12, 255, cv.THRESH_BINARY)[1])
    stripes[blue > 0] = 0
    return stripes


def _boundaries(stripes, cfg, *, from_contrast=False):
    """Give a thick strip and a narrow strip one vote each per image row."""
    height, width = stripes.shape
    stripes = cv.medianBlur(stripes, 3)

    # A black border pairs every start with an end, including on a clipped row.
    padded = cv.copyMakeBorder(stripes, 0, 0, 1, 1, cv.BORDER_CONSTANT)
    rows, edges = np.nonzero(padded[:, 1:] != padded[:, :-1])
    start, end = edges[::2], edges[1::2]
    thickness = end - start
    center = (start + end - 1) / 2
    clipped = (start == 0) | (end == width)
    if from_contrast:
        # Without color, avoid mistaking frame edges and center seams for tape.
        keep = (~clipped & (abs(center - width / 2) > width * 0.04)
                & (thickness >= width * 0.004) & (thickness <= width * 0.135))
    else:
        # Close tape can be wide or partially outside the camera. Require
        # enough visible color at the edge to reject thin image borders.
        minimum = np.where(clipped, cfg.min_clipped_stripe, cfg.min_stripe) * width
        keep = (thickness >= minimum) & (thickness <= width * cfg.max_stripe)
    x = center[keep]
    y = rows[::2][keep]
    return _boundary(x, y, width, height, -1, cfg), _boundary(x, y, width, height, 1, cfg)


def _boundary(x, y, width, height, side, cfg):
    """Find a line across gaps, then refine x = slope*y + intercept on its inliers."""
    # Each stripe center votes for only one side of the frame.
    keep = (x - width / 2) * side > 0
    x, y = x[keep], y[keep]
    min_rows = max(3, round(height * cfg.min_rows))
    if len(x) < min_rows or len(x) > cfg.max_points_per_row * height:
        # A densely textured image can produce chance alignments everywhere.
        return None

    votes = np.zeros((height, width), np.uint8)
    votes[y, x.astype(int)] = 255
    lines = cv.HoughLines(votes, max(1, width * 0.005), np.pi / 360, round(height * cfg.hough_votes))
    if lines is None:
        return None

    # Hough candidates are ordered by votes. Reject near-horizontal cross tape,
    # isolated blobs, and stripes that slope away from the vanishing point.
    best, best_score = None, 0
    for rho, theta in lines[:8, 0]:
        if abs(cos(theta)) < cfg.min_line_cos:
            continue
        slope = -sin(theta) / cos(theta)
        if side * slope < -cfg.slope_tolerance:
            continue
        nearby = abs(x - (slope * y + rho / cos(theta))) < width * cfg.fit_radius
        rows = y[nearby]
        if np.unique(rows).size < min_rows:
            continue
        slope, intercept = np.polyfit(rows, x[nearby], 1)
        # Require a continuous piece of tape close to the fit, even if the rest
        # has gaps from glare or a parking entrance.
        close = abs(x[nearby] - (slope * rows + intercept)) < width * cfg.inlier_radius
        supported = np.unique(rows[close])
        if len(supported) < min_rows or np.count_nonzero(close) < cfg.min_inliers * len(rows):
            continue
        breaks = np.flatnonzero(np.diff(supported) > 1) + 1
        if max(np.diff(np.r_[0, breaks, len(supported)])) < height * cfg.min_continuous:
            continue
        top, bottom = int(supported[0]), int(supported[-1])
        if len(supported) < cfg.min_coverage * (bottom - top):
            continue
        # Compare visible length, so a steep diagonal can beat a vertical seam.
        score = len(supported) * hypot(1, slope)
        if score > best_score:
            best = Boundary(float(slope), float(intercept), top, bottom)
            best_score = score
    return best


def _parking_boxes(blue, right, cfg):
    """Mask the lane interior at each row, even where the boundary exits the view."""
    height, width = blue.shape
    bottom = height - 1
    inside = np.array([(0, 0), (round(right.x_at(0)), 0),
                       (round(right.x_at(bottom)), bottom), (0, bottom)], np.int32)
    cv.fillConvexPoly(blue, inside, 0)
    contours, _ = cv.findContours(blue, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    boxes = []
    for contour in contours:
        x, y, w, h = cv.boundingRect(contour)
        area = cv.contourArea(contour) / (width * height)
        # Distant parking tape looks like a long thin stripe before it gets close.
        if area > cfg.blue_area or (area > cfg.thin_area and w > width * cfg.thin_width
                                   and w > cfg.thin_aspect * h):
            boxes.append((x, y, w, h))
    return boxes


def draw_status(image, text, color=(255, 255, 255)):
    """Keep the status below the distant tape, without an opaque banner."""
    y = image.shape[0] - 12
    # OpenCV 5 changes letter spacing with stroke thickness. Offset the same
    # thin text for the outline so it stays aligned across the whole label.
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        cv.putText(image, text, (10 + dx, y + dy), cv.FONT_HERSHEY_SIMPLEX,
                   0.6, (20, 20, 20), 1, cv.LINE_AA)
    cv.putText(image, text, (10, y), cv.FONT_HERSHEY_SIMPLEX, 0.6, color, 1, cv.LINE_AA)


def draw_overlay(frame, observation, turn_line, status, *, lane_ends=False, second=None):
    image = frame.copy()
    height, width = image.shape[:2]
    left, right, target = observation.left, observation.right, observation.target
    for line in (left, right):
        if line is None:
            continue
        start = (round(line.x_at(line.top)), line.top)
        end = (round(line.x_at(line.bottom)), line.bottom)
        cv.line(image, start, end, (255, 90, 235), 3, cv.LINE_AA)

    if target is None:
        label = "Lane not detected"
        if left is not None and right is None:
            label = "Left line only"
        elif right is not None and left is None:
            label = "Right line only"
        draw_status(image, f"{label}   {status}", (90, 100, 255))
        return image

    row, offset = target
    draw_status(image, f"Lane {offset:+.1f} px   {status}")
    middle = (width // 2, row)
    target = (round(width / 2 + offset), row)
    cv.line(image, middle, target, (0, 220, 255), 2)
    cv.drawMarker(image, middle, (255, 255, 255), cv.MARKER_CROSS, 18, 2)
    cv.circle(image, target, 5, (0, 220, 255), -1)
    for x, y, w, h in observation.boxes:
        cv.rectangle(image, (x, y), (x + w - 1, y + h - 1), (255, 180, 25), 2)

    turn_row = min(round(height * turn_line), height - 1)
    if lane_ends:
        cv.line(image, (width // 4, turn_row), (3 * width // 4, turn_row), (0, 150, 255), 2)
        for line in (left, right):
            if line.top > 0:
                cv.circle(image, (round(line.x_at(line.top)), line.top), 4, (140, 255, 120), -1)
        if second is not None:
            point = round(width * second.x), round(height * second.row)
            cv.circle(image, point, 6, (140, 255, 120), 2)
            cv.putText(image, "2", (point[0] - 20, max(16, point[1])),
                       cv.FONT_HERSHEY_SIMPLEX, .6, (140, 255, 120), 2, cv.LINE_AA)
    else:
        cv.line(image, (int(width * 0.75), turn_row), (width - 1, turn_row), (0, 150, 255), 2)
    return image


def _steering_target(left, right, width, height, cfg):
    if left is None or right is None:
        return None

    # Steer only where both stripes have support. Either may leave the frame
    # early on a wide, close-up view of the track.
    top = max(left.top, right.top)
    bottom = min(left.bottom, right.bottom)
    if bottom - top < height * cfg.min_overlap or left.slope > right.slope + cfg.convergence_tolerance:
        return None
    row = min(max(round(height * cfg.lookahead), top), bottom)
    x_left, x_right = left.x_at(row), right.x_at(row)
    if not (0 <= x_left < width / 2 < x_right < width and x_right - x_left >= width * cfg.min_lane_width):
        return None

    return row, (x_left + x_right - width) / 2


@dataclass(frozen=True)
class Observation:
    left: Boundary | None
    right: Boundary | None
    target: tuple | None
    boxes: list
    markers: list[Marker]
    horizon: float | None


def observe(frame, cfg=VisionConfig(), *, allow_dark=False):
    """Measure tape only. Confirmation and turn decisions require frame history."""
    height, width = frame.shape[:2]
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
    green = cv.inRange(hsv, cfg.green_low, cfg.green_high)
    blue = cv.inRange(hsv, cfg.blue_low, cfg.blue_high)
    left, right = _boundaries(green, cfg)
    # Never pair a green edge with a dark floor seam on the opposite side.
    if allow_dark and left is None and right is None:
        left, right = _boundaries(_dark_stripes(frame, blue), cfg, from_contrast=True)

    target = _steering_target(left, right, width, height, cfg)
    boxes = _parking_boxes(blue, right, cfg) if target is not None else []
    markers = [Marker(x / width, (y + h - 1) / height) for x, y, w, h in boxes]
    horizon = None
    if target is not None and (right.slope - left.slope) * height >= width * cfg.min_divergence:
        # Vanishing row of the parallel green lane edges, possibly off-screen.
        horizon = (left.intercept - right.intercept) / (right.slope - left.slope) / height
    return Observation(left, right, target, boxes, markers, horizon)


def analyze_frame(frame, *, turn_line=TURN_LINE_FRACTION, allow_dark=False, with_overlay=True):
    """Single-frame diagnostics only: reports raw visibility and threshold crossing."""
    observation = observe(frame, allow_dark=allow_dark)
    target = observation.target
    height = frame.shape[0]
    turn_row = min(round(height * turn_line), height - 1)
    turn = any(y + h - 1 >= turn_row for _, y, _, h in observation.boxes)
    guidance = (target[1], bool(observation.boxes), turn) if target is not None else None
    label = f"Blue: {'yes' if observation.boxes else 'no'}  At line: {'yes' if turn else 'no'}"
    overlay = draw_overlay(frame, observation, turn_line, label) if with_overlay else None
    return guidance, overlay


def getError(frame, returnOverlay=False, *, turn_line=TURN_LINE_FRACTION, allow_dark=True):
    """Return (signed pixel offset, parking, turn[, overlay]) or None without a lane."""
    result, overlay = analyze_frame(frame, turn_line=turn_line, allow_dark=allow_dark,
                                    with_overlay=returnOverlay)
    if returnOverlay and result is not None:
        return (*result, overlay)
    return result

"""Camera tuning. Row, width and area fractions refer to the full image."""

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class VisionConfig:
    green_low: tuple = (35, 65, 25)
    green_high: tuple = (85, 255, 255)
    blue_low: tuple = (98, 85, 40)
    blue_high: tuple = (132, 255, 255)
    blue_area: float = 0.0017
    thin_area: float = 0.0004
    thin_width: float = 0.10
    thin_aspect: float = 3.0
    lookahead: float = 0.30
    min_stripe: float = 0.004
    min_clipped_stripe: float = 0.008
    max_stripe: float = 0.20
    min_lane_width: float = 0.18
    min_divergence: float = 0.10  # lane widening per frame height / frame width
    min_overlap: float = 0.06
    min_rows: float = 0.09
    min_continuous: float = 0.05
    min_coverage: float = 0.30
    min_inliers: float = 0.55
    fit_radius: float = 0.02
    inlier_radius: float = 0.008
    hough_votes: float = 0.06
    max_points_per_row: float = 5.0
    min_line_cos: float = 0.25
    slope_tolerance: float = 0.12
    convergence_tolerance: float = 0.10

    def __post_init__(self):
        for color in ("blue", "green"):
            low, high = (getattr(self, color + suffix) for suffix in ("_low", "_high"))
            if len(low) != 3 or len(high) != 3 or not all(
                    type(a) is int and type(b) is int and 0 <= a <= b <= limit
                    for a, b, limit in zip(low, high, (179, 255, 255))):
                raise ValueError(f"Invalid {color} HSV range")
            # cv.inRange accepts scalar tuples, not the lists parsed from JSON.
            object.__setattr__(self, color + "_low", tuple(low))
            object.__setattr__(self, color + "_high", tuple(high))
        for field in fields(self):
            if field.name.endswith(("_low", "_high")):
                continue
            value = getattr(self, field.name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0 or (
                    value > 1 and field.name not in ("thin_aspect", "max_points_per_row")):
                raise ValueError(f"Invalid {field.name}")


@dataclass(frozen=True)
class ApproachConfig:
    use_second_line: bool = True
    min_line_gap: float = 0.05       # vertical separation of two blue stripes
    second_match_y: float = 0.035    # smaller than the gap to the near stripe
    pivot_row: float = 0.175         # mean of the green lane ends (63 px at 360p)
    min_end_row: float = 0.01        # both green ends must be clear of the top edge
    end_tolerance: float = 0.05      # maximum difference between the two end rows
    max_end_step: float = 0.03       # maximum forward step per frame
    min_end_advance: float = 0.015   # required progress per lost_timeout_s
    turn_line: float = 0.70          # blue crossing for single-stripe mode only
    confirm_frames: int = 4
    crossing_frames: int = 2
    match_x: float = 0.13
    match_y: float = 0.075
    backtrack: float = 0.018
    min_progress: float = 0.045
    frame_gap_s: float = 0.25
    approach_timeout_s: float = 8.0
    pivot_grace_s: float = 0.5       # only after measured progress near the pivot
    lost_timeout_s: float = 1.25
    ack_timeout_s: float = 0.75
    preview_reset_s: float = 1.0
    prediction: bool = True
    horizon: float | None = None  # None: estimate from parallel lane boundaries
    horizon_tolerance: float = 0.04
    horizon_clearance: float = 0.07
    fit_window_s: float = 0.80
    fit_samples: int = 6
    fit_span_s: float = 0.20
    min_r2: float = 0.95
    min_speed_ratio: float = 0.55
    max_row_error: float = 0.025
    eta_tolerance_s: float = 0.10
    prediction_bias_s: float = 0.0  # measured pivot timing error; never a loss timer
    # Require the selected stripe's inner end to approach the right edge.
    min_exit_row: float = 0.18
    min_exit_x: float = 0.85
    max_offset: float = 0.12
    min_blind_s: float = 0.10
    max_blind_s: float = 1.0
    max_late_s: float = 0.10

    def __post_init__(self):
        for field in fields(self):
            name, value = field.name, getattr(self, field.name)
            if field.type is bool:
                valid = type(value) is bool
            elif name == "horizon":
                valid = value is None or (type(value) in (int, float) and math.isfinite(value))
            elif name == "prediction_bias_s":
                valid = type(value) in (int, float) and abs(value) < self.max_blind_s
            elif name == "pivot_grace_s":
                valid = type(value) in (int, float) and math.isfinite(value) and value >= 0
            elif field.type is int:
                valid = type(value) is int and value >= 2
            else:
                valid = (type(value) in (int, float) and math.isfinite(value)
                         and value > 0 and (name.endswith("_s") or value < 1))
            if not valid:
                raise ValueError(f"Invalid {name}: {value!r}")
        if not self.min_blind_s < self.max_blind_s <= self.lost_timeout_s:
            raise ValueError("Require min_blind_s < max_blind_s <= lost_timeout_s")
        if self.use_second_line:
            if self.second_match_y >= self.min_line_gap:
                raise ValueError("Require second_match_y < min_line_gap")
            if self.min_end_row + self.min_progress >= self.pivot_row:
                raise ValueError("Need measurable progress before the lane ends reach pivot_row")
        if self.fit_samples < 3 or self.fit_span_s > self.fit_window_s:
            raise ValueError("Need >=3 fit samples and fit_span_s <= fit_window_s")


def load_settings(path=None, turn_line=None):
    """Load partial JSON overrides; --turn-line takes precedence."""
    data = json.loads(Path(path).read_text()) if path else {}
    if not isinstance(data, dict) or data.keys() - {"vision", "approach"}:
        raise ValueError("Expected vision and/or approach settings")
    vision = data.get("vision", {})
    approach = data.get("approach", {})
    if turn_line is not None:
        approach["pivot_row" if approach.get("use_second_line", True) else "turn_line"] = turn_line
    return VisionConfig(**vision), ApproachConfig(**approach)

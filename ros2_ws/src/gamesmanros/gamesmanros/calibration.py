"""Physical robot-board calibration, independent of UWAPI game geometry.

Normalized (u, v) board coordinates are mapped onto this physical rectangle.
Capture and pickup are shared workspace locations in the robot base frame
(millimeters), not game-specific SVG points.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class WorkspacePoint:
    """A physical location in the robot base frame, in millimeters."""

    x_mm: float
    y_mm: float


# Playing surface size. A 1×1 normalized board may be mapped onto a rectangle.
BOARD_WIDTH_MM = 150.0
BOARD_HEIGHT_MM = 150.0

# Affine mapping matching the existing ROS 2 robot frame:
#   x = (u' * width)  - origin_x
#   y = (v' * height) + origin_y
# where u'/v' are optionally flipped from normalized UWAPI coordinates.
#
# Source of truth: EECS-2025-128 (section 3.3, 3.5 and the RobotControl listing
# in the appendix). The 150 mm board is centred on the arm (x_offset = board/2)
# and its near edge is 100 mm from the base centre (y_offset = 100), the inner
# limit of the arm's usable 100-280 mm range. The jig's base cutout fixes this
# physically. Nothing here is per-game: every UWAPI board is fitted into the
# same square by centers.py.
ORIGIN_X_MM = BOARD_WIDTH_MM / 2.0  # 75 mm: board centred on the arm
ORIGIN_Y_MM = 100.0

FLIP_X = False
FLIP_Y = True  # SVG y grows down; robot y grows away from the base

PICKUP_Z_MM = 135.0
LIFT_Z_MM = 185.0

# Shared off-board storage, 85 mm beyond the board's -x edge (not from the thesis).
CAPTURE_XY_MM = WorkspacePoint(-160.0, 175.0)

# Sequential Type1 supply slots, stacked along the same off-board edge.
PICKUP_XY_MM: tuple[WorkspacePoint, ...] = tuple(
    WorkspacePoint(-160.0, 230.0 - index * 18.0) for index in range(12)
)


def get_capture() -> WorkspacePoint:
    """Shared physical capture / drop-off location."""
    return CAPTURE_XY_MM


def get_pickup() -> tuple[WorkspacePoint, ...]:
    """Shared physical piece-supply slots, indexed by Type1 place order."""
    return PICKUP_XY_MM

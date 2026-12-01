"""Physical coordinate conversion and shared capture/pickup locations."""

from __future__ import annotations

from unittest import TestCase, main

from gamesmanros.calibration import (
    CAPTURE_XY_MM,
    PICKUP_XY_MM,
    WorkspacePoint,
    get_capture,
    get_pickup,
)
from gamesmanros.coords import CoordinateError, CoordConverter


class CoordTests(TestCase):
    def test_square_board_corners_match_thesis_layout(self):
        # EECS-2025-128: board centred on the arm, near edge 100 mm from the base.
        conv = CoordConverter()
        self.assertEqual(
            conv.normalized_to_meters([0.0, 0.0], 135.0),
            (-0.075, 0.250, 0.135),
        )
        x, y, z = conv.normalized_to_meters([1.0, 1.0], 135.0)
        self.assertAlmostEqual(x, 0.075)
        self.assertAlmostEqual(y, 0.100)
        self.assertAlmostEqual(z, 0.135)
        x, y, z = conv.normalized_to_meters([0.0, 1.0], 135.0)
        self.assertAlmostEqual(x, -0.075)
        self.assertAlmostEqual(y, 0.100)
        x, y, z = conv.normalized_to_meters([1.0, 0.0], 135.0)
        self.assertAlmostEqual(x, 0.075)
        self.assertAlmostEqual(y, 0.250)

    def test_rectangular_board_scales_axes_independently(self):
        conv = CoordConverter(board_width_mm=200.0, board_height_mm=50.0)
        x, y, _ = conv.normalized_to_meters([1.0, 0.0], 135.0)
        self.assertAlmostEqual(x, (200.0 - 75.0) / 1000.0)
        self.assertAlmostEqual(y, (50.0 + 100.0) / 1000.0)

    def test_orientation_without_y_flip(self):
        conv = CoordConverter(flip_y=False)
        _, y, _ = conv.normalized_to_meters([0.0, 0.0], 135.0)
        self.assertAlmostEqual(y, 0.100)

    def test_1dchess_center_maps_onto_full_physical_width(self):
        conv = CoordConverter()
        first = conv.normalized_to_meters([0.5 / 8, 0.5], 135.0)
        last = conv.normalized_to_meters([7.5 / 8, 0.5], 135.0)
        self.assertLess(first[0], last[0])
        self.assertAlmostEqual(first[1], 0.175)
        self.assertAlmostEqual(last[1], 0.175)

    def test_rejects_placeholder_and_nan_board_targets(self):
        conv = CoordConverter()
        with self.assertRaises(CoordinateError):
            conv.normalized_to_meters([-99 / 3, -99 / 2], 135.0)
        with self.assertRaises(CoordinateError):
            conv.normalized_to_meters([float("nan"), 0.5], 135.0)

    def test_shared_capture_and_pickup_are_workspace_points(self):
        self.assertIsInstance(get_capture(), WorkspacePoint)
        self.assertEqual(get_capture(), CAPTURE_XY_MM)
        pickup = get_pickup()
        self.assertEqual(pickup, PICKUP_XY_MM)
        conv = CoordConverter()
        cap = conv.to_meters(get_capture(), 135.0)
        slot = conv.to_meters(pickup[0], 135.0)
        self.assertAlmostEqual(cap[0], CAPTURE_XY_MM.x_mm / 1000.0)
        self.assertAlmostEqual(slot[1], pickup[0].y_mm / 1000.0)

    def test_workspace_point_outside_limit_rejected(self):
        conv = CoordConverter(workspace_limit_mm=100.0)
        with self.assertRaises(CoordinateError):
            conv.to_meters(WorkspacePoint(500.0, 0.0), 135.0)


if __name__ == "__main__":
    main()

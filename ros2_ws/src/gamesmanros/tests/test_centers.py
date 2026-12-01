"""Unit tests for UWAPI geometry loading, normalization, and caching."""

from __future__ import annotations

from io import BytesIO
from unittest import TestCase, main
from unittest.mock import patch
import json

from gamesmanros.centers import (
    GeometryError,
    clear_geometry_cache,
    geometry_from_autogui,
    get_cached_geometry,
    get_centers,
    get_dim,
    get_geometry,
    is_usable_center,
)


def _payload(space, centers, theme="basic", extra_themes=None):
    themes = {theme: {"space": space, "centers": centers}}
    if extra_themes:
        themes.update(extra_themes)
    return {"defaultTheme": theme, "themes": themes}


class GeometryTests(TestCase):
    def setUp(self):
        clear_geometry_cache()

    def tearDown(self):
        clear_geometry_cache()

    def test_uniform_normalization_1dchess(self):
        data = _payload([8, 1], [[0.5 + i, 0.5] for i in range(8)])
        geom = geometry_from_autogui(data, "1dchess", "standard")
        centers = geom.normalized_centers
        self.assertEqual(len(centers), 8)
        self.assertAlmostEqual(centers[0][0], 0.5 / 8)
        self.assertAlmostEqual(centers[0][1], 0.5)
        self.assertAlmostEqual(centers[7][0], 7.5 / 8)
        self.assertAlmostEqual(centers[7][1], 0.5)
        self.assertEqual(get_dim("1dchess", "standard"), (8.0, 1.0))

    def test_rectangles_keep_aspect_ratio_and_center(self):
        for width, height in [(8, 2), (2, 8), (4, 4)]:
            with self.subTest(space=(width, height)):
                geom = geometry_from_autogui(_payload([width, height],
                    [[0, 0], [width, height], [width / 2, height / 2]]), 'test', 'v')
                low, high, middle = geom.normalized_centers
                self.assertEqual(middle, (0.5, 0.5))
                self.assertAlmostEqual(high[0] - low[0], width / max(width, height))
                self.assertAlmostEqual(high[1] - low[1], height / max(width, height))
                self.assertAlmostEqual(low[0] + high[0], 1)
                self.assertAlmostEqual(low[1] + high[1], 1)

    def test_negative_and_positive_overflow_expand_bounds(self):
        geom = geometry_from_autogui(_payload([4, 2],
            [[-2, -1], [6, 3], [2, 1]]), 'test', 'v')
        self.assertEqual(geom.bounds, (-2, -1, 6, 3))
        self.assertEqual(geom.normalization_scale, 8)
        self.assertEqual(geom.normalized_centers,
                         ((0, 0.25), (1, 0.75), (0.5, 0.5)))

    def test_square_board_dao_matches_cell_centers(self):
        data = _payload(
            [4, 4],
            [[i % 4 + 0.5, i // 4 + 0.5] for i in range(16)],
        )
        geom = geometry_from_autogui(data, "dao", "regular")
        self.assertAlmostEqual(geom.normalized_centers[0][0], 0.5 / 4)
        self.assertAlmostEqual(geom.normalized_centers[15][0], 3.5 / 4)
        old = [[(i % 4 + 0.5) / 4, (i // 4 + 0.5) / 4] for i in range(16)]
        for got, expected in zip(geom.normalized_centers, old):
            self.assertAlmostEqual(got[0], expected[0])
            self.assertAlmostEqual(got[1], expected[1])

    def test_preserves_special_center_indices(self):
        centers = [
            [0.5, 0.5], [1.5, 0.5], [2.5, 0.5],
            [-99, -99],
            [0.5, 1.5],
        ]
        geom = geometry_from_autogui(
            _payload([3, 2], centers, theme="standard"),
            "3spot",
            "standard",
        )
        self.assertEqual(len(geom.normalized_centers), 5)
        self.assertAlmostEqual(geom.center(3)[0], 0.0)
        self.assertAlmostEqual(geom.center(3)[1], (1 - 101 / 102) / 2)
        self.assertTrue(is_usable_center(geom.center(0)))
        self.assertTrue(all(is_usable_center(p) for p in geom.normalized_centers))

    def test_confirmed_metadata_preserves_indices_and_rejects_motion(self):
        from gamesmanros.coords import CoordConverter, CoordinateError
        cases = [
            ('3spot', 'regular', 'standard', [3.025, 4], 26, {13: [-98.9875, -98.9875]}),
            ('chungtoi', 'regular', 'regular', [3, 3], 28, {9: [-99, -99]}),
            ('lgame', 'regular', 'regular', [4, 4], 69, {i: [-99, 99] for i in range(16, 21)}),
            ('ninemensmorris', 'regular', 'wikipedia', [300, 300], 28, {26: [-999, -999], 27: [-999, -999]}),
            ('ninemensmorris', '6mmNoFly', 'wikipedia', [220, 220], 20, {18: [-999, -999], 19: [-999, -999]}),
            ('tictactwo', 'regular', 'regular', [104, 124], 38, {i: [-999, -999] for i in range(35, 38)}),
            ('topitop', 'regular', 'beach', [3, 4], 124, {54: [-99, -99], 55: [-99, -99]}),
            ('adugo', '5x5', 'regular', [50, 50], 26, {0: [100, 100]}),
        ]
        for game, variant, theme, space, count, metadata in cases:
            with self.subTest(game=game, variant=variant):
                raw = [[0.5, 0.5] for _ in range(count)]
                for index, point in metadata.items():
                    raw[index] = point
                geom = geometry_from_autogui(_payload(space, raw, theme), game, variant)
                self.assertEqual(geom.excluded_indices, frozenset(metadata))
                self.assertEqual(geom.bounds, (0, 0, *space))
                centers = get_centers(game, variant)
                self.assertEqual(len(centers), count)
                for index in range(count):
                    if index in metadata:
                        self.assertEqual(geom.centers[index], tuple(raw[index]))
                        self.assertIsNone(centers[index])
                        with self.assertRaises(CoordinateError):
                            CoordConverter().to_meters(centers[index], 135)
                    else:
                        self.assertTrue(is_usable_center(centers[index]))

    def test_exclusion_requires_matching_identity_index_and_coordinate(self):
        raw = [[0.5, 0.5]] * 14
        raw[13] = [-2, -1]  # Real negative center at a formerly metadata index.
        geom = geometry_from_autogui(_payload([3, 4], raw, 'standard'), '3spot', 'regular')
        self.assertFalse(geom.excluded_indices)
        self.assertEqual(geom.bounds, (-2, -1, 3, 4))
        raw[13] = [-98.9875, -98.9875]
        for variant, theme in [('other', 'standard'), ('regular', 'other')]:
            geom = geometry_from_autogui(_payload([3, 4], raw, theme), '3spot', variant)
            self.assertFalse(geom.excluded_indices)
            self.assertTrue(is_usable_center(geom.center(13)))

    def test_irregular_board_beeline_style(self):
        data = _payload([240, 144], [[30, 71.9], [210, 71.9], [120, 20]])
        geom = geometry_from_autogui(data, "beeline", "regular")
        self.assertAlmostEqual(geom.normalized_centers[0][0], 30 / 240)
        self.assertAlmostEqual(geom.normalized_centers[0][1], 71.9 / 240 + (1 - 144 / 240) / 2)
        self.assertTrue(all(is_usable_center(p) for p in geom.normalized_centers))

    def test_variant_dependent_dawsons_chess_dimensions(self):
        small = geometry_from_autogui(
            _payload([45 + 4 * 44, 45], [[22.5 + i * 44, 22.5] for i in range(5)]),
            "dawsonschess",
            "5",
        )
        large = geometry_from_autogui(
            _payload([45 + 9 * 44, 45], [[22.5 + i * 44, 22.5] for i in range(10)]),
            "dawsonschess",
            "10",
        )
        self.assertNotEqual(small.space, large.space)
        self.assertEqual(len(small.centers), 5)
        self.assertEqual(len(large.centers), 10)
        self.assertAlmostEqual(small.normalized_centers[0][1], 0.5)
        self.assertIs(get_cached_geometry("dawsonschess", "5"), small)
        self.assertIs(get_cached_geometry("dawsonschess", "10"), large)

    def test_theme_override_uses_that_geometry(self):
        data = _payload(
            [4, 4],
            [[0.5, 0.5]],
            theme="basic",
            extra_themes={"wide": {"space": [8, 4], "centers": [[1.0, 2.0]]}},
        )
        default = geometry_from_autogui(data, "demo", "v1")
        wide = geometry_from_autogui(data, "demo", "v1", theme="wide")
        self.assertEqual(default.theme, "basic")
        self.assertEqual(wide.theme, "wide")
        self.assertAlmostEqual(wide.normalized_centers[0][0], 1.0 / 8)
        self.assertIs(get_cached_geometry("demo", "v1", "wide"), wide)
        self.assertIs(get_cached_geometry("demo", "v1"), default)

        clear_geometry_cache()
        geometry_from_autogui(data, "demo", "v1", theme="wide")
        self.assertIsNone(get_cached_geometry("demo", "v1"))

    def test_missing_autogui_data(self):
        with self.assertRaises(GeometryError):
            geometry_from_autogui(None, "x", "y")

    def test_invalid_space_and_centers(self):
        with self.assertRaises(GeometryError):
            geometry_from_autogui(_payload([0, 4], [[1, 1]]), "x", "y")
        with self.assertRaises(GeometryError):
            geometry_from_autogui(_payload([4, 4], [[1]]), "x", "y")
        with self.assertRaises(GeometryError):
            geometry_from_autogui(_payload([4, 4], [[1, float("nan")]]), "x", "y")

    def test_fetch_and_cache_avoids_second_request(self):
        payload = {"imageAutoGUIData": _payload([2, 2], [[0.5, 0.5], [1.5, 1.5]])}
        calls = {"n": 0}

        class FakeResponse:
            def __init__(self):
                self._buf = BytesIO(json.dumps(payload).encode())

            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

            def read(self, *args, **kwargs):
                return self._buf.read(*args, **kwargs)

        def fake_urlopen(url, timeout=5):
            calls["n"] += 1
            return FakeResponse()

        with patch("gamesmanros.centers.urlopen", fake_urlopen):
            first = get_centers("dao", "regular")
            second = get_centers("dao", "regular")
        self.assertEqual(calls["n"], 1)
        self.assertEqual(first, second)
        self.assertAlmostEqual(first[0][0], 0.25)
        self.assertAlmostEqual(first[0][1], 0.25)

    def test_fetch_http_failure(self):
        def boom(url, timeout=5):
            raise TimeoutError("nope")

        with patch("gamesmanros.centers.urlopen", boom):
            with self.assertRaises(GeometryError):
                get_geometry("dao", "regular")


if __name__ == "__main__":
    main()

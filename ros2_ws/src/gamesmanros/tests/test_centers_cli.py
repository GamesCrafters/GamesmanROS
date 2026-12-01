"""Check CLI output against a rectangular board, preserving special indices."""
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from gamesmanros.centers_cli import main


class CLITests(unittest.TestCase):
    def test_offline_conversion_with_negative_center(self):
        data = {'defaultTheme': 'basic', 'themes': {'basic': {
            'space': [8, 1], 'centers': [[0.5, 0.5], [-99, -99], [7.5, 0.5]]}}}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'geometry.json'
            path.write_text(json.dumps({'imageAutoGUIData': data}))
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                main(['1dchess', 'test', '--input', str(path), '--board-width-mm', '200', '--json'])
            result = json.loads(output.getvalue())
            rows = result['centers']
            self.assertEqual([r['index'] for r in rows], [0, 1, 2])
            self.assertEqual(result['bounds'], [-99.0, -99.0, 8.0, 1.0])
            self.assertEqual(result['scale'], 107.0)
            self.assertAlmostEqual(rows[0]['normalized'][0], 99.5 / 107)
            self.assertAlmostEqual(rows[1]['normalized'][0], 0.0)
            self.assertAlmostEqual(rows[1]['normalized'][1], (1 - 100 / 107) / 2)
            self.assertTrue(all(row['status'] == 'usable' for row in rows))
            self.assertAlmostEqual(rows[2]['robot_m'][0], ((106.5 / 107) * 200 - 125) / 1000)
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exc:
                main(['1dchess', 'test', '--input', str(path), '--indices', '-1'])
            self.assertEqual(exc.exception.code, 2)

    def test_excluded_metadata_is_visible_in_json_and_text(self):
        raw = [[0.5, 0.5]] * 26
        raw[13] = [-98.9875, -98.9875]
        raw[14] = [-0.5, 0.5]  # Legitimate negative remains in fitting bounds.
        data = {'defaultTheme': 'standard', 'themes': {'standard': {
            'space': [3.025, 4], 'centers': raw}}}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'geometry.json'
            path.write_text(json.dumps(data))
            args = ['3spot', 'regular', '--input', str(path), '--indices', '13', '14']
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                main(args + ['--json'])
            result = json.loads(output.getvalue())
            self.assertEqual(result['bounds'], [-0.5, 0, 3.025, 4])
            excluded, valid = result['centers']
            self.assertTrue(excluded['excluded'])
            self.assertEqual(excluded['raw'], [-98.9875, -98.9875])
            self.assertIsNone(excluded['normalized'])
            self.assertIsNone(excluded['robot_m'])
            self.assertEqual(excluded['status'], 'excluded metadata center')
            self.assertFalse(valid['excluded'])
            self.assertEqual(valid['status'], 'usable')
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                main(args)
            self.assertIn('excluded metadata center', output.getvalue())

import csv
import io
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from magnetic_mapper import main


class SideCameraTest(unittest.TestCase):
    def test_record_views_and_dropouts(self):
        point = (0.012, 0.030, -0.01)
        stats = ((1, 2, 3), (0, 0, 0), (1, 2, 3), (1, 2, 3), 1)
        for view, expected in [('side', [12, 10, -30, 1, -3, 2]),
                               ('top', [12, 30, -10, 1, 2, 3])]:
            with self.subTest(view=view), TemporaryDirectory() as directory, \
                    patch.object(main, 'DATA_DIR', directory), \
                    patch.object(main, 'CAMERA_TRACKER_AVAILABLE', True), \
                    patch.object(main, 'BackgroundCameraTracker', create=True) as tracker, \
                    patch.object(main, 'sample_mock_magnetic_stats', return_value=stats), \
                    patch('builtins.input', return_value='scan'), redirect_stdout(io.StringIO()):
                tracker.return_value.detected_position.side_effect = [
                    None, point, None, point, point, KeyboardInterrupt]
                options = {} if view == 'side' else {'camera_view': view}
                main.run_record(output=Path(directory) / 'temp.csv', tracking_mode='camera',
                                use_mock=True, **options)
                self.assertEqual(tracker.call_args.kwargs['marker_offset_y'], 0.030)
                with (Path(directory) / 'scan.csv').open(encoding='utf-8') as f:
                    header, row = csv.reader(f)
                self.assertEqual(header, ['timestamp', 'x', 'y', 'z', 'bx', 'by', 'bz'])
                self.assertEqual(list(map(float, row[1:])), expected)

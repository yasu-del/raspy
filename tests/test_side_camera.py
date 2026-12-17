import csv
import io
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

from magnetic_mapper import main


class SideCameraTest(unittest.TestCase):
    def test_missing_marker_and_sensor_error(self):
        camera = Mock()
        camera.detected_position.return_value = None
        camera.tracking_status.return_value = "ID mismatch"
        sensor = Mock()
        self.assertEqual(main.sample_camera_point(camera, sensor, 'side', 5, 0),
                         (None, None, "ID mismatch"))
        sensor.read_magnetic_vector.assert_not_called()
        camera.detected_position.return_value = (0, 0, 0)
        sensor.read_magnetic_vector.return_value = None
        with patch.object(main.time, 'sleep'):
            pos, stats, reason = main.sample_camera_point(camera, sensor, 'side', 1, 0)
        self.assertIsNone(stats)
        self.assertIn('BNO055', reason)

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
                    None, point, None, None, (0.022, 0.030, -0.01),
                    (0.042, 0.030, -0.01), None, KeyboardInterrupt]
                options = {} if view == 'side' else {'camera_view': view}
                main.run_record(output=Path(directory) / 'temp.csv', tracking_mode='camera',
                                use_mock=True, **options)
                self.assertEqual(tracker.call_args.kwargs['marker_offset_y'], 0.030)
                with (Path(directory) / 'scan.csv').open(encoding='utf-8') as f:
                    header, row, moved = csv.reader(f)
                self.assertEqual(header, ['timestamp', 'x', 'y', 'z', 'bx', 'by', 'bz'])
                self.assertEqual(list(map(float, row[1:])), expected)
                self.assertEqual(list(map(float, moved[1:])), [32, *expected[1:]])

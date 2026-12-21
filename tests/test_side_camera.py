import csv
import io
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

from magnetic_mapper import main
from magnetic_mapper.src import camera_tracker as ct
import numpy as np


class SideCameraTest(unittest.TestCase):
    def test_depth_calibration_preserves_xz(self):
        with patch.object(ct, '_CV2_AVAILABLE', True):
            camera = ct.BackgroundCameraTracker()
        scale = camera.calibrate_depth(.11, .20, 0, .06, .10)
        self.assertAlmostEqual(scale, 1.5)
        for raw, expected in [(0, 10), (.03, 55), (.06, 100)]:
            camera._tracker._detected = True
            camera._tracker._last_time = ct.time.time()
            camera._tracker.pos_x = .012
            camera._tracker.pos_y = .030
            camera._tracker.pos_z = -raw
            pos, _, _ = main.sample_camera_point(camera, None, 'side', 1, 0)
            self.assertEqual(pos, (12, expected, -30))
        with self.assertRaises(ValueError):
            camera.calibrate_depth(.11, .20, .06, .06, .10)

    def test_depth_samples_use_distinct_frames_and_median(self):
        with patch.object(ct, '_CV2_AVAILABLE', True):
            camera = ct.BackgroundCameraTracker()
        def frames(_):
            camera._tracker._last_time, camera._tracker.pos_z = next(sequence)
        sequence = iter([(2, -.01), (2, -.50), (3, -.90), (4, -.02)])
        camera._tracker._detected = True
        with patch.object(ct.time, 'time', return_value=1), patch.object(ct.time, 'sleep', side_effect=frames):
            self.assertAlmostEqual(camera.measure_depth(samples=3), .02)

    def test_side_field_axes(self):
        self.assertEqual(main.side_field((-100, 0, 0)), (0, 0, 100))
        self.assertEqual(main.side_field((0, 100, 0)), (100, 0, 0))
        self.assertEqual(main.side_field((0, 0, 100)), (0, -100, 0))

    def test_upright_marker_retry_restores_original_coordinates(self):
        frame = np.zeros((480, 640), dtype=np.uint8)
        frame[100, 200] = 255
        # 元画像の中心 (350, 220)、一辺40px。回転後の四隅を返す。
        rotated = np.array([[[279, 330], [279, 370], [239, 370], [239, 330]]],
                           dtype=np.float32)
        with patch.object(ct, '_CV2_AVAILABLE', True), patch.object(ct, '_detect_markers') as detect:
            detect.side_effect = [([], None), ([rotated], np.array([[0]]))]
            tracker = ct.CameraPositionTracker()
            pos = tracker.update_position(frame=frame)
            self.assertTrue(tracker.is_detected())
            self.assertEqual(detect.call_args.args[0][200, 379], 255)
            np.testing.assert_allclose(main.side_position(pos), (0.030, 0, -0.010))

    def test_sensor_follows_printed_bottom_edge(self):
        with patch.object(ct, '_CV2_AVAILABLE', True):
            tracker = ct.CameraPositionTracker()
        corners = np.array([[0, 0], [40, 0], [40, 40], [0, 40]], dtype=float)
        for turn, expected in enumerate([(0, .03), (-.03, 0), (0, -.03), (.03, 0)]):
            np.testing.assert_allclose(tracker._sensor_offset(np.roll(corners, -turn, axis=0)),
                                       expected)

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
        for view, expected in [('side', [12, 10, -30, 2, -3, -1]),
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

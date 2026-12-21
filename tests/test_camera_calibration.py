import io
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from magnetic_mapper import main
from magnetic_mapper.src import camera_tracker as ct


class CameraCalibrationTest(unittest.TestCase):
    def test_menu_save_partial_update_and_cancel(self):
        with TemporaryDirectory() as directory, patch.object(main, 'DATA_DIR', directory), \
                patch.object(main, 'BackgroundCameraTracker') as camera, \
                patch.object(main.time, 'sleep'), redirect_stdout(io.StringIO()):
            path, setup = main.camera_settings(0, 0, .04, .03)
            camera.return_value.measure_point.side_effect = [
                (0, 0, .01), (0, 0, .016), (.01, .02, .01),
                (.05, .025, .01), (.005, .06, .01)]
            with patch('builtins.input', side_effect=['2'] + ['']*7):
                main.run_calibration()
            profile = main.load_profile(path, setup)
            self.assertIn('depth', profile)
            self.assertIn('plane', profile)
            camera.return_value.measure_point.side_effect = [(0, 0, .01), (0, 0, .018)]
            with patch('builtins.input', return_value=''):
                main.run_calibration(target='y')
            updated = main.load_profile(path, setup)
            self.assertEqual(updated['plane'], profile['plane'])
            self.assertNotEqual(updated['depth'], profile['depth'])
            with patch('builtins.input', side_effect=KeyboardInterrupt):
                main.run_calibration(target='camera')
            self.assertEqual(main.load_profile(path, setup), updated)
            self.assertEqual(camera.return_value.stop.call_count, 3)
            camera.return_value.detected_position.side_effect = KeyboardInterrupt
            main.run_record(output=Path(directory)/'tmp.csv', tracking_mode='camera', use_mock=True)
            self.assertEqual(camera.return_value.profile, updated)

    def test_restarted_camera_and_tilted_axes(self):
        with patch.object(ct, '_CV2_AVAILABLE', True):
            camera = ct.BackgroundCameraTracker()
        camera.profile = dict(depth=main.fit_depth(.11, .20, .10, .01, .016),
                              plane=main.fit_plane((.01, .02, .01), (.05, .025, .01),
                                                   (.005, .06, .01), .05, .05))
        t = camera._tracker
        t._detected = True
        t.pos_z = 0  # 再起動後の初回検出位置が遠点でもYを復元
        for x, z, inv, expected in [(.01, .02, .01, (0, .01, 0)),
                                    (.05, .025, .016, (.05, .10, 0)),
                                    (.005, .06, .013, (0, .055, .05))]:
            t.pos_x, t.pos_y, t.inverse_px = x, -z, inv
            t._last_time = time.time()
            position = main.side_position(camera.detected_position())
            np.testing.assert_allclose(position, expected, atol=1e-9)

    def test_reject_invalid_points(self):
        with self.assertRaises(ValueError):
            main.fit_depth(.11, .20, .10, .016, .01)
        with self.assertRaises(ValueError):
            main.fit_plane((0, 0, .01), (.05, 0, .01), (.05, 0, .01), .05, .05)

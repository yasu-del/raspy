import csv
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from magnetic_mapper.src.recorder import DataRecorder


class CameraCsvTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "scan.csv"

    def test_camera_keeps_height_and_sample_order(self):
        recorder = DataRecorder(self.path, camera_mode=True, buffer_size=10)
        recorder.record((12.3, -4.5, 6), (1, 2, 3), "2026-01-01T12:00:00")
        recorder.record((12.3, -4.5, 9), (4, 5, 6), "2026-01-01T12:00:01")
        recorder.flush()
        with self.path.open(encoding="utf-8") as f:
            self.assertEqual(list(csv.reader(f)), [
                ["timestamp", "x", "y", "z", "bx", "by", "bz"],
                ["2026-01-01T12:00:00", "12.3", "-4.5", "6.0", "1.0", "2.0", "3.0"],
                ["2026-01-01T12:00:01", "12.3", "-4.5", "9.0", "4.0", "5.0", "6.0"],
            ])

    def test_default_keeps_grid_format(self):
        recorder = DataRecorder(self.path)
        recorder.record((1, 2, 0), (3, 4, 0))
        recorder.record((1, 2, 0), (5, 2, 0))
        with self.path.open(encoding="utf-8") as f:
            header, row = csv.reader(f)
        self.assertEqual(header, DataRecorder.CSV_HEADER)
        self.assertEqual(row[:5], ["2.0", "1.0", "4.0", "3.0", "0.0"])
        self.assertEqual(len(row), 18)

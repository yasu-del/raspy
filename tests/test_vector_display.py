import math
import unittest

from magnetic_mapper.src.visualizer import Camera3D, estimate_field_lines


class VectorDisplayTest(unittest.TestCase):
    def test_lines_follow_field_and_stop_at_gap(self):
        data = [dict(x=x, y=0, z=0, bx=5000, by=0, bz=0)
                for x in range(-20, 21) if abs(x) >= 8]
        lines = estimate_field_lines(data)
        self.assertTrue(lines)
        for line in lines:
            self.assertTrue(all(a[0] < b[0] for a, b in zip(line, line[1:])))
            self.assertGreater(line[0][0] * line[-1][0], 0)
        self.assertEqual(estimate_field_lines(data[:1]), [])

    def test_strong_vectors_fit_after_rotation(self):
        camera = Camera3D()
        for side in (True, False):
            camera.side_view = side
            for width, height in [(460, 570), (720, 430), (1200, 900)]:
                for size in (8, 34, 80):
                    camera.fit(width, height, 100, size * 1.25)
                    for angle in range(0, 360, 15):
                        camera.yaw = math.radians(angle)
                        camera.pitch = math.radians(angle / 2 - 90)
                        for sign in (-1, 1):
                            p = dict(x=sign*80, y=0, z=sign*60, bx=sign*8000,
                                     by=0, bz=sign*6000, b_total=10000)
                            x, y, depth = camera.vector_end(p, size, 10000)
                            self.assertTrue(5 < x < width - 105 and 5 < y < height - 5)
                            self.assertGreater(depth, 0.2)

    def test_zero_field_and_side_projection(self):
        camera = Camera3D()
        camera.side_view = True
        camera.fit(640, 480, 10, 45)
        p = dict(x=0, y=0, z=0, bx=0, by=0, bz=0, b_total=0)
        self.assertEqual(camera.vector_end(p, 34, 0), camera.project(0, 0, 0))
        p.update(bx=3000, bz=4000, b_total=5000)
        x, y, _ = camera.vector_end(p, 34, 5000)
        self.assertAlmostEqual(x - camera.center_x, 34 * 0.6)
        self.assertAlmostEqual(camera.center_y - y, 34 * 0.8)

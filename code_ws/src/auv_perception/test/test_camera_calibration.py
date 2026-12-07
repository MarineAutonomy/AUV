import os
import tempfile
import unittest

from auv_perception.camera_calibration import (
    CameraIntrinsicsSet,
    load_intrinsics_dir,
    parse_intrinsics_text,
    size_from_filename,
)
from auv_perception.vision import CameraConfig, CameraIntrinsics, CameraProjector

GOOD = """\
# comment
fx: 560.0
fy: 561.5
cx: 320.0
cy: 240.0
"""


def _write(d, name, text):
    with open(os.path.join(d, name), "w", encoding="utf-8") as fh:
        fh.write(text)


class ParseTest(unittest.TestCase):
    def test_parses_good_file(self):
        i = parse_intrinsics_text(GOOD, 640, 480)
        self.assertEqual((i.calib_width, i.calib_height), (640, 480))
        self.assertEqual((i.fx, i.fy, i.cx, i.cy), (560.0, 561.5, 320.0, 240.0))

    def test_rejects_bad_input(self):
        cases = {
            "missing key": GOOD.replace("fy: 561.5\n", ""),
            "unknown key": GOOD + "calib_width: 640\n",
            "duplicate key": GOOD + "fx: 600\n",
            "out of range": GOOD.replace("fx: 560.0", "fx: 0"),
            "not finite": GOOD.replace("cx: 320.0", "cx: nan"),
            "not a number": GOOD.replace("cx: 320.0", "cx: abc"),
            "no colon": GOOD + "fx 600\n",
            "principal point outside image": GOOD.replace("cx: 320.0", "cx: 700"),
        }
        for name, text in cases.items():
            with self.subTest(name), self.assertRaises(ValueError):
                parse_intrinsics_text(text, 640, 480, source=name)

    def test_file_name_size(self):
        self.assertEqual(size_from_filename("640x480.yaml"), (640, 480))
        for bad in ("640x480.yml", "x480.yaml", "640x.yaml", "8x8.yaml", "frontcam.yaml", "640x480.yaml.tmp"):
            self.assertIsNone(size_from_filename(bad), bad)


class SetTest(unittest.TestCase):
    def setUp(self):
        self.a = CameraIntrinsics(640, 480, 560.0, 560.0, 320.0, 240.0)
        self.b = CameraIntrinsics(1280, 720, 900.0, 905.0, 641.0, 359.0)
        self.s = CameraIntrinsicsSet({(640, 480): self.a, (1280, 720): self.b})

    def test_exact_size_uses_its_own_entry(self):
        self.assertEqual(self.s.scaled_to(1280, 720), (900.0, 905.0, 641.0, 359.0))
        self.assertEqual(self.s.scaled_to(640, 480), (560.0, 560.0, 320.0, 240.0))
        self.assertTrue(self.s.has_exact(1280, 720))

    def test_other_size_rescales_same_aspect_entry(self):
        # 320x240 is 4:3 like 640x480, not 16:9 like 1280x720
        self.assertFalse(self.s.has_exact(320, 240))
        self.assertEqual(self.s.scaled_to(320, 240), (280.0, 280.0, 160.0, 120.0))
        # 1920x1080 is 16:9, so it must scale from 1280x720 (x1.5), not from 640x480
        fx, fy, cx, cy = self.s.scaled_to(1920, 1080)
        self.assertAlmostEqual(fx, 1350.0)
        self.assertAlmostEqual(cx, 961.5)

    def test_empty_set_rejected(self):
        with self.assertRaises(ValueError):
            CameraIntrinsicsSet({})


class DirTest(unittest.TestCase):
    def test_loads_folder(self):
        with tempfile.TemporaryDirectory() as d:
            _write(d, "640x480.yaml", GOOD)
            _write(d, "1280x720.yaml", GOOD.replace("cx: 320.0", "cx: 640.0").replace("cy: 240.0", "cy: 360.0"))
            _write(d, "notes.txt", "ignored")
            s = load_intrinsics_dir(d)
            self.assertEqual(s.sizes(), [(640, 480), (1280, 720)])
            self.assertEqual(s.scaled_to(1280, 720)[2], 640.0)

    def test_errors_are_clear(self):
        with self.assertRaisesRegex(RuntimeError, "not found"):
            load_intrinsics_dir("/nonexistent/frontcam")
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(RuntimeError, "no <width>x<height>"):
                load_intrinsics_dir(d)
            _write(d, "front.yaml", GOOD)
            with self.assertRaisesRegex(ValueError, "file name must be"):
                load_intrinsics_dir(d)

    def test_repo_calibration_folders_load(self):
        repo = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
        for cam in ("frontcam", "bottomcam"):
            path = os.path.join(repo, "vehicle_data", "calibration", cam)
            if os.path.isdir(path):
                self.assertIn((640, 480), load_intrinsics_dir(path).sizes())


class ProjectorUsesLiveSizeTest(unittest.TestCase):
    def test_projector_accepts_a_set(self):
        s = CameraIntrinsicsSet(
            {
                (640, 480): CameraIntrinsics(640, 480, 560.0, 560.0, 320.0, 240.0),
                (1280, 720): CameraIntrinsics(1280, 720, 900.0, 900.0, 640.0, 360.0),
            }
        )
        proj = CameraProjector(CameraConfig(intrinsics=s))
        fx, fy, cx, cy = proj.cfg.intrinsics.scaled_to(1280, 720)
        self.assertEqual((fx, cx), (900.0, 640.0))


if __name__ == "__main__":
    unittest.main()

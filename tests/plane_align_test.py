from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'boards'))
from plane_align import BenchError, Pose, Target, align, locate_yellow


class VirtualArm:
    def __init__(self):
        self.current = Pose(52000, -180, 51000)
        self.actions = []

    def pose(self):
        return self.current

    def move(self, x, yaw, z):
        assert z == self.current.z
        self.current = Pose(x, yaw, z)
        self.actions.append(56)
        return self.current

    def action(self, code, x, yaw, z):
        assert code == 57 and z == self.current.z
        self.actions.append(code)


class VirtualCamera:
    def __init__(self, arm, clipped=False):
        self.arm = arm
        self.clipped = clipped

    def sample(self):
        pose = self.arm.pose()
        center = 320 + 5 * (pose.yaw + 180), 180 + (pose.x - 52000) / 80
        return None, Target(center, 2000, (10, 10, 50, 50), self.clipped)


class PlaneAlignTest(unittest.TestCase):
    def test_detect_one_yellow_piece(self):
        image = np.full((360, 640, 3), 245, np.uint8)
        cv2.circle(image, (420, 225), 28, (0, 205, 245), -1)
        self.assertEqual(locate_yellow(image).center, (420.0, 225.0))
        cv2.circle(image, (200, 220), 28, (0, 205, 245), -1)
        with self.assertRaises(BenchError):
            locate_yellow(image)

    def test_open_only_after_visual_alignment(self):
        arm = VirtualArm()
        camera = VirtualCamera(arm)
        align(arm, camera, {'z': 51000, 'pixel': [330, 205], 'area': 2000})
        self.assertEqual(arm.actions[-1], 57)
        self.assertEqual(arm.actions.count(57), 1)

    def test_wrong_height_or_clipped_target_does_not_move(self):
        arm = VirtualArm()
        with self.assertRaises(BenchError):
            align(arm, VirtualCamera(arm), {'z': 50000, 'pixel': [330, 205], 'area': 2000})
        with self.assertRaises(BenchError):
            align(arm, VirtualCamera(arm, clipped=True), {'z': 51000, 'pixel': [330, 205], 'area': 2000})
        self.assertEqual(arm.actions, [])


if __name__ == '__main__':
    unittest.main()

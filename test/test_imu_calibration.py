"""IMU補正の単位と不正入力の処理を確認する。"""
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from calibration_imu_core import correct_measurement


class ImuCorrectionTest(unittest.TestCase):
    """バイアス・各軸の倍率と共分散の対応を検査する。"""

    def test_correction_and_covariance(self):
        """共分散の非対角成分にも両軸の倍率をかける。"""
        accel, gyro, cov = correct_measurement(
            [1, 2, 3], [.1, .2, .3], [1, 2, 3, 2, 4, 5, 3, 5, 6],
            [.01, .02, .03], [.5, 1, 1.5], [2, 3, 4])
        self.assertEqual(accel, [1, 3, 6])
        for actual, expected in zip(gyro, [.09, .18, .27]):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(cov, [4, 12, 24, 12, 36, 60, 24, 60, 96])

    def test_unknown_covariance_and_invalid_samples(self):
        """未提供の共分散を保持し、無効な標本と感度を拒否する。"""
        args = ([1, 2, 3], [0, 0, 0], [-1] + [0] * 8, [0] * 3, [0] * 3, [1] * 3)
        self.assertEqual(correct_measurement(*args)[2], [-1] + [0] * 8)
        for invalid in (([math.nan, 0, 0], *args[1:]), (*args[:-1], [1, 0, 1])):
            with self.assertRaises(ValueError):
                correct_measurement(*invalid)


if __name__ == '__main__':
    unittest.main()

"""ROSなしで角度通過の一回選択と、完全な片道の境界を検証する。"""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from cloud_selection_core import AnglePassSelector, SweepBoundary


class CloudSelectionTest(unittest.TestCase):
    """同じ通過の重複、逆方向、初回の不完全区間、折返しノイズを検証する。"""

    def test_one_scan_per_forward_pass(self):
        """目標近傍は一度だけ採用し、逆方向の戻りでは採用しない。"""
        selector = AnglePassSelector(0.0, 0.07, 1)
        self.assertFalse(selector.select(-0.3, 1.0))
        self.assertTrue(selector.select(-0.03, 1.0))
        self.assertFalse(selector.select(0.03, 1.0))
        self.assertFalse(selector.select(0.3, 1.0))
        self.assertFalse(selector.select(0.03, -1.0))
        self.assertFalse(selector.select(-0.3, -1.0))
        self.assertTrue(selector.select(0.01, 1.0))

    def test_missed_window_and_invalid_values(self):
        """飛び越した角度や非有限値は採用しない。"""
        selector = AnglePassSelector(0.0, 0.07, -1)
        self.assertFalse(selector.select(0.2, -1.0))
        self.assertFalse(selector.select(-0.2, -1.0))
        self.assertFalse(selector.select(float('nan'), -1.0))
        self.assertTrue(selector.select(0.01, -1.0))
        with self.assertRaises(ValueError):
            AnglePassSelector(0.0, 0.0, 1)

    def test_complete_sweeps_only(self):
        """途中から始まった片道は捨て、次の折返し以降だけ完了とする。"""
        boundary = SweepBoundary(0.05)
        self.assertEqual(boundary.advance(0.5), (False, False))
        self.assertEqual(boundary.advance(-0.01), (False, False))
        self.assertEqual(boundary.advance(-0.5), (True, False))
        self.assertEqual(boundary.advance(-0.4), (False, False))
        self.assertEqual(boundary.advance(float('nan')), (False, False))
        self.assertEqual(boundary.advance(0.5), (True, True))
        self.assertEqual(boundary.advance(-0.5), (True, True))
        # 欠測で状態を作り直した場合も、不完全区間を配信しない。
        boundary = SweepBoundary(0.05)
        self.assertEqual(boundary.advance(-0.5), (False, False))
        self.assertEqual(boundary.advance(0.5), (True, False))


if __name__ == '__main__':
    unittest.main()

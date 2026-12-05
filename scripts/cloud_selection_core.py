"""首振り角度によるスキャン選択と片道区間の境界をROS非依存で判定する。

時刻はs、角度はrad、角速度はrad/s。入力時刻は厳密な昇順を前提とする。
"""

import math


class AnglePassSelector:
    """指定角度を指定方向へ通過する際、許容幅内のスキャンを一つ選ぶ。"""

    def __init__(self, target, tolerance, direction):
        """目標角[rad]、正の許容幅[rad]、方向（+1/-1）を設定する。"""
        if not math.isfinite(target) or not math.isfinite(tolerance) or tolerance <= 0:
            raise ValueError('target must be finite and tolerance must be positive')
        if direction not in (-1, 1):
            raise ValueError('direction must be +1 or -1')
        self.target = target
        self.tolerance = tolerance
        self.direction = direction
        self.armed = True

    def select(self, angle, velocity):
        """角度[rad]と角速度[rad/s]から、この通過の採用可否を返す。

        有限値だけを受け付ける。再採用には目標から許容幅の2倍を超えて
        離れる必要がある。スキャン間で許容幅を飛び越した場合は採用しない。
        """
        if not math.isfinite(angle) or not math.isfinite(velocity):
            return False
        distance = abs(angle - self.target)
        if distance > self.tolerance * 2:
            self.armed = True
        if self.armed and distance <= self.tolerance and velocity * self.direction > 0:
            self.armed = False
            return True
        return False


class SweepBoundary:
    """角速度の符号が反転したときに、完了した片道区間を通知する。"""

    def __init__(self, velocity_threshold):
        """折り返し付近を除外する正の角速度しきい値[rad/s]を設定する。"""
        if not math.isfinite(velocity_threshold) or velocity_threshold <= 0:
            raise ValueError('velocity threshold must be positive')
        self.threshold = velocity_threshold
        self.direction = 0
        self.has_start = False

    def advance(self, velocity):
        """角速度[rad/s]を受け、区間切替・片道完了の組を返す。

        最初の区間は開始位置が不明なので完了を通知しない。
        しきい値以下・非有限値では区間を切り替えない。
        """
        if not math.isfinite(velocity) or abs(velocity) <= self.threshold:
            return False, False
        direction = 1 if velocity > 0 else -1
        if self.direction == 0:
            self.direction = direction
            return False, False
        if direction == self.direction:
            return False, False
        complete = self.has_start
        self.has_start = True
        self.direction = direction
        return True, complete

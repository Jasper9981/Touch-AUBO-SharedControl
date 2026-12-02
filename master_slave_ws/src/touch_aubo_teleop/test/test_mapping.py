import math
import unittest
from touch_aubo_teleop.mapping import PositionMapper


class MappingTests(unittest.TestCase):
    """验证相对位移映射、离合重新对齐、故障锁定和目标限幅。"""
    def setUp(self):
        self.m = PositionMapper()
        self.slave = (0.3, 0, 0.4)

    def test_start_pressed_does_not_arm(self):
        self.assertIsNone(self.m.update((0, 0, 0), self.slave, True))

    def test_anchor_axis_and_units(self):
        self.m.update((0, 0, 0), self.slave, False)
        self.assertEqual(self.m.update((0.02, 0, 0), self.slave, True), self.slave)
        target = self.m.update((0.024, 0, 0), self.slave, True)
        self.assertAlmostEqual(target[1], -0.002)

    def test_release_reanchors_without_jump(self):
        self.m.update((0, 0, 0), self.slave, False)
        self.m.update((0, 0, 0), self.slave, True)
        self.m.update((0.01, 0, 0), self.slave, True)
        self.m.update((0.1, 0, 0), self.slave, False)
        self.assertEqual(self.m.update((0.2, 0, 0), self.slave, True), self.slave)

    def test_fault_requires_release(self):
        self.m.update((0, 0, 0), self.slave, False)
        self.m.update((0, 0, 0), self.slave, True)
        self.assertIsNone(self.m.update((1, 0, 0), self.slave, True))
        self.assertIsNone(self.m.update((0, 0, 0), self.slave, True))

    def test_target_limits(self):
        m = PositionMapper(master_jump=10)
        m.update((0, 0, 0), self.slave, False)
        m.update((0, 0, 0), self.slave, True)
        target = m.update((1, 1, 1), self.slave, True)
        self.assertLessEqual(math.dist(target, self.slave), 0.00500001)
        # 模拟从端反复追赶目标后，最终位置仍须满足本次会话的偏移半径限制。
        for _ in range(30):
            target = m.update((1, 1, 1), target, True)
        self.assertLessEqual(math.dist(target, self.slave), 0.08000001)

    def test_nonfinite_rejected(self):
        with self.assertRaises(ValueError):
            self.m.update((float('nan'), 0, 0), self.slave, False)

    def test_invalid_parameters(self):
        for params in ({'scale': -1}, {'step': 0}, {'axes': [0, 0, 1]}, {'signs': [0, 1, 1]}):
            with self.assertRaises(ValueError):
                PositionMapper(**params)


if __name__ == '__main__':
    unittest.main()

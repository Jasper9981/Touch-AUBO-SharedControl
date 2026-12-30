"""Small deterministic checks with no data, pretrained weights or hardware."""
import unittest
import numpy as np
import torch
from devices import aubo_path
from interface.anchor import Anchor, limit
from interface.controllers import Controller, agent, task

class Tests(unittest.TestCase):
    def test_kinematics(self):
        p = np.array([[.25, .045], [.2, .15], [.31, .42]])
        _, actual = aubo_path(p)
        np.testing.assert_allclose(actual, p, atol=1.e-8)

    def test_clutch(self):
        anchor = Anchor(np.array([.25, .045]))
        np.testing.assert_allclose(anchor.step(np.array([0., 1.])), [0., .375])
        np.testing.assert_allclose(anchor.step(np.array([0., 1.])), [0., 0.])
        np.testing.assert_allclose(anchor.step(np.array([0., 21.])), [0., 1.])
        np.testing.assert_allclose(anchor.step(np.array([0., 21.])), [0., 0.])
        self.assertTrue(np.array_equal(Anchor(np.array([.29, .16])).step(np.zeros(2)), np.zeros(2)))
        np.testing.assert_allclose(limit([0., 1.], [.2, 0.]), [0., .2])

    def test_direct(self):
        scene = task.scene(1100001)
        ctrl = Controller('dc')
        h = np.array([0., .4])
        a = ctrl.step(scene.start, h, scene.goals, scene.obstacle, scene.start, 0)
        np.testing.assert_allclose(a, h)

    def test_ablation_structure(self):
        torch.manual_seed(42)
        for method, width, joint in [('cancel', 2, True), ('cancel1', 1, True),
                                     ('cancelS', 2, False), ('compact', 1, False)]:
            name = agent.FOLLOW[method]
            net = agent.Model(name)
            self.assertEqual(name.startswith('joint'), joint)
            self.assertEqual(len(agent.Value(net.name).qs), width)
            self.assertTrue(all(torch.isfinite(p).all() for p in agent.Value(name).parameters()))

if __name__ == '__main__':
    unittest.main(verbosity=2)

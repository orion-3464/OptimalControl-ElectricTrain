import unittest
import numpy as np
from model import design, replay, TIME, boundary


class TrainTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.control = design()

    def test_feedforward(self):
        z = self.control[0](TIME)
        np.testing.assert_allclose(boundary(z[:,0], z[:,-1]), 0, atol=1e-7)
        np.testing.assert_allclose(replay(self.control, 0, False)[:2], z[:2], atol=2e-6)

    def test_perturbations(self):
        for start in [-1, -.5, .5, 1]:
            x, v, u = replay(self.control, start)
            self.assertLessEqual(max(abs(u)), 2)
            self.assertLess(abs(x[-1]-10), abs(start)/10)
            self.assertLess(abs(v[-1]), .05)

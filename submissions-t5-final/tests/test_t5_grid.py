import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tasks'))
from t5_grid import EvidenceGrid, clean_ranges


class GridTests(unittest.TestCase):
    def setUp(self):
        self.g = EvidenceGrid(100, 0.05)
        self.rot = np.eye(3)
        self.zero = np.zeros(3)

    def integrate(self, ranges):
        return self.g.integrate(ranges, 0., 0.1, 2., self.zero, self.rot)

    def at(self, x, y=0.):
        ix, iy = np.floor((np.array([x,y])-self.g.origin)/self.g.resolution).astype(int)
        return self.g.occupancy()[iy,ix]

    def test_confirm_then_clear(self):
        self.assertEqual(self.at(1.), 45)
        self.integrate([1.])
        self.assertEqual(self.at(1.), 65)
        self.integrate([1.])
        self.assertEqual(self.at(1.), 100)
        self.assertEqual(self.at(.5), 0)
        for _ in range(4): self.integrate([np.inf])
        self.assertEqual(self.at(1.), 0)

    def test_invalid_not_free(self):
        self.integrate([1.]); self.integrate([1.])
        self.assertFalse(self.integrate([np.nan]))
        self.assertEqual(self.at(1.), 100)

    def test_reset(self):
        self.integrate([1.]); self.g.reset()
        self.assertTrue(np.all(self.g.occupancy() == 45))

    def test_self_filter_and_keep_wall(self):
        r = clean_ranges([.04, 1., np.inf, .001], 0., .1, .02, 10.,
                         [.22,0,.11], self.rot, [.22,0,.11], self.rot)
        self.assertTrue(np.isnan(r[0])); self.assertEqual(r[1],1.)
        self.assertTrue(np.isposinf(r[2])); self.assertTrue(np.isnan(r[3]))

    def test_ground_filter(self):
        angle = .35
        rot = np.array([[np.cos(angle),0,np.sin(angle)],[0,1,0],[-np.sin(angle),0,np.cos(angle)]])
        r = clean_ranges([1.5], 0., .1, .02, 10., [.22,0,.11], self.rot,
                         [.22,0,.11], rot)
        self.assertTrue(np.isnan(r[0]))

    def test_out_of_bounds(self):
        self.g.integrate([9.], 0., .1, 10., self.zero, self.rot)
        self.assertEqual(self.g.occupancy().shape,(100,100))

if __name__ == '__main__': unittest.main()

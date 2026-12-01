import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tasks"))
from t5_scan_odometry import CourseOdometry, planar_points


def room():
    line = np.linspace(-2, 2, 121)
    pts = np.concatenate([np.c_[line, np.full_like(line, .55)],
                          np.c_[line, np.full_like(line, -.55)],
                          np.c_[np.full_like(line, 2.), line]])
    return pts, np.arange(len(pts))


class CourseTests(unittest.TestCase):
    def test_translation(self):
        points, idx = room()
        core = CourseOdometry()
        self.assertTrue(core.update_scan(points, idx, 0., 0.))
        for i in range(1, 21):
            offset = np.array([i*.017, 0.])
            self.assertTrue(core.update_scan(points-offset, idx, 0., i*.1, [.2,0.]))
        np.testing.assert_allclose(core.position, [.34,0.], atol=.02)
        self.assertGreater(core.velocity[0], .12)

    def test_reject_empty_and_duplicate(self):
        points, idx = room()
        core = CourseOdometry()
        core.update_scan(points, idx, 0., 0.)
        self.assertFalse(core.update_scan(points, idx, 0., 0.))
        self.assertFalse(core.update_scan(np.empty((0,2)), np.empty(0), 0., .1, [.2,0.]))
        np.testing.assert_allclose(core.position, [0.,0.])

    def test_corridor_prior(self):
        line = np.linspace(-3,3,200)
        points = np.r_[np.c_[line,np.full_like(line,.5)],np.c_[line,np.full_like(line,-.5)]]
        idx = np.arange(len(points))
        core = CourseOdometry()
        core.update_scan(points,idx,0.,0.)
        for i in range(1,11):
            self.assertTrue(core.update_scan(points-[.017*i,0],idx,0.,i*.1,[.2,0.]))
        np.testing.assert_allclose(core.position, [.17,0.],atol=.025)

    def test_filter(self):
        p, i = planar_points([.13,1.,np.inf],0.,.1,.02,20.,np.eye(3))
        self.assertEqual(list(i),[1])
        self.assertEqual(p.shape,(1,2))


if __name__ == "__main__":
    unittest.main()

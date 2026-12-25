"""Fast regression tests using the saved PCT and Hybrid A* results."""

import unittest
import numpy as np
from terrain import ROOT, select, LEVELS
from hybrid import trace, search


class Garage(unittest.TestCase):
    def test_links_and_curvature(self):
        for prefix, sides in [("", [1, 1]), ("cross_", [1, -1])]:
            for kind in ["candidate", "drive"]:
                a = np.loadtxt(ROOT / (prefix + kind + ".csv"), delimiter=",")
                self.assertEqual([np.sign(r.entry[1]) for r in select(a)], sides)
            self.assertTrue(
                np.allclose(a[[0, -1], :3], [[0, 0, 0], [0, 0, LEVELS[-1]]])
            )
            self.assertLess(abs(a[:, 4]).max(), 0.48)
            self.assertLess(
                np.linalg.norm(np.diff(a[:, :3], axis=0), axis=1).max(), 0.06
            )
            self.assertGreater(
                np.min(
                    np.diff(a[:, :2], axis=0)[:, 0] * np.cos(a[:-1, 3])
                    + np.diff(a[:, :2], axis=0)[:, 1] * np.sin(a[:-1, 3])
                ),
                0,
            )

    def test_wrong_ramp_and_backtrack(self):
        a = np.loadtxt(ROOT / "cross_candidate.csv", delimiter=",")
        i = np.argmin(abs(a[:, 2] - 3.5))
        wrong = a.copy()
        wrong[i, 1] = 10
        with self.assertRaises(ValueError):
            select(wrong)
        back = np.vstack((a[:i], a[i : i - 15 : -1], a[i - 15 :]))
        with self.assertRaises(ValueError):
            select(back)

    def test_deck_count(self):
        path = np.loadtxt(ROOT / "drive.csv", delimiter=",")
        for floor in (1, 2, 3):
            partial = path[path[:, 2] <= LEVELS[floor - 1]]
            self.assertEqual(len(select(partial, floor - 1)), floor - 1)

    def test_user_goal(self):
        from goal import destination

        np.testing.assert_allclose(destination(2, 4, 5, -180), [4, 5, np.pi])
        for pose in [(0, 4, 5, 0), (1, 0, 0, 0), (3, 30, 0, 0), (2, 0, 0, np.nan)]:
            with self.assertRaises(ValueError):
                destination(*pose)

    def test_blocked_goal(self):
        with self.assertRaises(ValueError):
            search((0.0, 0.0, 0.0), (4.0, 0.0, 0.0), np.zeros((800, 640)))

    def test_half_turn(self):
        for sign in [1.0, -1.0]:
            end = trace((0.0, 0.0, 0.0), sign / 2, np.pi * 2)[-1]
            np.testing.assert_allclose(end, [0.0, 4 * sign, np.pi * sign], atol=1e-7)


if __name__ == "__main__":
    unittest.main()

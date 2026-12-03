import math
import unittest

import numpy as np
import transforms3d as t3d

from teleop import Teleop


def user_rotation(teleop):
    return teleop._Teleop__offset_user_orientation[:3, :3]


class TestUserRotation(unittest.TestCase):
    def test_yaw_offset_is_unchanged_by_default(self):
        teleop = Teleop(offset_user_orientation=1.1)
        np.testing.assert_allclose(user_rotation(teleop), t3d.euler.euler2mat(0, 0, 1.1))

    def test_full_rotation_replaces_the_yaw_offset(self):
        rotation = t3d.euler.euler2mat(0, math.radians(45), math.radians(-90)).T
        teleop = Teleop(offset_user_orientation=1.1, offset_user_rotation=rotation)
        np.testing.assert_allclose(user_rotation(teleop), rotation)

    def test_rejects_a_matrix_that_is_not_a_rotation(self):
        for matrix in (np.eye(2), np.diag([1.0, 1.0, 2.0]), np.diag([1.0, 1.0, -1.0])):
            with self.subTest(matrix=matrix.tolist()), self.assertRaises(ValueError):
                Teleop(offset_user_rotation=matrix)


if __name__ == "__main__":
    unittest.main()

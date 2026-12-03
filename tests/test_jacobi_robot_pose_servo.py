import unittest
from pathlib import Path

import numpy as np

try:
    from teleop.utils.jacobi_robot import JacobiRobot
except ImportError as error:
    JacobiRobot = None
    JACOBI_IMPORT_ERROR = error
else:
    JACOBI_IMPORT_ERROR = None

URDF_PATH = Path(__file__).resolve().parents[1] / "teleop" / "utils" / "lite6.urdf"
START = {"joint2": 0.5, "joint3": 1.0, "joint5": 0.5}


class TestJacobiRobotPoseServoVelocityCap(unittest.TestCase):
    def setUp(self):
        if JacobiRobot is None:
            self.skipTest(
                f"JacobiRobot dependencies are unavailable: {JACOBI_IMPORT_ERROR}"
            )

    def _robot(self):
        robot = JacobiRobot(str(URDF_PATH), ee_link="link6", max_joint_vel=1.0)
        for name, position in START.items():
            robot.set_joint_position(name, position)
        return robot

    def _far_target(self, robot):
        # 30 cm away: at gain 20 it needs joints far faster than 1 rad/s.
        target = robot.get_ee_pose().copy()
        target[:3, 3] += np.array([0.0, 0.3, 0.0])
        return target

    def test_too_fast_step_moves_toward_target_at_the_velocity_cap(self):
        robot = self._robot()
        target = self._far_target(robot)
        q = robot.q.copy()

        def distance():
            return np.linalg.norm(robot.get_ee_pose()[:3, 3] - target[:3, 3])

        before = distance()
        robot.servo_to_pose(target, dt=0.01)

        self.assertFalse(np.array_equal(robot.q, q))
        self.assertAlmostEqual(np.max(np.abs(robot.dq)), 1.0)
        self.assertLess(distance(), before)

        for _ in range(300):
            robot.servo_to_pose(target, dt=0.01)
            self.assertLessEqual(np.max(np.abs(robot.dq)), 1.0 + 1e-9)
        self.assertLess(distance(), 0.01)


if __name__ == "__main__":
    unittest.main()

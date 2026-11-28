"""The weight a grasp adds at the wrist (Grab weighs the grasp: the wrist force before closing and after lifting)"""
import unittest
from types import SimpleNamespace

from robot_smach_states.manipulation.grab import grasp_load, wrist_force


class TestGraspLoad(unittest.TestCase):
    def test_the_change_of_the_wrist_force(self):
        self.assertAlmostEqual(1.0, grasp_load([0.4, -0.2, 7.9], [0.4, -0.2, 8.9]))  # an apple of about 100 g
        self.assertAlmostEqual(0.0, grasp_load([0.4, -0.2, 7.9], [0.4, -0.2, 7.9]))  # closed on nothing

    def test_a_missing_reading_gives_no_weight(self):
        self.assertIsNone(grasp_load(None, [0.0, 0.0, 1.0]))
        self.assertIsNone(grasp_load([0.0, 0.0, 1.0], None))

    def test_an_arm_without_force_sensor_gives_no_reading(self):
        robot = SimpleNamespace(base_link_frame="hero/base_link", tf_buffer=None)
        self.assertIsNone(wrist_force(robot, SimpleNamespace(_arm=SimpleNamespace(parts={}))))
        sensor = SimpleNamespace(measure_force_in=lambda frame, tf_buffer: [0.0, 0.0, -7.9] if frame else None)
        arm = SimpleNamespace(_arm=SimpleNamespace(parts={"force_sensor": sensor}))
        self.assertEqual([0.0, 0.0, -7.9], wrist_force(robot, arm))  # in the base frame


if __name__ == '__main__':
    unittest.main()

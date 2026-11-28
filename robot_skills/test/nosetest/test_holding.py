"""
Whether an arm holds an object, as its sensors tell (robot_skills.arm.holding and Arm.sensed_holding): HERO by the
finger opening and the grasp's weight, AMIGO by its grasp sensor, an arm without such sensors unknown.
"""
import unittest
from types import SimpleNamespace

from robot_skills.arm.arms import Arm
from robot_skills.arm.grasp_sensor import GripperMeasurement
from robot_skills.arm.holding import holding_from_opening_and_weight

HOLDING, EMPTY, UNKNOWN = GripperMeasurement.HOLDING, GripperMeasurement.EMPTY, GripperMeasurement.UNKNOWN
#: HERO's simulator calibration (hero_bringup parameters/simulator/grasp_check.yaml)
SIM = {"closed_empty_position": -0.08, "min_opening_above_closed": 0.05, "min_load_newton": 0.5}


class TestOpeningAndWeight(unittest.TestCase):
    def test_fingers_stopped_part_way_and_weight_added_is_holding(self):
        self.assertEqual(HOLDING, holding_from_opening_and_weight(0.005, 1.85, SIM))  # the apple in Gazebo

    def test_fingers_fully_closed_is_empty_whatever_the_weight(self):
        self.assertEqual(EMPTY, holding_from_opening_and_weight(-0.08, 1.85, SIM))
        self.assertEqual(EMPTY, holding_from_opening_and_weight(-0.05, None, SIM))  # within the margin of closed

    def test_part_way_without_enough_weight_is_unknown(self):
        self.assertEqual(UNKNOWN, holding_from_opening_and_weight(0.04, 0.2, SIM))  # very light, or caught on
        self.assertEqual(UNKNOWN, holding_from_opening_and_weight(0.04, None, SIM))  # no force sensor

    def test_no_reading_or_no_calibration_is_unknown(self):
        self.assertEqual(UNKNOWN, holding_from_opening_and_weight(None, 1.85, SIM))
        self.assertEqual(UNKNOWN, holding_from_opening_and_weight(0.04, 1.85, {}))


def arm(parts, calibration=None):
    """An arm with the given parts, as Arm.sensed_holding sees it (no ROS: the calibration is given)"""
    return SimpleNamespace(name="arm_center", parts=parts, load_param=lambda name, default: calibration or default)


class TestSensedHolding(unittest.TestCase):
    def test_hero_finger_opening_and_weight(self):
        parts = {"gripper": SimpleNamespace(grasp_load_newton=1.85),
                 "gripper_position_detector": SimpleNamespace(detect=lambda: 0.005)}
        self.assertEqual(HOLDING, Arm.sensed_holding(arm(parts, SIM)))
        self.assertEqual(UNKNOWN, Arm.sensed_holding(arm(parts)))  # no calibration for this robot

    def test_amigo_grasp_sensor(self):
        measurement = SimpleNamespace(is_holding=False, is_empty=True)
        parts = {"gripper": SimpleNamespace(grasp_sensor=SimpleNamespace(object_in_gripper_measurement=measurement))}
        self.assertEqual(EMPTY, Arm.sensed_holding(arm(parts)))

    def test_an_arm_without_grasp_sensing_is_unknown(self):
        self.assertEqual(UNKNOWN, Arm.sensed_holding(arm({"gripper": SimpleNamespace()})))


if __name__ == '__main__':
    unittest.main()

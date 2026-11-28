"""ForceSensor.measure_force_in: the wrist force expressed in another frame, so readings in other hand poses compare"""
import math
import unittest
from types import SimpleNamespace
from unittest import mock

from robot_skills.arm.force_sensor import ForceSensor


def reading(x, y, z, frame="wrist_ft_sensor_frame"):
    return SimpleNamespace(header=SimpleNamespace(frame_id=frame),
                           wrench=SimpleNamespace(force=SimpleNamespace(x=x, y=y, z=z)))


def tf_buffer_turning(about_x_degrees):
    """A tf buffer whose transform from the sensor frame to the base turns about x by the given angle"""
    half = math.radians(about_x_degrees) / 2.0
    rotation = SimpleNamespace(x=math.sin(half), y=0.0, z=0.0, w=math.cos(half))
    return SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(transform=SimpleNamespace(rotation=rotation)))


class TestMeasureForceIn(unittest.TestCase):
    def setUp(self):
        self.sensor = ForceSensor.__new__(ForceSensor)  # no ROS: the readings are given below
        self.sensor._topic = "/hero/wrist_wrench/raw"

    def test_the_hands_weight_points_down_in_the_base_frame_whatever_the_hand_pose(self):
        # level hand: the sensor's z is the base's z; hand turned 90 degrees about x: the weight is along the sensor's y
        with mock.patch.object(ForceSensor, "_readings", return_value=[reading(0.0, 0.0, -5.0)]):
            level = self.sensor.measure_force_in("base_link", tf_buffer_turning(0))
        with mock.patch.object(ForceSensor, "_readings", return_value=[reading(0.0, -5.0, 0.0)]):
            turned = self.sensor.measure_force_in("base_link", tf_buffer_turning(90))
        for a, b in zip(level, turned):
            self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(-5.0, level[2])

    def test_averaged_and_none_without_readings(self):
        with mock.patch.object(ForceSensor, "_readings", return_value=[reading(0, 0, -4.0), reading(0, 0, -6.0)]):
            self.assertAlmostEqual(-5.0, self.sensor.measure_force_in("base_link", tf_buffer_turning(0))[2])
        with mock.patch.object(ForceSensor, "_readings", return_value=[]):
            self.assertIsNone(self.sensor.measure_force_in("base_link", tf_buffer_turning(0)))


if __name__ == '__main__':
    unittest.main()

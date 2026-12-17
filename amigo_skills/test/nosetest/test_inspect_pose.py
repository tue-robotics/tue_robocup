import unittest
from types import SimpleNamespace
from unittest import mock

import PyKDL as kdl

from amigo_skills import Amigo


class TestInspectPose(unittest.TestCase):
    """AMIGO's spindle height to look at a point (moved from look_at_segmentation_area, where it was by name)"""

    def spindle_for(self, z, upper_limit=0.4):
        amigo = SimpleNamespace(torso=mock.MagicMock(upper_limit=[upper_limit]))
        self.assertTrue(Amigo.move_to_inspect_pose(amigo, kdl.Vector(1.0, 2.0, z)))
        amigo.torso.wait_for_motion_done.assert_called_once_with()
        (goal,), kwargs = amigo.torso._send_goal.call_args
        self.assertEqual({"timeout": 0}, kwargs)
        return round(goal[0], 3)

    def test_a_table_top(self):
        self.assertEqual(0.35, self.spindle_for(0.76))

    def test_a_low_area_keeps_the_arms_free(self):
        self.assertEqual(0.15, self.spindle_for(0.2))

    def test_a_high_shelf_is_the_upper_limit(self):
        self.assertEqual(0.4, self.spindle_for(1.5))


if __name__ == "__main__":
    unittest.main()

import unittest

import mock

from robot_skills.api import Api


class TestShowImage(unittest.TestCase):
    """area 11: get_rgb_depth_caminfo gives (None, None, None) when no frame came after the call (#31)"""

    def setUp(self):
        self.api = Api.__new__(Api)  # without the ROS connections of the constructor
        self.api._show_image = mock.Mock()

    def test_without_an_image_nothing_is_shown(self):
        with mock.patch("rospy.logwarn") as logwarn:
            self.api.show_image_from_msg(None, 2.0)
        self.api._show_image.assert_not_called()
        logwarn.assert_called_once()


if __name__ == "__main__":
    unittest.main()

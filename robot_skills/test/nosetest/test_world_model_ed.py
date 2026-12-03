import unittest

import mock
import rospy

from robot_skills.world_model_ed import ED, GetEntityInfoResponse


class TestGetEntityInfo(unittest.TestCase):
    """ED.get_entity_info asks ED's gui server by the service's own field name (regression: it sent uuid=)"""

    def setUp(self):
        self.ed = ED.__new__(ED)  # without the ROS connections of the constructor
        self.ed._ed_entity_info_query_srv = mock.Mock(return_value=GetEntityInfoResponse(type="coke"))

    def test_asks_by_id_with_a_border(self):
        self.assertEqual("coke", self.ed.get_entity_info("coke-1").type)
        self.ed._ed_entity_info_query_srv.assert_called_once_with(id="coke-1", measurement_image_border=20)

    def test_an_unanswered_request_is_an_empty_response(self):
        self.ed._ed_entity_info_query_srv.side_effect = rospy.ServiceException("no ED")
        with mock.patch("rospy.logerr") as logerr:
            info = self.ed.get_entity_info("coke-1")
        self.assertEqual((b"", ""), (bytes(info.measurement_image_unmasked), info.type))
        self.assertIn("coke-1", logerr.call_args[0][0])


if __name__ == "__main__":
    unittest.main()

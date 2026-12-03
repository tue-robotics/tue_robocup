import logging
import unittest

import mock

from robot_skills.util.llm_logs import LLM_CLIENT_LOGGER, RospyHandler, forward_llm_client_logs


class TestForwardLlmClientLogs(unittest.TestCase):
    def setUp(self):
        self.logger = logging.getLogger(LLM_CLIENT_LOGGER)
        self.saved = (list(self.logger.handlers), self.logger.level, self.logger.propagate)

    def tearDown(self):
        self.logger.handlers, level, self.logger.propagate = self.saved
        self.logger.setLevel(level)

    def handlers(self):
        return [h for h in self.logger.handlers if isinstance(h, RospyHandler)]

    def test_outside_a_node_llm_client_keeps_python_warnings(self):
        forward_llm_client_logs()  # no rospy.init_node in a unit test
        self.assertEqual([], self.handlers())
        self.assertTrue(self.logger.propagate)

    def test_in_a_node_records_go_to_rospy_once_at_their_level(self):
        with mock.patch("rospy.core.is_initialized", return_value=True):
            forward_llm_client_logs()
            forward_llm_client_logs()  # a second user (planner and VLM part) adds no second handler
        self.assertEqual(1, len(self.handlers()))
        self.assertFalse(self.logger.propagate)
        with mock.patch("rospy.loginfo") as info, mock.patch("rospy.logwarn") as warn:
            self.logger.info("llm_client: job vlm, profile local: 0.50 s")
            self.logger.warning("llm_client: job planner: asking the local profile")
        info.assert_called_once_with("llm_client: job vlm, profile local: 0.50 s")
        warn.assert_called_once_with("llm_client: job planner: asking the local profile")


if __name__ == "__main__":
    unittest.main()

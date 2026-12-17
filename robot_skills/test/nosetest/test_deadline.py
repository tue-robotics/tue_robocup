"""
The Deadline of a step (LLM_PLANNING_DISCUSSION.md 37y): one moment in robot time, asked how much time is left.
"""

import unittest
from unittest import mock

from robot_skills.util import deadline as module
from robot_skills.util.deadline import Deadline


class TestDeadline(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        patcher = mock.patch.object(module, "robot_time", lambda: self.now)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_the_time_left_from_when_it_was_set(self):
        step = Deadline.in_seconds(120.0)
        self.now = 130.0
        self.assertEqual((90.0, False), (step.left(), step.passed()))
        self.now = 220.0
        self.assertTrue(step.passed())

    def test_earlier_keeps_time_for_what_comes_after(self):
        self.assertEqual(Deadline(180.0), Deadline.in_seconds(120.0).earlier(40.0))

    def test_or_sooner_takes_the_sooner(self):
        search, step = Deadline.in_seconds(60.0), Deadline.in_seconds(80.0)
        self.assertEqual(search, search.or_sooner(step))
        self.assertEqual(search, step.or_sooner(search))
        self.assertEqual(search, search.or_sooner(None))

    def test_never_has_no_limit(self):
        never = Deadline.never()
        self.assertEqual((float("inf"), False, None), (never.left(), never.passed(), never.timeout()))
        self.assertEqual(Deadline(5.0), never.or_sooner(Deadline(5.0)))

    def test_a_timeout_is_the_time_left_and_at_least_the_minimum(self):
        step = Deadline.in_seconds(10.0)
        self.assertEqual(10.0, step.timeout())
        self.now = 109.99  # a few milliseconds left: still a usable timeout, never 0
        self.assertEqual(module.MIN_TIMEOUT, step.timeout())
        self.now = 115.0
        self.assertEqual(module.MIN_TIMEOUT, step.timeout())


if __name__ == "__main__":
    unittest.main()

import threading
import unittest
from unittest import mock

import rospy

# Robot Skills
from robot_skills.mockbot import Mockbot

# Robot Smach States
from robot_smach_states.navigation import ForceDrive, NavigateTo

# The states sleep and read the time; without a ROS node, use the wall clock
rospy.rostime.set_rostime_initialized(True)


class TestForceDrive(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.robot = Mockbot()

    def test_force_drive(self):
        vx = 1
        vy = 1
        vth = 1
        duration = 2

        state = ForceDrive(self.robot, vx, vy, vth, duration)

        self.assertEqual(state.execute(), 'done')

        self.robot.base.force_drive.assert_called_with(vx, vy, vth, duration)


class Drive(NavigateTo):
    """A NavigateTo to a fixed goal (the constraints are mocks: the mock robot plans and drives without them)"""

    def __init__(self, robot):
        super(Drive, self).__init__(robot, lambda: (mock.Mock(), mock.Mock()), speak=False)


class TestHonestNavigation(unittest.TestCase):
    """NavigateTo says 'arrived' only when the local planner arrived (LLM_PLANNING_DISCUSSION.md 5d, increment 3b)"""

    def setUp(self):
        self.robot = Mockbot()
        self.status = self.robot.base.local_planner.getStatus

    def _drive(self, drive=None, preempt_after=None):
        """Run a drive in a thread; preempt it after `preempt_after` s if given. Returns the outcome (None: hangs)"""
        drive = drive or Drive(self.robot)
        outcomes = []
        thread = threading.Thread(target=lambda: outcomes.append(drive.execute()), daemon=True)
        thread.start()
        if preempt_after is not None:
            thread.join(preempt_after)
            drive.request_preempt()
        thread.join(15.0)
        return outcomes[0] if outcomes else None

    def test_arrives_when_the_local_planner_arrives(self):
        self.status.return_value = "arrived"
        self.assertEqual("arrived", self._drive())

    def test_a_local_planner_that_gives_up_is_not_an_arrival(self):
        self.status.return_value = "aborted"
        self.assertEqual("unreachable", self._drive())

    def test_a_stopped_drive_is_not_an_arrival(self):
        self.status.return_value = "controlling"  # driving, never arriving
        self.assertEqual("unreachable", self._drive(preempt_after=0.5))

    def test_a_goal_dropped_while_driving_is_planned_again(self):
        self.status.side_effect = ["idle"] + ["arrived"] * 20  # something cancelled the goal, the new one arrives
        drive = Drive(self.robot)
        self.assertEqual("arrived", self._drive(drive))
        self.assertEqual(2, self.robot.base.global_planner.getPlan.call_count)

    def test_a_goal_that_keeps_being_dropped_is_unreachable(self):
        self.status.return_value = "idle"
        self.assertEqual("unreachable", self._drive())
        self.assertEqual(4, self.robot.base.global_planner.getPlan.call_count)  # the first plan and 3 new ones

    def test_a_path_that_stays_blocked_is_unreachable(self):
        self.status.return_value = "blocked"
        drive = Drive(self.robot)
        drive._plan_blocked.max_new_plans = 1  # one new plan around the obstacle (3 s of waiting), then give up
        self.assertEqual("unreachable", self._drive(drive))
        self.assertEqual(1, drive._plan_blocked.new_plans_in_a_row)

        self.status.return_value = "arrived"  # the next drive starts counting from zero
        self.assertEqual("arrived", self._drive(drive))
        self.assertEqual(0, drive._plan_blocked.new_plans_in_a_row)


if __name__ == '__main__':
    unittest.main()

"""
Robot.reset and what it keeps: between the commands of GPSR the world model and an arm that holds something stay as
they are (known issue #19 of challenge_gpsr); without options every part is reset, as before.
"""
import unittest
from types import SimpleNamespace

import mock

from robot_skills.robot import Robot


def part():
    return SimpleNamespace(reset=mock.Mock(), parts={})


def arm(holding):
    gripper = SimpleNamespace(occupied_by=SimpleNamespace(uuid="apple-1") if holding else None, reset=mock.Mock())
    return SimpleNamespace(reset=mock.Mock(), gripper=gripper)


def robot(robot_name="mockbot"):
    """A robot as Robot.reset sees it: named parts, and the arms among them"""
    arms = {"left": arm(holding=True), "right": arm(holding=False)}
    parts = dict(arms, head=part(), ed=part(), torso=part())
    return SimpleNamespace(robot_name=robot_name, parts=parts, _arms=arms, _holds_something=Robot._holds_something)


def reset(fake, **options):
    Robot.reset(fake, **options)
    return {name: p.reset.called for name, p in fake.parts.items()}


class TestReset(unittest.TestCase):
    def test_without_options_every_part_is_reset(self):
        self.assertEqual({"left": True, "right": True, "head": True, "ed": True, "torso": True}, reset(robot()))

    def test_between_commands_the_world_model_and_a_holding_arm_are_kept(self):
        self.assertEqual({"left": False, "right": True, "head": True, "ed": False, "torso": True},
                         reset(robot(), keep_world_model=True, keep_held=True))

    def test_heros_torso_is_never_reset(self):
        self.assertFalse(reset(robot("hero"))["torso"])

    def test_the_mock_robot_has_what_reset_looks_at(self):
        """The fakes above match the real parts: the world model is named ed, an arm's gripper is arm.gripper"""
        from robot_skills import get_robot
        mockbot = get_robot("mockbot")
        self.assertIn("ed", mockbot.parts)
        for name, arm_part in mockbot._arms.items():
            self.assertIs(arm_part, mockbot.parts[name])
            self.assertFalse(Robot._holds_something(arm_part))
            arm_part.gripper.occupied_by = SimpleNamespace(uuid="apple-1")
            self.assertTrue(Robot._holds_something(arm_part))


if __name__ == "__main__":
    unittest.main()

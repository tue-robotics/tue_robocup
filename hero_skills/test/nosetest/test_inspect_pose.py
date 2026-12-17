import unittest
from types import SimpleNamespace
from unittest import mock

import PyKDL as kdl

from hero_skills import Hero


def fake_hero(arm_lift):
    """A HERO with its posing parameters, an arm, a base and its torso (the arm lift), standing at `arm_lift`"""
    arm = mock.MagicMock()
    arm._arm.default_configurations = {"arm_out_of_way": [0.60, -0.3, -1.57, -1.57, 0.0]}
    arm._arm.default_trajectories = {"prepare_grasp": [[0.01, -1.0, 0.0, -1.57, 0.0], [0.2, -1.5, 0.0, -1.57, 0.0]]}
    hero = SimpleNamespace(
        z_over=0.4,
        z_hh=0.9,
        torso_to_arm_ratio=2.0,
        z_arm_down=0.05,
        base=mock.MagicMock(),
        get_arm=mock.Mock(return_value=arm),
        go_to_driving_pose=mock.Mock(),
        torso=mock.MagicMock(upper_limit=[0.67]),  # hero_description skills.yaml
    )
    hero.torso.get_position.return_value = [arm_lift]
    return hero, arm


class TestInspectPose(unittest.TestCase):
    """HERO's pose to look at a point: the arm lift raises the head for a high one"""

    def test_a_high_point_raises_the_arm_lift_and_turns_the_robot(self):
        hero, arm = fake_hero(arm_lift=0.01)
        self.assertTrue(Hero.move_to_inspect_pose(hero, kdl.Vector(2.0, 1.0, 1.2)))  # the head to 1.6 m
        (pose,), _ = arm._arm._send_joint_trajectory.call_args
        self.assertAlmostEqual(0.67, pose[0][0])  # (1.6 - 0.9) x 2 = 1.4, at most the torso's upper limit 0.67
        hero.base.turn_towards.assert_called_once_with(2.0, 1.0, "map", 1.57)

    def test_the_arms_own_out_of_way_pose_is_kept(self):
        """It changed the arm's arm_out_of_way in place: every later arm_out_of_way (move_to_hmi_pose) raised the arm"""
        hero, arm = fake_hero(arm_lift=0.01)
        Hero.move_to_inspect_pose(hero, kdl.Vector(2.0, 1.0, 1.2))
        self.assertEqual([0.60, -0.3, -1.57, -1.57, 0.0], arm._arm.default_configurations["arm_out_of_way"])

    def test_a_low_point_from_the_normal_pose_moves_nothing(self):
        hero, arm = fake_hero(arm_lift=0.01)
        self.assertTrue(Hero.move_to_inspect_pose(hero, kdl.Vector(2.0, 1.0, 0.7)))
        hero.go_to_driving_pose.assert_not_called()
        arm._arm._send_joint_trajectory.assert_not_called()

    def test_a_low_point_after_a_high_one_lowers_the_arm(self):
        """area 11 simulation: the arm raised for the closet's top shelf filled the picture of the fridge after it"""
        hero, arm = fake_hero(arm_lift=0.69)
        self.assertTrue(Hero.move_to_inspect_pose(hero, kdl.Vector(2.0, 1.0, 0.7)))
        hero.go_to_driving_pose.assert_called_once_with()
        arm.wait_for_motion_done.assert_called_once_with()

    def test_a_high_pregrasp_keeps_the_arms_own_trajectory(self):
        """design review: as arm_out_of_way, prepare_grasp was changed in place, so a later low grasp raised the arm"""
        hero, arm = fake_hero(arm_lift=0.01)
        Hero.move_to_pregrasp_pose(hero, arm, kdl.Frame(kdl.Vector(2.0, 1.0, 1.2)).p)
        (pose,), _ = arm._arm._send_joint_trajectory.call_args
        self.assertAlmostEqual(0.67, pose[1][0])
        self.assertEqual([0.2, -1.5, 0.0, -1.57, 0.0], arm._arm.default_trajectories["prepare_grasp"][1])


if __name__ == "__main__":
    unittest.main()

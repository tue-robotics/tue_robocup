"""
FindPeople with the robot's attribute sources (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s), run on Mockbot: every person
is described by the VLM, who does not fit is dropped, and the attributes it could not check are written per person.
"""

import unittest

import mock
import PyKDL as kdl
import rospy
from ed.entity import Entity
from pykdl_ros import FrameStamped

from robot_skills.mockbot import Mockbot
from robot_smach_states.human_interaction.find_people_in_room import FindPeople
from robot_smach_states.util.designators import VariableDesignator


def person_at(uuid, x):
    return Entity(uuid, "person", "map", kdl.Frame(kdl.Vector(x, 0, 0)), None, {}, ["person"], rospy.Time(0))


class TestFindPeopleWithTheVlm(unittest.TestCase):
    def setUp(self):
        self.robot = Mockbot()
        self.robot.perception.person_attribute_sources = {"garment": "vlm"}
        self.robot.perception.get_rgb_depth_caminfo.return_value = ("rgb", "depth", "camera info")
        self.people = {"anna": person_at("anna", 3.0), "bob": person_at("bob", 1.0), "carl": person_at("carl", 2.0)}
        self.robot.ed.detect_people = mock.Mock(return_value=(True, list(self.people)))
        self.robot.ed.get_entity = lambda uuid=None: self.people[uuid]
        self.robot.base.get_location = lambda: FrameStamped(kdl.Frame(), rospy.Time(0), "map")
        for patcher in (mock.patch("rospy.Time.now", return_value=rospy.Time(0)), mock.patch("rospy.loginfo"),
                        mock.patch("rospy.logwarn")):  # fmt: skip
            patcher.start()
            self.addCleanup(patcher.stop)

    def find(self, attributes):
        found = VariableDesignator(resolve_type=[Entity])
        unchecked = VariableDesignator({}, resolve_type=dict)
        state = FindPeople(self.robot, found_people_designator=found.writeable, nearest=True, attributes=attributes,
                           unchecked_attributes_designator=unchecked.writeable)  # fmt: skip
        return state.execute(), [p.uuid for p in found.resolve() or []], unchecked.resolve()

    def test_who_fits_or_cannot_be_told_remains_nearest_first_with_what_was_not_checked(self):
        self.robot.vlm.descriptions = {"anna": {"garment": "jacket"}, "bob": {"garment": "sweater"}}  # carl: unknown
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))
        self.assertEqual({"carl": ["garment"], "anna": []}, unchecked)
        described = sorted(c[0][0].uuid for c in self.robot.vlm.describe.call_args_list)
        self.assertEqual(["anna", "bob", "carl"], described)  # everyone was asked (37r)

    def test_an_attribute_without_a_source_is_unchecked_for_everyone(self):
        self.robot.perception.person_attribute_sources = {}  # the people pipeline only: no garment
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["bob", "carl", "anna"]), (outcome, found))
        self.assertEqual({"bob": ["garment"], "carl": ["garment"], "anna": ["garment"]}, unchecked)
        self.robot.vlm.describe.assert_not_called()


if __name__ == "__main__":
    unittest.main()

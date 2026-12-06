"""
FindPeople on Mockbot:

- without attributes, as every challenge uses it: the people in view within the look distance, in the room when one is
  given, nearest first when asked; the VLM is never asked;
- with the robot's attribute sources (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s): every person is described by the
  VLM, who does not fit is dropped, and the attributes it could not check are written per person.
"""

import unittest

import mock
import PyKDL as kdl
import rospy
from ed.entity import Entity
from ed.volume import BoxVolume
from pykdl_ros import FrameStamped

from robot_skills.mockbot import Mockbot
from robot_smach_states.human_interaction.find_people_in_room import FindPeople
from robot_smach_states.util.designators import VariableDesignator


def person_at(uuid, x):
    return Entity(uuid, "person", "map", kdl.Frame(kdl.Vector(x, 0, 0)), None, {}, ["person"], rospy.Time(0))


class PeopleInView(unittest.TestCase):
    """Mockbot sees anna (3 m), bob (1 m) and carl (2 m) in front of it"""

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


class TestFindPeopleWithTheVlm(PeopleInView):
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


class TestFindPeopleWithoutAttributes(PeopleInView):
    """FindPeople as the other challenges use it (pinned before P4f changes how attributes are judged)"""

    def find_without_attributes(self, **kwargs):
        found = VariableDesignator(resolve_type=[Entity])
        outcome = FindPeople(self.robot, found_people_designator=found.writeable, **kwargs).execute()
        return outcome, [p.uuid for p in found.resolve() or []]

    def test_everyone_in_view_nearest_first(self):
        self.assertEqual(("found", ["bob", "carl", "anna"]), self.find_without_attributes(nearest=True))
        self.robot.vlm.describe.assert_not_called()

    def test_people_beyond_the_look_distance_are_left_out(self):
        self.assertEqual(("found", ["bob", "carl"]), self.find_without_attributes(nearest=True, look_distance=2.5))

    def test_only_the_people_in_the_room(self):
        room = Entity("kitchen", "room", "map", kdl.Frame(), None, {"in": BoxVolume(kdl.Vector(1.5, -1, -1),
                      kdl.Vector(5, 1, 3))}, [], rospy.Time(0))  # fmt: skip
        outcome, found = self.find_without_attributes(nearest=True, query_entity_designator=VariableDesignator(room))
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))

    def test_nobody_in_view_fails(self):
        self.robot.ed.detect_people = mock.Mock(return_value=(True, []))
        self.assertEqual(("failed", []), self.find_without_attributes(look_steps=1))


if __name__ == "__main__":
    unittest.main()

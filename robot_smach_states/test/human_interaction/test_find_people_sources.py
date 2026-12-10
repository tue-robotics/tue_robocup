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
from robot_smach_states.human_interaction.find_person_in_room import FindPersonInRoom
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
    def find(self, attributes, **kwargs):
        found = VariableDesignator(resolve_type=[Entity])
        unchecked = VariableDesignator({}, resolve_type=dict)
        state = FindPeople(self.robot, found_people_designator=found.writeable, nearest=True, attributes=attributes,
                           unchecked_attributes_designator=unchecked.writeable, look_steps=2, **kwargs)  # fmt: skip
        return state.execute(), [p.uuid for p in found.resolve() or []], unchecked.resolve()

    def described(self):
        return sorted(c[0][0].uuid for c in self.robot.vlm.describe.call_args_list)

    def test_a_confirmed_fit_wins_over_a_nearer_person_who_could_not_be_told(self):
        self.robot.vlm.descriptions = {"anna": {"garment": "jacket"}, "bob": {"garment": "sweater"}}  # carl: unknown
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["anna"]), (outcome, found))  # B1: carl is nearer, but anna surely fits
        self.assertEqual({"anna": []}, unchecked)
        self.assertEqual(["anna", "bob", "carl"], self.described())  # everyone was asked (37r)
        self.assertEqual(1, self.robot.head.look_at_point.call_count)  # found at the first look

    def test_someone_who_might_fit_only_after_the_whole_search_and_a_second_look(self):
        self.robot.vlm.descriptions = {"bob": {"garment": "sweater"}}  # anna and carl: unknown
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))  # nearest first
        self.assertEqual({"carl": ["garment"], "anna": ["garment"]}, unchecked)
        self.assertEqual(3, self.robot.head.look_at_point.call_count)  # both looks, then the look again

    def test_nothing_of_anyone_told_is_not_found(self):
        outcome, found, _ = self.find({"garment": "jacket"})  # the model answers unknown for everyone
        self.assertEqual(("failed", []), (outcome, found))

    def test_an_attribute_without_a_source_is_unchecked_for_everyone(self):
        self.robot.perception.person_attribute_sources = {}  # the people pipeline only: no garment
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["bob", "carl", "anna"]), (outcome, found))
        self.assertEqual({"bob": ["garment"], "carl": ["garment"], "anna": ["garment"]}, unchecked)
        self.robot.vlm.describe.assert_not_called()

    def test_people_outside_the_room_are_not_asked_about(self):
        self.robot.vlm.descriptions = {"anna": {"garment": "jacket"}, "carl": {"garment": "jacket"}}
        room = Entity("kitchen", "room", "map", kdl.Frame(), None, {"in": BoxVolume(kdl.Vector(1.5, -1, -1),
                      kdl.Vector(5, 1, 3))}, [], rospy.Time(0))  # fmt: skip
        outcome, found, unchecked = self.find({"garment": "jacket"}, query_entity_designator=VariableDesignator(room))
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))
        self.assertEqual(["anna", "carl"], self.described())  # B4: bob, in the next room, was not asked
        self.assertEqual({"anna", "carl"}, set(unchecked))  # B8: and is not in what the search reports


class TestPassingTheUncheckedAttributesOn(unittest.TestCase):
    def test_find_person_in_room_hands_the_designator_to_the_search(self):
        # B8: the find action reads the unchecked attributes through FindPersonInRoom and FindFirstPerson
        unchecked = VariableDesignator({}, resolve_type=dict)
        found = VariableDesignator(resolve_type=Entity)
        machine = FindPersonInRoom(Mockbot(), "kitchen", "someone", found_entity_designator=found.writeable,
                                   attributes={"gesture": "waving"},
                                   unchecked_attributes_designator=unchecked.writeable)  # fmt: skip

        def searches(state):
            if isinstance(state, FindPeople):
                return [state]
            return [found for child in getattr(state, "get_children", dict)().values() for found in searches(child)]

        (search,) = searches(machine)
        self.assertIs(unchecked.writeable, search._unchecked_attributes_designator)
        self.assertEqual({"gesture": "waving"}, search._attributes)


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

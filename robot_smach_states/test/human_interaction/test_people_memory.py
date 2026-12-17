"""
The people one search has seen (LLM_PLANNING_DISCUSSION.md 37x): a new detection is the same person as a remembered one
when it is near where they were (a gate that grows with the time since they were seen), one to one; a face label
confirms or vetoes.
"""

import unittest
from types import SimpleNamespace

import PyKDL as kdl
import rospy
from ed.entity import Entity

from robot_smach_states.human_interaction.people_memory import PeopleMemory


def person(uuid, x, y=0.0, face=""):
    """A person entity at (x, y) in the map; face: the name face recognition gave them"""
    entity = Entity(uuid, "person", "map", kdl.Frame(kdl.Vector(x, y, 0)), None, {}, ["person"], rospy.Time(0))
    entity.person_properties = SimpleNamespace(name=face)
    return entity


class TestPeopleMemory(unittest.TestCase):
    def setUp(self):
        self.memory = PeopleMemory(gate=0.6, gate_growth=0.1, max_gate=1.2)

    def test_someone_near_where_a_person_was_is_that_person_with_what_was_judged(self):
        (anna,) = self.memory.see([person("a1", 2.0)], now=0.0)
        anna.judgement = "judged"
        (again,) = self.memory.see([person("a2", 2.3)], now=5.0)
        self.assertIs(anna, again)
        self.assertEqual(("a2", "judged"), (again.entity.uuid, again.judgement))  # the newest entity, the old verdict
        self.assertEqual(1, len(self.memory.people))

    def test_someone_farther_than_the_gate_is_someone_new(self):
        (anna,) = self.memory.see([person("a1", 2.0)], now=0.0)
        (other,) = self.memory.see([person("b1", 2.8)], now=0.0)
        self.assertIsNot(anna, other)
        self.assertIsNone(other.judgement)
        self.assertEqual(2, len(self.memory.people))

    def test_the_gate_grows_with_the_time_since_the_person_was_seen(self):
        (anna,) = self.memory.see([person("a1", 2.0)], now=0.0)
        self.assertIs(anna, self.memory.see([person("a2", 2.8)], now=5.0)[0])  # 0.6 + 0.1 * 5 = 1.1 m

    def test_the_gate_stops_growing(self):
        # review r2 F1: long after, a new person near where someone was is someone new (37x: about 0.5-0.8 m)
        (anna,) = self.memory.see([person("a1", 2.0)], now=0.0)
        self.assertIsNot(anna, self.memory.see([person("b1", 3.5)], now=30.0)[0])  # 1.5 m: more than the 1.2 m cap

    def test_the_gate_the_search_uses_stops_at_0_8_m(self):
        # design review: the limit FindPeople ships (PeopleMemory's defaults, 37x), not only a test's own
        memory = PeopleMemory()
        (anna,) = memory.see([person("a1", 2.0)], now=0.0)
        self.assertIs(anna, memory.see([person("a2", 2.75)], now=30.0)[0])  # 0.75 m: within the cap
        self.assertIsNot(anna, memory.see([person("b1", 3.6)], now=60.0)[0])  # 0.85 m: more than the cap

    def test_one_to_one_the_nearest_pairs(self):
        anna, bob = self.memory.see([person("a1", 2.0), person("b1", 3.0)], now=0.0)
        seen = self.memory.see([person("b2", 2.9), person("a2", 2.2)], now=1.0)
        self.assertEqual([bob, anna], seen)

    def test_two_people_where_one_was_seen_one_of_them_is_new(self):
        (anna,) = self.memory.see([person("a1", 2.0)], now=0.0)
        near, farther = self.memory.see([person("x", 2.1), person("y", 2.4)], now=0.0)
        self.assertIs(anna, near)
        self.assertIsNot(anna, farther)

    def test_the_same_face_is_the_same_person_wherever_and_another_face_never(self):
        (anna,) = self.memory.see([person("a1", 2.0, face="anna")], now=0.0)
        self.assertIs(anna, self.memory.see([person("a2", 5.0, face="anna")], now=1.0)[0])  # walked away
        (bob,) = self.memory.see([person("b1", 5.1, face="bob")], now=1.0)
        self.assertIsNot(anna, bob)

    def test_without_people_nothing_changes(self):
        self.assertEqual([], self.memory.see([], now=0.0))
        self.assertEqual([], self.memory.people)


if __name__ == "__main__":
    unittest.main()

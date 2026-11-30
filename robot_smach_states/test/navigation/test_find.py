import unittest
from types import SimpleNamespace

import PyKDL as kdl

from robot_smach_states.navigation.find import entities_from_description


def entity(uuid, etype, x):
    """An ED entity as far as entities_from_description uses it"""
    return SimpleNamespace(uuid=uuid, etype=etype, distance_to_2d=lambda p, x=x: abs(x - p.x()))


class TestEntitiesFromDescription(unittest.TestCase):
    def setUp(self):
        entities = [entity("coke-1", "coke", 2.0),     # named by the detector
                    entity("drink-1", "drink", 1.0),   # the detector only told the category ("bottle")
                    entity("apple-1", "apple", 0.5),
                    entity("unknown-1", "", 0.1)]      # no type
        location = SimpleNamespace(frame=SimpleNamespace(p=kdl.Vector(0, 0, 0)))
        self.robot = SimpleNamespace(ed=SimpleNamespace(get_entities=lambda: entities),
                                     base=SimpleNamespace(get_location=lambda: location))
        categories = {"coke": "drink", "apple": "food"}
        self.knowledge = SimpleNamespace(get_object_category=lambda name: categories.get(name))

    def find(self, description, ids=None):
        return [e.uuid for e in entities_from_description(self.robot, self.knowledge, description, ids)]

    def test_category_matches_objects_of_it_and_entities_typed_as_it(self):
        self.assertEqual(["drink-1", "coke-1"], self.find({"category": "drink"}))

    def test_type_matches_only_that_type(self):
        # A named object does not match an entity that only has the category (no fallback)
        self.assertEqual(["coke-1"], self.find({"type": "coke"}))

    def test_restricted_to_the_segmented_entities(self):
        self.assertEqual(["coke-1"], self.find({"category": "drink"}, ["coke-1", "apple-1"]))

    def test_a_look_that_segmented_nothing_finds_nothing(self):
        """Known issue #20: an apple elsewhere in the world model is not "found" by an empty look"""
        self.assertEqual([], self.find({"type": "apple"}, []))

    def test_an_object_seen_before_comes_first_when_this_look_saw_it(self):
        """An anchor's world-model id (3f): that very object, even when another of the type is nearer"""
        self.assertEqual(["coke-1", "drink-1"], self.find({"category": "drink", "id": "coke-1"}, ["coke-1", "drink-1"]))

    def test_an_object_seen_before_that_this_look_did_not_see_falls_back_to_the_type(self):
        self.assertEqual(["drink-1"], self.find({"category": "drink", "id": "coke-1"}, ["drink-1"]))

    def test_without_a_list_the_whole_world_model_is_searched(self):
        self.assertEqual(["apple-1"], self.find({"type": "apple"}))


class TestCheckIfDescribedEntityAvailable(unittest.TestCase):
    def setUp(self):
        apple = entity("apple-1", "apple", 0.5)
        location = SimpleNamespace(frame=SimpleNamespace(p=kdl.Vector(0, 0, 0)))
        self.robot = SimpleNamespace(ed=SimpleNamespace(get_entities=lambda: [apple]),
                                     base=SimpleNamespace(get_location=lambda: location))
        self.knowledge = SimpleNamespace(get_object_category=lambda name: None)

    def check(self, segmented):
        from robot_smach_states.navigation.find import CheckIfDescribedEntityAvailable
        from robot_smach_states.util.designators import Designator, VariableDesignator
        found = VariableDesignator(resolve_type=object)
        candidates = None if segmented is None else Designator([SimpleNamespace(uuid=u) for u in segmented],
                                                               resolve_type=[SimpleNamespace])
        state = CheckIfDescribedEntityAvailable(self.robot, self.knowledge, Designator({"type": "apple"}),
                                                found.writeable, candidates)
        return state.execute()

    def test_an_empty_look_is_not_found(self):
        self.assertEqual("failed", self.check([]))

    def test_the_apple_the_look_saw_is_found(self):
        self.assertEqual("succeeded", self.check(["apple-1"]))

    def test_without_candidates_the_world_model_is_searched(self):
        self.assertEqual("succeeded", self.check(None))


if __name__ == "__main__":
    unittest.main()

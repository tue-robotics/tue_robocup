import unittest
from types import SimpleNamespace

from robot_smach_states.util.entity_descriptions import COLOURS, NO_GESTURE, PERSON_ATTRIBUTES, \
    OBJECT_ATTRIBUTE_MEANINGS, PEOPLE_RECOGNITION_ATTRIBUTES, PERSON_ATTRIBUTE_MEANINGS, SPOKEN_GESTURES, \
    described_person, description_satisfies, entity_matches, object_attributes_to_describe, people_recognition_verdict, person_attributes_to_describe

KNOWLEDGE = SimpleNamespace(get_object_category={"coke": "drink", "water": "drink", "apple": "food"}.get)


class TestEntityMatches(unittest.TestCase):
    def matches(self, entity_type, description):
        return entity_matches(entity_type, description, KNOWLEDGE)

    def test_a_type_matches_only_that_type(self):
        self.assertTrue(self.matches("coke", {"type": "coke"}))
        self.assertFalse(self.matches("water", {"type": "coke"}))
        # An entity the detector only knows as a drink may be another drink: no fallback to the category
        self.assertFalse(self.matches("drink", {"type": "coke"}))

    def test_a_category_matches_its_objects_and_entities_typed_as_it(self):
        self.assertTrue(self.matches("coke", {"category": "drink"}))
        self.assertTrue(self.matches("drink", {"category": "drink"}))
        self.assertFalse(self.matches("apple", {"category": "drink"}))

    def test_an_entity_without_type_matches_nothing(self):
        self.assertFalse(self.matches("", {"category": "drink"}))
        self.assertFalse(self.matches(None, {"type": "coke"}))

    def test_a_description_without_type_or_category_matches_nothing(self):
        self.assertFalse(self.matches("coke", {}))
        self.assertFalse(self.matches("coke", {"type": None, "category": None}))

    def test_case_does_not_matter(self):
        # The action server lowercases the whole task
        self.assertTrue(self.matches("Coke", {"type": "coke"}))
        self.assertTrue(self.matches("coke", {"category": "DRINK"}))

    def test_type_wins_over_category(self):
        self.assertFalse(self.matches("water", {"type": "coke", "category": "drink"}))

    def test_unknown_objects_have_no_category(self):
        self.assertFalse(self.matches("laptop", {"category": "drink"}))

    def test_descriptions_may_be_objects(self):
        # The action server's EntityDescription has the same attributes
        self.assertTrue(self.matches("coke", SimpleNamespace(type=None, category="drink")))


class TestDescriptionSatisfies(unittest.TestCase):
    def satisfies(self, held, wanted):
        return description_satisfies(held, wanted, KNOWLEDGE)

    def test_the_same_type(self):
        self.assertTrue(self.satisfies({"type": "coke"}, {"type": "coke"}))
        self.assertFalse(self.satisfies({"type": "water"}, {"type": "coke"}))

    def test_a_type_satisfies_its_category(self):
        self.assertTrue(self.satisfies({"type": "coke"}, {"category": "drink"}))
        self.assertFalse(self.satisfies({"type": "coke"}, {"category": "food"}))

    def test_a_category_satisfies_the_same_category(self):
        self.assertTrue(self.satisfies({"category": "drink"}, {"category": "drink"}))
        self.assertFalse(self.satisfies({"category": "drink"}, {"category": "food"}))

    def test_a_category_does_not_satisfy_a_type(self):
        # The held drink may be water when a coke is asked for: fetch the coke
        self.assertFalse(self.satisfies({"category": "drink"}, {"type": "coke"}))

    def test_empty_descriptions_satisfy_nothing(self):
        # Before, two missing types compared equal (None == None) and a held drink counted as the requested food
        self.assertFalse(self.satisfies({"type": None, "category": None}, {"type": None, "category": None}))
        self.assertFalse(self.satisfies(None, {"type": "coke"}))
        self.assertFalse(self.satisfies({"type": "coke"}, None))
        self.assertFalse(self.satisfies({"type": "coke"}, {}))

    def test_held_type_wins_over_held_category(self):
        self.assertTrue(self.satisfies({"type": "coke", "category": "drink"}, {"type": "coke"}))


def props(tags=(), posture="", shirt_colors=()):
    return SimpleNamespace(tags=list(tags), posture=posture, shirt_colors=list(shirt_colors))


class TestPeopleRecognitionVerdict(unittest.TestCase):
    """How the people pipeline's tags, posture and shirt colours judge one attribute value: True, False or None"""

    def verdict(self, properties, name, value):
        return people_recognition_verdict(properties, name, value)

    def test_every_gesture(self):
        expected = {"waving": ["LWaving"], "raising_left_arm": ["LWaving"], "raising_right_arm": ["RWaving"],
                    "pointing_left": ["LPointing", "PointingLeft"], "pointing_right": ["PointingRight"]}
        self.assertEqual(set(PERSON_ATTRIBUTES["gesture"]), set(expected))
        for gesture, tags in expected.items():
            self.assertTrue(self.verdict(props(tags), "gesture", gesture), gesture)
            self.assertFalse(self.verdict(props(["RNotHolding"]), "gesture", gesture), gesture)

    def test_raising_one_arm_is_not_the_other(self):
        self.assertFalse(self.verdict(props(["LWaving"]), "gesture", "raising_right_arm"))

    def test_pose_from_the_posture_or_the_tags(self):
        self.assertTrue(self.verdict(props(posture="standing"), "pose", "standing"))
        self.assertFalse(self.verdict(props(posture="sitting"), "pose", "standing"))
        self.assertTrue(self.verdict(props(["RLaying"]), "pose", "lying"))  # no posture measured

    def test_standing_without_a_posture_cannot_be_told(self):
        self.assertIsNone(self.verdict(props(), "pose", "standing"))

    def test_clothing_color(self):
        self.assertTrue(self.verdict(props(shirt_colors=["Red", "black"]), "clothing_color", "red"))
        self.assertTrue(self.verdict(props(shirt_colors=["grey"]), "clothing_color", "gray"))
        self.assertFalse(self.verdict(props(shirt_colors=["blue"]), "clothing_color", "red"))

    def test_a_garment_cannot_be_told(self):
        self.assertNotIn("garment", PEOPLE_RECOGNITION_ATTRIBUTES)
        self.assertIsNone(self.verdict(props(), "garment", "jacket"))

    def test_a_colour_not_measured_is_unknown_not_another_colour(self):
        failed = SimpleNamespace(tags=["RWaving"], posture="", shirt_colors=[], failed_properties=["shirt_colors"])
        self.assertIsNone(self.verdict(failed, "clothing_color", "red"))
        self.assertTrue(self.verdict(failed, "gesture", "waving"))

    def test_a_person_without_properties_does_not_fit(self):
        self.assertFalse(self.verdict(None, "gesture", "waving"))
        self.assertIsNone(self.verdict(None, "garment", "jacket"))



class TestSpokenName(unittest.TestCase):
    """The name the robot says or asks with (spoken_name): only names the environment knows (review D7)"""

    KNOWLEDGE = SimpleNamespace(object_names=["coke", "cup"], object_categories=["drink"],
                                location_names=["kitchen_cabinet", "fridge"], location_rooms=["kitchen"])

    def name(self, uuid, etype):
        from robot_smach_states.util.entity_descriptions import spoken_name

        return spoken_name(SimpleNamespace(uuid=uuid, etype=etype), self.KNOWLEDGE)

    def test_the_type_first_then_the_id_then_the_id_without_its_number(self):
        self.assertEqual("coke", self.name("4235a1c9e0f94c2a", "coke"))  # a segmented object: its type
        self.assertEqual("kitchen cabinet", self.name("kitchen_cabinet", "furniture"))  # furniture: its id
        self.assertEqual("cup", self.name("cup-2", ""))  # the number the world model added is not said
        self.assertEqual("coke", self.name("cup-2", "coke"))  # the type wins over the id

    def test_a_room_is_named_by_its_id(self):
        self.assertEqual("kitchen", self.name("kitchen", "room"))

    def test_a_name_the_environment_does_not_know_is_none(self):
        self.assertIsNone(self.name("entry_door", "waypoint"))  # a door: a navigation point, no name to say
        self.assertIsNone(self.name("4235a1c9e0f94c2a", ""))  # a generated id and no type
        self.assertIsNone(self.name("living_room-3", "unknown"))


class TestPersonAttributesToDescribe(unittest.TestCase):
    def test_every_attribute_has_a_meaning(self):
        self.assertEqual(set(PERSON_ATTRIBUTES), set(PERSON_ATTRIBUTE_MEANINGS))
        for name, meaning in PERSON_ATTRIBUTE_MEANINGS.items():
            self.assertTrue(meaning.strip(), name)

    def test_clothes_use_the_one_colour_list(self):
        self.assertEqual(COLOURS, PERSON_ATTRIBUTES["clothing_color"])
        self.assertLessEqual({"black", "blue", "gray", "orange", "red", "white", "yellow"}, set(COLOURS))  # rulebook
        self.assertEqual(len(COLOURS), len(set(COLOURS)))

    def test_describing_adds_no_gesture_without_changing_the_descriptions_lists(self):
        to_describe = person_attributes_to_describe()
        self.assertEqual(PERSON_ATTRIBUTES["gesture"] + (NO_GESTURE,), to_describe["gesture"])
        self.assertNotIn(NO_GESTURE, PERSON_ATTRIBUTES["gesture"])
        for name in ("pose", "clothing_color", "garment"):
            self.assertEqual(PERSON_ATTRIBUTES[name], to_describe[name])


class TestDescribedPerson(unittest.TestCase):
    def test_every_gesture_has_its_spoken_form(self):
        self.assertEqual(set(PERSON_ATTRIBUTES["gesture"]), set(SPOKEN_GESTURES))

    def test_clothes_then_what_the_person_does(self):
        self.assertEqual("the person wearing a white t-shirt who is lying and raising their right arm",
                         described_person({"garment": "t_shirt", "clothing_color": "white", "pose": "lying",
                                           "gesture": "raising_right_arm"}))

    def test_a_colour_alone_and_nothing_at_all(self):
        self.assertEqual("the person wearing blue", described_person({"clothing_color": "blue"}))
        self.assertEqual("the person", described_person({"gesture": None}))


class TestObjectAttributesToDescribe(unittest.TestCase):
    OBJECTS = SimpleNamespace(object_names=["water", "coke", "apple"], object_categories=["food", "drink"])

    def test_type_and_category_from_the_object_list_sorted(self):
        self.assertEqual({"type": ("apple", "coke", "water"), "category": ("drink", "food")},
                         object_attributes_to_describe(self.OBJECTS))

    def test_color_when_asked_from_the_one_colour_list(self):
        self.assertEqual(COLOURS, object_attributes_to_describe(self.OBJECTS, color=True)["color"])

    def test_every_attribute_has_a_meaning(self):
        self.assertEqual(set(object_attributes_to_describe(self.OBJECTS, color=True)), set(OBJECT_ATTRIBUTE_MEANINGS))

    def test_with_a_real_environment(self):
        import os
        from unittest import mock
        from robocup_knowledge import load_knowledge
        with mock.patch.dict(os.environ, {"ROBOT_ENV": "impuls"}):
            attributes = object_attributes_to_describe(load_knowledge("common"))
        self.assertIn("coke", attributes["type"])
        self.assertIn("snack", attributes["category"])


if __name__ == "__main__":
    unittest.main()

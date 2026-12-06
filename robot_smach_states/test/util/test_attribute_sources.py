"""
Tests of the attribute sources (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s): every source, how they combine, the robot's
configuration, and FindPeople's filter with the VLM asking about everyone.
"""

import unittest
from types import SimpleNamespace

import mock

from robot_skills import vlm
from robot_skills.mockbot import Mockbot
from robot_smach_states.human_interaction.find_people_in_room import filter_people
from robot_smach_states.util.attribute_sources import (
    BOTH,
    DOES_NOT_FIT,
    FITS,
    PEOPLE_RECOGNITION,
    UNCHECKED,
    VLM,
    AgreeingSources,
    AttributeSource,
    Judgement,
    PeopleRecognitionSource,
    VlmSource,
    judge_attributes,
    make_sources,
    person_attribute_sources,
    unjudgeable_attributes,
)
from robot_smach_states.util.entity_descriptions import PERSON_ATTRIBUTES, person_attributes_to_describe


def person(uuid, tags=(), posture="", shirt_colors=()):
    """A person entity as the sources use it"""
    properties = SimpleNamespace(tags=list(tags), posture=posture, shirt_colors=list(shirt_colors))
    return SimpleNamespace(uuid=uuid, etype="person", person_properties=properties, is_a=lambda t: t == "person")


class FixedSource(AttributeSource):
    """A source that gives set verdicts and counts its calls"""

    name = "fixed"

    def __init__(self, verdicts, judgeable=None):
        self.verdicts, self.judgeable, self.calls = verdicts, judgeable, []

    def can_judge(self, attribute):
        return self.judgeable is None or attribute in self.judgeable

    def judge(self, entity, wanted):
        self.calls.append(dict(wanted))
        return {name: self.verdicts.get(name, UNCHECKED) for name in wanted}


class TestPeopleRecognitionSource(unittest.TestCase):
    def test_judges_what_the_people_pipeline_sees_and_leaves_the_garment(self):
        source = PeopleRecognitionSource()
        waving = person("p", tags=["RWaving"], posture="sitting", shirt_colors=["red"])
        self.assertEqual(
            {"gesture": FITS, "pose": DOES_NOT_FIT, "clothing_color": FITS},
            source.judge(waving, {"gesture": "waving", "pose": "standing", "clothing_color": "red"}),
        )
        self.assertEqual(
            [True, True, True, False], [source.can_judge(a) for a in ("gesture", "pose", "clothing_color", "garment")]
        )


class TestVlmSource(unittest.TestCase):
    def setUp(self):
        self.robot = Mockbot()
        self.source = VlmSource(self.robot, person_attributes_to_describe())

    def test_one_request_for_all_attributes_with_their_lists(self):
        self.robot.vlm.descriptions["p"] = {"garment": "jacket", "gesture": "waving"}
        verdicts = self.source.judge(person("p"), {"garment": "jacket", "gesture": "raising_left_arm"})
        self.assertEqual({"garment": FITS, "gesture": DOES_NOT_FIT}, verdicts)
        self.robot.vlm.describe.assert_called_once()
        asked = self.robot.vlm.describe.call_args[0][1]
        self.assertEqual(person_attributes_to_describe()["garment"], asked["garment"])
        self.assertIn("none", asked["gesture"])  # the VLM may say there is no gesture
        self.assertEqual({"garment", "gesture"}, set(asked))

    def test_unknown_or_a_failed_request_leaves_the_attribute_unchecked(self):
        self.assertEqual({"garment": UNCHECKED}, self.source.judge(person("not-set"), {"garment": "jacket"}))

    def test_can_judge_every_attribute_of_its_vocabulary(self):
        self.assertTrue(all(self.source.can_judge(a) for a in PERSON_ATTRIBUTES))
        self.assertFalse(self.source.can_judge("hair_colour"))


class TestAgreeingSources(unittest.TestCase):
    def test_fits_or_not_only_when_all_agree(self):
        both = AgreeingSources(
            [
                FixedSource({"a": FITS, "b": DOES_NOT_FIT, "c": FITS, "d": DOES_NOT_FIT}),
                FixedSource({"a": FITS, "b": DOES_NOT_FIT, "c": DOES_NOT_FIT, "d": UNCHECKED}),
            ]
        )
        self.assertEqual(
            {"a": FITS, "b": DOES_NOT_FIT, "c": UNCHECKED, "d": UNCHECKED},
            both.judge(person("p"), {"a": 1, "b": 1, "c": 1, "d": 1}),
        )

    def test_can_judge_only_what_every_source_can(self):
        both = AgreeingSources([FixedSource({}, judgeable={"a", "b"}), FixedSource({}, judgeable={"a"})])
        self.assertEqual([True, False], [both.can_judge("a"), both.can_judge("b")])


class TestJudgeAttributes(unittest.TestCase):
    def test_each_source_is_asked_once_for_all_its_attributes(self):
        vlm_like = FixedSource({"garment": FITS, "gesture": FITS})
        pipeline = FixedSource({"pose": FITS})
        sources = {"garment": vlm_like, "gesture": vlm_like, "pose": pipeline}
        judgement = judge_attributes(
            person("p"), {"garment": "jacket", "gesture": "waving", "pose": "sitting"}, sources
        )
        self.assertEqual(Judgement(True, []), judgement)
        self.assertEqual([{"garment": "jacket", "gesture": "waving"}], vlm_like.calls)
        self.assertEqual([{"pose": "sitting"}], pipeline.calls)

    def test_one_attribute_that_does_not_fit_rejects(self):
        sources = {"garment": FixedSource({"garment": DOES_NOT_FIT}), "pose": FixedSource({"pose": FITS})}
        self.assertFalse(judge_attributes(person("p"), {"garment": "jacket", "pose": "sitting"}, sources).fits)

    def test_unchecked_when_no_source_can_or_it_could_not_tell(self):
        sources = {"garment": FixedSource({}, judgeable=set()), "pose": FixedSource({"pose": UNCHECKED})}
        judgement = judge_attributes(person("p"), {"garment": "jacket", "pose": "sitting", "gesture": "waving",
                                                   "clothing_color": None}, sources)  # fmt: skip
        self.assertEqual(Judgement(True, ["garment", "gesture", "pose"]), judgement)

    def test_unjudgeable_attributes_are_known_before_starting(self):
        sources = {"gesture": PeopleRecognitionSource(), "garment": PeopleRecognitionSource()}
        self.assertEqual(["garment", "pose"],
                         unjudgeable_attributes({"gesture": "waving", "garment": "jacket", "pose": "sitting",
                                                 "clothing_color": None}, sources))  # fmt: skip


class TestConfiguration(unittest.TestCase):
    def setUp(self):
        self.robot = Mockbot()

    def test_without_configuration_the_people_pipeline_and_no_garment(self):
        sources = person_attribute_sources(self.robot)
        self.assertEqual(
            {"gesture": PEOPLE_RECOGNITION, "pose": PEOPLE_RECOGNITION, "clothing_color": PEOPLE_RECOGNITION},
            {a: s.name for a, s in sources.items()},
        )

    def test_all_from_the_vlm_shares_one_source(self):
        self.robot.perception.person_attribute_sources = {a: VLM for a in PERSON_ATTRIBUTES}
        sources = person_attribute_sources(self.robot)
        self.assertEqual({VLM}, {s.name for s in sources.values()})
        self.assertEqual(1, len({id(s) for s in sources.values()}))  # one request per person

    def test_both_and_a_mix(self):
        self.robot.perception.person_attribute_sources = {"pose": BOTH, "garment": VLM}
        sources = person_attribute_sources(self.robot)
        self.assertEqual(
            {"gesture": PEOPLE_RECOGNITION, "pose": BOTH, "clothing_color": PEOPLE_RECOGNITION, "garment": VLM},
            {a: s.name for a, s in sources.items()},
        )

    def test_a_wrong_configuration_is_an_error(self):
        self.robot.perception.person_attribute_sources = {"garment": "clip"}
        with self.assertRaisesRegex(ValueError, "Unknown attribute source 'clip'"):
            person_attribute_sources(self.robot)
        self.robot.perception.person_attribute_sources = {"hat": VLM}
        with self.assertRaisesRegex(ValueError, "Not person attributes.*hat"):
            person_attribute_sources(self.robot)

    def test_every_named_source_can_be_made_sharing_its_parts(self):
        made = make_sources(self.robot, {PEOPLE_RECOGNITION, VLM, BOTH})
        self.assertEqual({PEOPLE_RECOGNITION, VLM, BOTH}, {name for name in made} & {s.name for s in made.values()})
        self.assertEqual([id(made[PEOPLE_RECOGNITION]), id(made[VLM])], [id(p) for p in made[BOTH].parts()])

    def test_the_vlm_on_a_robot_without_a_vlm_part_is_an_error(self):
        robot = SimpleNamespace(robot_name="amigo", perception=SimpleNamespace(person_attribute_sources={"pose": BOTH}))
        with self.assertRaisesRegex(ValueError, "needs a robot with a vlm part; amigo has none"):
            person_attribute_sources(robot)

    def test_mixing_vlm_and_both_asks_the_vlm_once_per_person(self):
        self.robot.perception.person_attribute_sources = {"pose": BOTH, "garment": VLM, "gesture": VLM}
        self.robot.vlm.descriptions["p"] = {"pose": "sitting", "garment": "jacket", "gesture": "waving"}
        sitting = person("p", posture="sitting")
        judgement = judge_attributes(sitting, {"pose": "sitting", "garment": "jacket", "gesture": "waving"},
                                     person_attribute_sources(self.robot))  # fmt: skip
        self.assertEqual(Judgement(True, []), judgement)
        self.robot.vlm.describe.assert_called_once()
        self.assertEqual({"pose", "garment", "gesture"}, set(self.robot.vlm.describe.call_args[0][1]))


class TestFilterPeopleWithTheVlm(unittest.TestCase):
    def test_everyone_is_asked_and_only_who_fits_remains(self):
        robot = Mockbot()
        robot.perception.person_attribute_sources = {a: VLM for a in PERSON_ATTRIBUTES}
        robot.vlm.descriptions = {"anna": {"garment": "jacket"}, "bob": {"garment": "sweater"}}
        people = [person("anna"), person("bob"), person("carl")]  # carl: the VLM cannot tell
        with mock.patch("rospy.loginfo"):
            remaining = filter_people(people, attributes={"garment": "jacket"},
                                      attribute_sources=person_attribute_sources(robot))  # fmt: skip
        self.assertEqual(["anna", "carl"], [p.uuid for p in remaining])  # unchecked does not reject
        self.assertEqual(["anna", "bob", "carl"], [c[0][0].uuid for c in robot.vlm.describe.call_args_list])
        self.assertIsInstance(robot.vlm.describe(person("carl"), {"garment": ["jacket"]}), vlm.DescribeResult)


if __name__ == "__main__":
    unittest.main()

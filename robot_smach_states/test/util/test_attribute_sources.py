"""
Tests of the attribute sources (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s): every source, judging a person, and the
robot's configuration with its checks at start.
"""

import unittest
from types import SimpleNamespace

from robot_skills import vlm
from robot_skills.mockbot import Mockbot
from robot_smach_states.util.attribute_sources import (
    DOES_NOT_FIT,
    FITS,
    SOURCES,
    UNCHECKED,
    AttributeSource,
    Judgement,
    PeopleRecognitionSource,
    VlmSource,
    judge_attributes,
    make_sources,
    person_attribute_sources,
    unjudgeable_attributes,
)
from robot_smach_states.util.entity_descriptions import (
    PERSON_ATTRIBUTE_MEANINGS,
    PERSON_ATTRIBUTES,
    person_attributes_to_describe,
)

PEOPLE_RECOGNITION, VLM = PeopleRecognitionSource.name, VlmSource.name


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

    def test_another_value_or_other_does_not_fit_and_case_does_not_matter(self):
        self.robot.vlm.descriptions["p"] = {"garment": vlm.OTHER, "gesture": "waving"}
        self.assertEqual({"garment": DOES_NOT_FIT, "gesture": FITS},
                         self.source.judge(person("p"), {"garment": "jacket", "gesture": "Waving"}))  # fmt: skip

    def test_the_meanings_reach_the_model(self):
        VlmSource(self.robot, person_attributes_to_describe(), PERSON_ATTRIBUTE_MEANINGS).judge(
            person("p"), {"garment": "jacket"}
        )
        self.assertEqual(PERSON_ATTRIBUTE_MEANINGS, self.robot.vlm.describe.call_args[1]["meanings"])

    def test_can_judge_every_attribute_of_its_vocabulary(self):
        self.assertTrue(all(self.source.can_judge(a) for a in PERSON_ATTRIBUTES))
        self.assertFalse(self.source.can_judge("hair_colour"))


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

    def configure(self, sources):
        self.robot.perception.person_attribute_sources = sources
        return person_attribute_sources(self.robot)

    def test_without_configuration_the_people_pipeline_and_no_garment(self):
        sources = person_attribute_sources(self.robot)
        self.assertEqual(
            {"gesture": PEOPLE_RECOGNITION, "pose": PEOPLE_RECOGNITION, "clothing_color": PEOPLE_RECOGNITION},
            {a: s.name for a, s in sources.items()},
        )

    def test_attributes_with_the_same_source_share_it_one_request_per_person(self):
        sources = self.configure({a: VLM for a in PERSON_ATTRIBUTES})
        self.assertEqual({VLM}, {s.name for s in sources.values()})
        self.assertEqual(1, len({id(s) for s in sources.values()}))
        self.robot.vlm.descriptions["p"] = {"pose": "sitting", "garment": "jacket", "gesture": "waving"}
        judgement = judge_attributes(person("p"), {"pose": "sitting", "garment": "jacket", "gesture": "waving"},
                                     sources)  # fmt: skip
        self.assertEqual(Judgement(True, []), judgement)
        self.robot.vlm.describe.assert_called_once()

    def test_the_robots_vlm_source_asks_with_what_each_attribute_means(self):
        """B8: the meanings (e.g. garment = the outermost garment) reach robot.vlm.describe from the configuration"""
        sources = self.configure({"garment": VLM})
        judge_attributes(person("p"), {"garment": "jacket"}, sources)
        self.assertEqual(PERSON_ATTRIBUTE_MEANINGS, self.robot.vlm.describe.call_args[1]["meanings"])

    def test_a_mix(self):
        sources = self.configure({"garment": VLM})
        self.assertEqual(
            {"gesture": PEOPLE_RECOGNITION, "pose": PEOPLE_RECOGNITION, "clothing_color": PEOPLE_RECOGNITION,
             "garment": VLM}, {a: s.name for a, s in sources.items()})  # fmt: skip

    def test_a_wrong_configuration_stops_at_start(self):
        for sources, said in [({"garment": "clip"}, "Unknown attribute source 'clip'"),
                              ({"hat": VLM}, "Not person attributes.*hat"),
                              ({"garment": PEOPLE_RECOGNITION}, "people_recognition cannot judge garment"),  # B5
                              ({"pose": "both"}, "Unknown attribute source 'both'"),  # Q1: no longer a source
                              ({"gesture": None}, "one source per attribute.*gesture"),  # B5: not a word
                              ({"gesture": [VLM]}, "one source per attribute.*gesture")]:  # fmt: skip
            with self.assertRaisesRegex(ValueError, said, msg=sources):
                self.configure(sources)

    def test_every_registered_source_can_be_made(self):
        made = make_sources(self.robot, set(SOURCES))
        self.assertEqual(set(SOURCES), {source.name for source in made.values()})

    def test_the_vlm_on_a_robot_without_a_vlm_part_is_an_error(self):
        robot = SimpleNamespace(robot_name="amigo", perception=SimpleNamespace(person_attribute_sources={"pose": VLM}))
        with self.assertRaisesRegex(ValueError, "needs a robot with a vlm part; amigo has none"):
            person_attribute_sources(robot)


if __name__ == "__main__":
    unittest.main()

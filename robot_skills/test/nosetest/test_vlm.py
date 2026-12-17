"""
Tests of robot_skills.vlm with a fake model: what describe and check send (instructions, question, schema, picture) and
how they read every kind of answer, for every view and failure (LLM_PLANNING_DISCUSSION.md 37o).
"""

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from llm_client import SettingsError

from robot_skills.vlm import (
    CONTEXT,
    CROP,
    MARKED,
    NO,
    OTHER,
    UNKNOWN,
    VIEWS,
    WHOLE,
    YES,
    VlmAnswerError,
    check,
    describe,
    load_person_questions,
    load_vlm_config,
    make_picture,
    region,
)
from robot_skills.test_tools.mock_vlm_config import CHECK_INSTRUCTIONS, DESCRIBE_INSTRUCTIONS, mock_vlm_config
from robot_skills.vlm import views
from robot_skills.vlm.check_tool import check_answer_schema
from robot_skills.vlm.describe_tool import AttributeAnswer, describe_answer_schema, read_describe_answer

PERSON = {
    "gesture": ("waving", "raising_left_arm", "none"),
    "pose": ("sitting", "standing", "lying"),
    "garment": ("shirt", "sweater", "t_shirt"),
}
MEANINGS = {"garment": "the outermost garment on the upper body"}
BOX = region(200, 100, 280, 300)
BLUE = (200, 50, 20)
CONFIG = mock_vlm_config()


class FakeJob(object):
    """A model that gives a fixed answer and keeps what it was asked"""

    def __init__(self, answer):
        self.answer = answer if isinstance(answer, str) else json.dumps(answer)
        self.calls = []

    def generate(self, system_prompt, messages, schema, schema_name="answer", images=None, timeout=None):
        self.calls.append(SimpleNamespace(system_prompt=system_prompt, messages=messages, schema=schema,
                                          schema_name=schema_name, images=images, timeout=timeout))  # fmt: skip
        return SimpleNamespace(text=self.answer, latency=0.1)

    @property
    def question(self):
        return self.calls[-1].messages[-1]["content"]

    def picture(self):
        """The picture the model was shown, decoded"""
        return cv2.imdecode(np.frombuffer(self.calls[-1].images[0], np.uint8), cv2.IMREAD_COLOR)


def frame(person=BOX):
    """A 640 x 480 camera image: grey, with a blue 'person' in the region"""
    image = np.full((480, 640, 3), 128, np.uint8)
    image[person.y_offset : person.y_offset + person.height, person.x_offset : person.x_offset + person.width] = BLUE
    return image


def decoded(picture):
    """The picture a model is shown, as an image"""
    return cv2.imdecode(np.frombuffer(picture.jpeg, np.uint8), cv2.IMREAD_COLOR)


def described(**values):
    """A model's answer of describe: attribute -> value, or (value, words)"""
    return {n: {"value": v[0], "words": v[1]} if isinstance(v, tuple) else {"value": v, "words": ""}
            for n, v in values.items()}  # fmt: skip


class TestDescribe(unittest.TestCase):
    def test_sends_fixed_instructions_the_attributes_and_one_picture(self):
        job = FakeJob(described(gesture="waving", pose="sitting", garment="sweater"))
        description = describe(job, CONFIG, frame(), PERSON, "the person", BOX, meanings=MEANINGS, timeout=4.0)

        call = job.calls[0]
        self.assertEqual(DESCRIBE_INSTRUCTIONS, call.system_prompt)  # the same for every request: cached
        self.assertEqual(("description", 4.0, 1), (call.schema_name, call.timeout, len(call.images)))
        self.assertEqual(describe_answer_schema(PERSON), call.schema)
        self.assertIn("The picture shows the person.", job.question)
        self.assertIn("- garment (the outermost garment on the upper body): shirt, sweater, t_shirt", job.question)
        self.assertIn("- pose: sitting, standing, lying", job.question)
        self.assertEqual({"gesture": "waving", "pose": "sitting", "garment": "sweater"},
                         {name: description.value(name) for name in PERSON})  # fmt: skip
        self.assertIs(job.calls[0], job.calls[-1])
        self.assertEqual(0.1, description.completion.latency)

    def test_every_kind_of_answer(self):
        job = FakeJob(described(gesture="none", pose="unknown", garment=("other", "a hoodie")))
        description = describe(job, CONFIG, frame(), PERSON, "the person", BOX)
        self.assertEqual(("none", UNKNOWN, OTHER), tuple(description.value(n) for n in PERSON))
        self.assertEqual("a hoodie", description.answers["garment"].words)
        self.assertEqual("", description.answers["pose"].words)

    def test_the_schema_allows_exactly_the_values_other_and_unknown(self):
        schema = describe_answer_schema(PERSON)
        self.assertEqual(list(PERSON), schema["required"])
        for name, values in PERSON.items():
            self.assertEqual(list(values) + [OTHER, UNKNOWN], schema["properties"][name]["properties"]["value"]["enum"])

    def test_lenient_reading(self):
        attributes = {"garment": ("t_shirt",), "pose": ("sitting",), "gesture": ("waving",)}
        read = read_describe_answer(
            json.dumps({"garment": {"value": "T-Shirt", "words": "x"}, "pose": "sitting", "gesture": {"value": None}}),
            attributes,
        )
        self.assertEqual(AttributeAnswer("t_shirt", ""), read["garment"])  # words only for other
        self.assertEqual(AttributeAnswer("sitting", ""), read["pose"])  # a value without its object
        self.assertEqual(AttributeAnswer(UNKNOWN, ""), read["gesture"])
        fenced = "```json\n" + json.dumps(described(pose="sitting")) + "\n```"
        self.assertEqual("sitting", read_describe_answer(fenced, attributes)["pose"].value)

    def test_a_value_outside_the_list_is_other_with_its_words(self):
        read = read_describe_answer(json.dumps(described(garment="hoodie")), {"garment": ("sweater",)})
        self.assertEqual(AttributeAnswer(OTHER, "hoodie"), read["garment"])

    def test_an_attribute_not_answered_is_unknown_and_extra_ones_are_ignored(self):
        read = read_describe_answer(json.dumps(described(colour="red")), {"pose": ("sitting",)})
        self.assertEqual({"pose": AttributeAnswer(UNKNOWN, "")}, read)

    def test_an_answer_that_is_no_json_object_is_an_error(self):
        for text in ("", "the person sits", "[1, 2]", "null"):
            with self.assertRaises(VlmAnswerError, msg=text):
                describe(FakeJob(text), CONFIG, frame(), PERSON, "the person", BOX)

    def test_wrong_calls_are_refused_before_asking(self):
        job = FakeJob("{}")
        with self.assertRaises(ValueError):
            describe(job, CONFIG, frame(), {}, "the person", BOX)
        with self.assertRaises(ValueError):
            describe(job, CONFIG, frame(), PERSON, "the person", BOX, view=WHOLE)
        with self.assertRaises(ValueError):
            describe(job, CONFIG, frame(), PERSON, "the person", None, view=CONTEXT)
        for values in ("red", (), ["red", 3], ["red", OTHER], ["red", UNKNOWN]):  # A7: lists of words, no answer values
            with self.assertRaises(ValueError, msg=values):
                describe(job, CONFIG, frame(), {"colour": values}, "the person", BOX)
        self.assertEqual([], job.calls)

    def test_a_subject_too_small_to_see_is_unknown_without_asking(self):
        job = FakeJob("{}")
        result = describe(job, CONFIG, frame(), PERSON, "the person", region(200, 100, 210, 300))  # 10 px wide
        self.assertEqual(({UNKNOWN}, []), ({result.value(n) for n in PERSON}, job.calls))
        # 37t: the picture cannot show enough, an honest unknown: no failure, the reason said and logged (too_small_to_see)
        self.assertEqual((None, ""), (result.failure, result.answers["pose"].words))
        self.assertIn("10 pixels across", result.too_small_to_see)
        self.assertIn("10 pixels across", repr(result))
        self.assertEqual(UNKNOWN, describe(job, CONFIG, frame()[:12, :12], PERSON, "the person").value("pose"))

    def test_failures_of_the_model_are_raised(self):
        class Unreachable(Exception):
            pass

        class FailingJob(FakeJob):
            def generate(self, *args, **kwargs):
                raise Unreachable("no model server")

        with self.assertRaises(Unreachable):
            describe(FailingJob("{}"), CONFIG, frame(), PERSON, "the person", BOX)


class TestCheck(unittest.TestCase):
    def test_sends_the_question_and_reads_every_answer(self):
        for given, expected in [("yes", YES), ("No", NO), ("unknown", UNKNOWN), (True, YES), (False, NO),
                                ("true", YES)]:  # fmt: skip
            job = FakeJob({"seen": "both doors are shut", "answer": given})
            result = check(job, CONFIG, frame(), " is the cabinet open? ", "the cabinet", BOX)
            self.assertEqual((expected, "both doors are shut"), (result.answer, result.seen), given)
        self.assertEqual(CHECK_INSTRUCTIONS, job.calls[0].system_prompt)
        self.assertEqual(("check", check_answer_schema()), (job.calls[0].schema_name, job.calls[0].schema))
        self.assertTrue(job.question.endswith("Question: is the cabinet open?"))
        self.assertEqual(["seen", "answer"], job.calls[0].schema["required"])  # the model looks before it answers

    def test_default_view_context_with_a_region_whole_without(self):
        job = FakeJob({"seen": "", "answer": "yes"})
        check(job, CONFIG, frame(), "is the person sitting?", "the person", BOX)
        self.assertIn("The person is in the middle of the picture.", job.question)
        check(job, CONFIG, frame(), "is there a coke on the table?")
        self.assertEqual("Question: is there a coke on the table?", job.question)
        self.assertEqual((480, 640), job.picture().shape[:2])

    def test_an_unreadable_answer_is_an_error(self):
        for answer in ({"seen": "x", "answer": "maybe"}, {"seen": "x"}, "yes"):
            with self.assertRaises(VlmAnswerError, msg=answer):
                check(FakeJob(answer), CONFIG, frame(), "is the door open?")

    def test_wrong_calls_are_refused(self):
        with self.assertRaises(ValueError):
            check(FakeJob("{}"), CONFIG, frame(), "  ")
        with self.assertRaises(ValueError):
            check(FakeJob("{}"), CONFIG, frame(), "is the door open?", subject_region=BOX)  # a region without a subject

    def test_a_subject_too_small_to_see_is_unknown_without_asking(self):
        job = FakeJob("{}")
        result = check(job, CONFIG, frame(), "is the cup red?", "the cup", region(200, 100, 205, 105))
        self.assertEqual((UNKNOWN, [], None), (result.answer, job.calls, result.failure))  # 37t: honest, no failure
        self.assertIn("pixels across", result.seen)


class TestViews(unittest.TestCase):
    def test_every_view(self):
        image = frame()
        expected_where = {CROP: "The picture shows the person.", CONTEXT: "The person is in the middle of the picture.",
                          MARKED: "The person is inside the cyan box.", WHOLE: None}  # fmt: skip
        self.assertEqual(set(VIEWS), set(expected_where))
        for view in VIEWS:
            picture = make_picture(CONFIG, image, view, BOX, "the person")
            self.assertEqual(expected_where[view], picture.where, view)
            self.assertTrue(picture.jpeg.startswith(b"\xff\xd8\xff"), view)

    def test_crop_is_the_region_with_a_margin_enlarged(self):
        # region 80 x 200, margin 10 % (8 and 20 px) -> 96 x 240, enlarged to a long side of 448
        self.assertEqual((448, 179), decoded(make_picture(CONFIG, frame(), CROP, BOX, "the person")).shape[:2])

    def test_context_is_twice_the_region_and_keeps_the_subject_in_the_middle_at_the_edge(self):
        at_the_edge = region(0, 100, 80, 300)
        cut = views.cut_around(frame(at_the_edge), at_the_edge, CONFIG.context_scale, 0)
        self.assertEqual((400, 160), cut.shape[:2])  # twice as wide and high
        self.assertEqual((0, 0, 0), tuple(cut[200, 10]))  # padded where it reaches past the image (A6)
        self.assertEqual(BLUE, tuple(int(c) for c in cut[200, 80]))  # the subject in the middle

    def test_marked_draws_a_cyan_box_on_the_whole_image(self):
        picture = decoded(make_picture(CONFIG, frame(), MARKED, BOX, "the person"))
        self.assertEqual((480, 640), picture.shape[:2])
        b, g, r = picture[BOX.y_offset + 1, BOX.x_offset + BOX.width // 2].astype(int)
        self.assertTrue(b > 200 and g > 200 and r < 60, (b, g, r))

    def test_a_large_picture_is_never_made_smaller(self):
        big = np.zeros((1536, 2048, 3), np.uint8)
        self.assertEqual((1536, 2048), decoded(make_picture(CONFIG, big, WHOLE)).shape[:2])

    def test_context_shows_twice_the_region_and_crop_only_its_margin(self):
        """A13: make_picture's CONTEXT, not only cut_around; a narrow region tells the two cuts apart: 40 x 200 ->
        context 80 x 400 and crop 56 x 240 (10 %, at least 8 px), both enlarged to a long side of 448"""
        narrow = region(200, 100, 240, 300)
        self.assertEqual(
            (448, 90), decoded(make_picture(CONFIG, frame(narrow), CONTEXT, narrow, "the person")).shape[:2]
        )
        self.assertEqual((448, 105), decoded(make_picture(CONFIG, frame(narrow), CROP, narrow, "the person")).shape[:2])

    def test_a_small_picture_is_enlarged_in_every_view(self):
        small = np.full((100, 200, 3), 128, np.uint8)
        self.assertEqual((224, 448), decoded(make_picture(CONFIG, small, WHOLE)).shape[:2])
        self.assertEqual(
            (224, 448), decoded(make_picture(CONFIG, small, MARKED, region(50, 20, 150, 80), "the person")).shape[:2]
        )

    def test_a_region_of_less_than_a_pixel_is_not_shown(self):
        """A13: 1 cm at 50 m is a tenth of a pixel: nothing left in whole pixels"""
        from sensor_msgs.msg import CameraInfo
        from robot_skills.vlm.projection import box_corners, project_box

        camera = CameraInfo(width=640, height=480, P=[500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0])
        self.assertIsNone(project_box(box_corners(-0.005, 0.005, -0.005, 0.005, 50.0, 50.01), camera, 0.5))

    def test_furniture_larger_than_the_view_is_in_view_when_it_fills_it(self):
        """area 11 simulation: the dinner table 1.3 m away had 50-62% of its box in the image (checks flaky "not in
        view"), the fridge 48% while it filled 66% of the image"""
        from sensor_msgs.msg import CameraInfo
        from robot_skills.vlm.projection import box_corners, project_box

        camera = CameraInfo(width=640, height=480, P=[500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0])
        table = box_corners(-1.2, 1.2, -0.2, 1.4, 1.0, 2.6)  # 23% of its box in the image, 71% of the image
        r = project_box(table, camera, 0.5)
        self.assertEqual((0, 140, 640, 340), (r.x_offset, r.y_offset, r.width, r.height))  # the bottom it fills
        aside = box_corners(0.6, 3.0, -0.9, 0.9, 1.0, 1.2)  # 3% of its box in the image, 11% of the image
        self.assertIsNone(project_box(aside, camera, 0.5))

    def test_an_image_that_is_the_subject(self):
        picture = make_picture(CONFIG, frame()[100:300, 200:280], CROP, None, "the object")
        self.assertEqual("The picture shows the object.", picture.where)

    def test_wrong_views_and_regions(self):
        for view, subject_region in [("zoom", BOX), (CONTEXT, None), (MARKED, None), (CROP, region(700, 10, 800, 20)),
                                     (CROP, region(10, 10, 10, 20))]:  # fmt: skip
            with self.assertRaises(ValueError, msg=(view, subject_region)):
                make_picture(CONFIG, frame(), view, subject_region, "the person")
        with self.assertRaises(ValueError):
            make_picture(CONFIG, np.zeros((0, 0, 3), np.uint8), WHOLE)
        with self.assertRaises(ValueError):  # a view of a subject needs its name
            make_picture(CONFIG, frame(), CROP, BOX)


BRINGUP_FILES = {
    "vlm.yaml": "views: {crop_margin: 0.1, crop_margin_pixels: 8, context_scale: 2.0, mark_colour: [255, 255, 0], "
                "mark_name: cyan, min_subject_side: 16, min_visible_part: 0.5}\npicture: {min_long_side: 448, "
                "jpeg_quality: 90, max_age: {person: 5.0, object: 300.0}, tf_timeout: 0.5}\nsubjects: {person: the person, object: the object}\n",
    "vlm_describe.md": "<!-- for the editors -->\n## instructions\nAnswer {{other}} or {{unknown}}.\n"
                       "## question\n{{where}}\n\nAttributes:\n{{attributes}}\n",
    "vlm_check.md": "## instructions\nSay {{unknown}} when you cannot tell.\n## question\n{{where}}\n\n"
                    "Question: {{question}}\n",
    "vlm_views.md": "## crop\nThe picture shows {{subject}}.\n## context\n{{Subject}} is in the middle.\n"
                    "## marked\n{{Subject}} is inside the {{mark_name}} box.\n",
}  # fmt: skip


class TestConfig(unittest.TestCase):
    """load_vlm_config reads the robot's prompts and settings from its bringup, and refuses a wrong file at once"""

    def load(self, **changed_files):
        bringup = tempfile.TemporaryDirectory()
        self.addCleanup(bringup.cleanup)
        folder = Path(bringup.name) / "parameters" / "llm"
        folder.mkdir(parents=True)
        for name, text in dict(BRINGUP_FILES, **changed_files).items():
            (folder / name).write_text(text)
        return load_vlm_config({"ROBOT_BRINGUP_PATH": bringup.name})

    def test_the_prompts_and_settings(self):
        config = self.load()
        self.assertEqual("Answer other or unknown.", config.describe.instructions)  # filled once, cached by the server
        self.assertEqual("Say unknown when you cannot tell.", config.check.instructions)
        self.assertEqual(mock_vlm_config(describe=config.describe, check=config.check, where=config.where), config)
        job = FakeJob({"seen": "", "answer": "yes"})
        check(job, config, frame(), "is the door open?", "the door", BOX)
        self.assertEqual("The door is in the middle.\n\nQuestion: is the door open?", job.question)

    def test_a_wrong_file_is_refused(self):
        for name, text in [("vlm.yaml", "views: {}\npicture: {}\n"),
                           ("vlm_describe.md", "## instructions\nLook.\n"),
                           ("vlm_check.md", BRINGUP_FILES["vlm_check.md"].replace("{{question}}", "{{questoin}}")),
                           ("vlm_views.md", "## crop\nThe picture shows {{subject}}.\n")]:  # fmt: skip
            with self.assertRaises(SettingsError, msg=name):
                self.load(**{name: text})

    def test_a_picture_age_per_kind_and_inf_for_always(self):
        ages = {"person": 5.0, "object": float("inf")}
        config = self.load(**{"vlm.yaml": BRINGUP_FILES["vlm.yaml"].replace("object: 300.0", "object: .inf")})
        self.assertEqual(ages, config.max_picture_age)
        for wrong in ("max_age: 5.0", "max_age: {person: 5.0, objects: 300.0}", "max_age: {person: -1, object: 1}"):
            text = BRINGUP_FILES["vlm.yaml"].replace("max_age: {person: 5.0, object: 300.0}", wrong)
            with self.assertRaises(SettingsError, msg=wrong):
                self.load(**{"vlm.yaml": text})

    def test_a_subject_word_for_each_kind(self):
        # design review: a vlm.yaml without the object's word failed only at the first object question
        text = BRINGUP_FILES["vlm.yaml"].replace("subjects: {person: the person, object: the object}",
                                                 "subjects: {person: the person}")  # fmt: skip
        with self.assertRaisesRegex(SettingsError, "subjects"):
            self.load(**{"vlm.yaml": text})


class TestPersonQuestions(unittest.TestCase):
    """load_person_questions reads one question per attribute from the bringup, and refuses a wrong file at once"""

    def load(self, text, attributes=("gesture", "garment")):
        bringup = tempfile.TemporaryDirectory()
        self.addCleanup(bringup.cleanup)
        folder = Path(bringup.name) / "parameters" / "llm"
        folder.mkdir(parents=True)
        (folder / "vlm_person_questions.md").write_text(text)
        return load_person_questions(attributes, {"ROBOT_BRINGUP_PATH": bringup.name})

    def test_one_question_per_attribute(self):
        text = (
            "<!-- comment -->\n## gesture\nIs the person {{value}}?\n\n## garment\nDoes the person wear a {{value}}?\n"
        )
        self.assertEqual(
            {"gesture": "Is the person {{value}}?", "garment": "Does the person wear a {{value}}?"}, self.load(text)
        )

    def test_a_missing_question_or_placeholder_is_refused(self):
        for text in (
            "## gesture\nIs the person {{value}}?\n",
            "## gesture\nIs the person {{valeu}}?\n## garment\nA?\n",
        ):
            with self.assertRaises(SettingsError, msg=text):
                self.load(text)


if __name__ == "__main__":
    unittest.main()

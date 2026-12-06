"""
Tests of robot.vlm (robot_skills.vlm_part) with a fake model, camera, ED and tf: which picture it asks about, and that
it answers UNKNOWN with the reason, never an exception, when it cannot ask (LLM_PLANNING_DISCUSSION.md 37g, 37i, 37q).
"""

import json
import unittest
from types import SimpleNamespace

import cv2
import mock
import numpy as np
import PyKDL as kdl
import rospy
from cv_bridge import CvBridge
from ed.entity import Entity
from ed.shape import RightPrism
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo

from robot_skills.test_tools.mock_vlm_config import DESCRIBE_INSTRUCTIONS, mock_vlm_config
from robot_skills.vlm import UNKNOWN, YES
from robot_skills.vlm_part import Vlm

GARMENT = {"garment": ("jacket", "shirt", "sweater")}
#: A 640 x 480 camera with focal length 500
CAMERA_INFO = CameraInfo(width=640, height=480, K=[500, 0, 320, 0, 500, 240, 0, 0, 1],
                         P=[500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0])  # fmt: skip


class FakeJob(object):
    """Answers every request with the same JSON and records (instructions, question, number of images)"""

    def __init__(self, answer, error=None):
        self.answer, self.error, self.requests = answer, error, []

    def generate(self, system_prompt, messages, schema, schema_name="answer", images=None, timeout=None):
        self.requests.append((system_prompt, messages[-1]["content"], len(images or [])))
        if self.error:
            raise self.error
        return SimpleNamespace(text=json.dumps(self.answer), latency=0.5, profile="local")


def entity(uuid, etype, z=2.0, super_types=()):
    """An entity in the camera's optical frame ("map" here, with an identity transform): 0.6 x 1.8 m, 0.4 m deep"""
    hull = [kdl.Vector(-0.3, -0.9, 0), kdl.Vector(0.3, -0.9, 0), kdl.Vector(0.3, 0.9, 0), kdl.Vector(-0.3, 0.9, 0)]
    return Entity(uuid, etype, "map", kdl.Frame(kdl.Vector(0, 0, z)), RightPrism(hull, 0.0, 0.4), {},
                  list(super_types), rospy.Time(0))  # fmt: skip


def jpeg(height=120, width=60):
    return cv2.imencode(".jpg", np.full((height, width, 3), 128, np.uint8))[1].tobytes()


class VlmPartTest(unittest.TestCase):
    def setUp(self):
        self.ed = mock.Mock()
        self.ed.get_entity_info.return_value = SimpleNamespace(measurement_image_unmasked=jpeg())
        rgb = CvBridge().cv2_to_imgmsg(np.zeros((480, 640, 3), np.uint8), "bgr8")
        rgb.header.frame_id = "camera_optical"
        self.perception = mock.Mock()
        self.perception.get_rgb_depth_caminfo.return_value = (rgb, None, CAMERA_INFO)
        identity = TransformStamped()
        identity.transform.rotation.w = 1.0
        self.tf = mock.Mock()
        self.tf.lookup_transform.return_value = identity
        for name in ("loginfo", "logwarn"):
            patcher = mock.patch("rospy." + name)
            patcher.start()
            self.addCleanup(patcher.stop)

    def part(self, job, config=None):
        return Vlm("hero", self.tf, self.perception, self.ed, job=job, config=config or mock_vlm_config())


class TestDescribe(VlmPartTest):
    def test_a_person_is_described_from_eds_picture_of_them(self):
        job = FakeJob({"garment": {"value": "jacket", "words": ""}})
        description = self.part(job).describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(("jacket", None), (description.value("garment"), description.failure))
        self.ed.get_entity_info.assert_called_once_with("person-1")
        instructions, question, images = job.requests[0]
        self.assertEqual((DESCRIBE_INSTRUCTIONS, 1), (instructions, images))
        self.assertIn("The picture shows the person.", question)

    def test_an_object_is_never_named_by_its_type(self):
        job = FakeJob({"garment": {"value": "unknown", "words": ""}})
        self.part(job).describe(entity("coke-1", "coke"), GARMENT)
        self.assertIn("The picture shows the object.", job.requests[0][1])
        self.assertNotIn("coke", job.requests[0][1])

    def test_without_a_picture_nothing_is_asked_and_all_is_unknown(self):
        self.ed.get_entity_info.return_value = SimpleNamespace(measurement_image_unmasked=b"")
        job = FakeJob({})
        description = self.part(job).describe(entity("person-1", "person"), GARMENT)
        self.assertEqual((UNKNOWN, []), (description.value("garment"), job.requests))
        self.assertIn("no picture of person-1", description.failure)

    def test_a_model_that_cannot_answer_gives_unknown_not_an_exception(self):
        job = FakeJob({}, error=RuntimeError("model server unreachable"))
        description = self.part(job).describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(UNKNOWN, description.value("garment"))
        self.assertIn("model server unreachable", description.failure)

    def test_a_robot_without_its_vlm_files_gives_unknown_not_an_exception(self):
        part = Vlm("hero", self.tf, self.perception, self.ed, job=FakeJob({}))  # the config from the bringup
        with mock.patch.dict("os.environ", {"ROBOT_BRINGUP_PATH": "/nonexistent_bringup"}):
            description = part.describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(UNKNOWN, description.value("garment"))
        self.assertIn("vlm.yaml does not exist", description.failure)


class TestCheck(VlmPartTest):
    ANSWER = {"seen": "One door stands open.", "answer": "yes"}

    def test_a_question_about_an_entity_shows_its_projected_region_with_its_surroundings(self):
        job = FakeJob(self.ANSWER)
        result = self.part(job).check("is the cabinet open?", entity("cabinet-1", "cabinet"))
        self.assertEqual((YES, "One door stands open.", None), (result.answer, result.seen, result.failure))
        self.assertIn("The cabinet is in the middle of the picture.", job.requests[0][1])
        self.tf.lookup_transform.assert_called_once()
        self.assertEqual(("camera_optical", "map"), self.tf.lookup_transform.call_args[0][:2])

    def test_a_question_without_an_entity_is_about_the_whole_image(self):
        job = FakeJob(self.ANSWER)
        self.part(job).check("is there a person in the room?")
        self.assertNotIn("middle of the picture", job.requests[0][1])
        self.tf.lookup_transform.assert_not_called()

    def test_an_entity_behind_the_camera_falls_back_to_the_whole_image(self):
        job = FakeJob(self.ANSWER)
        self.part(job).check("is the cabinet open?", entity("cabinet-1", "cabinet", z=-3.0))
        self.assertNotIn("middle of the picture", job.requests[0][1])
        self.assertTrue(job.requests[0][1].endswith("Question: is the cabinet open?"))

    def test_an_entity_without_a_transform_falls_back_to_the_whole_image(self):
        self.tf.lookup_transform.side_effect = RuntimeError("extrapolation into the future")
        job = FakeJob(self.ANSWER)
        self.assertEqual(YES, self.part(job).check("is the cabinet open?", entity("cabinet-1", "cabinet")).answer)
        self.assertNotIn("middle of the picture", job.requests[0][1])

    def test_without_a_camera_image_nothing_is_asked(self):
        self.perception.get_rgb_depth_caminfo.return_value = (None, None, None)
        job = FakeJob(self.ANSWER)
        result = self.part(job).check("is the cabinet open?")
        self.assertEqual((UNKNOWN, []), (result.answer, job.requests))
        self.assertIn("no camera image", result.failure)

    def test_an_unreadable_answer_gives_unknown(self):
        job = FakeJob("not a check")
        result = self.part(job).check("is the cabinet open?")
        self.assertEqual(UNKNOWN, result.answer)
        self.assertIn("VlmAnswerError", result.failure)


class TestMockbotVlm(unittest.TestCase):
    """Mockbot's robot.vlm: UNKNOWN unless a test sets the answer, so skills are tested without a model"""

    def test_answers_are_unknown_until_a_test_sets_them(self):
        from robot_skills.mockbot import Mockbot

        robot = Mockbot()
        person = entity("person-1", "person")
        self.assertEqual(UNKNOWN, robot.vlm.describe(person, GARMENT).value("garment"))
        self.assertIsNotNone(robot.vlm.describe(person, GARMENT).failure)
        robot.vlm.descriptions["person-1"] = {"garment": "jacket"}
        self.assertEqual(("jacket", None), (robot.vlm.describe(person, GARMENT).value("garment"),
                                            robot.vlm.describe(person, GARMENT).failure))  # fmt: skip
        self.assertEqual(UNKNOWN, robot.vlm.check("is the door open?").answer)
        robot.vlm.checks["is the door open?"] = YES
        self.assertEqual(YES, robot.vlm.check("is the door open?").answer)
        robot.vlm.check.assert_called_with("is the door open?")


if __name__ == "__main__":
    unittest.main()

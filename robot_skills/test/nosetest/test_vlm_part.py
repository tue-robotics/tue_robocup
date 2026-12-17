"""
Tests of robot.vlm (robot_skills.vlm_part) with a fake model, camera, ED and tf: which picture it asks about and where
the subject is in it, and that it answers UNKNOWN with the reason, never an exception, when it cannot ask
(LLM_PLANNING_DISCUSSION.md 37g, 37i, 37q).
"""

import json
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import cv2
import mock
import numpy as np
import PyKDL as kdl
import rospy
from cv_bridge import CvBridge
from ed.entity import Entity
from ed.shape import RightPrism, Shape
from ed_gui_server_msgs.srv import GetEntityInfoRequest
from geometry_msgs.msg import TransformStamped
from llm_client import BackendError
from sensor_msgs.msg import CameraInfo

from robot_skills import vlm
from robot_skills.test_tools.mock_vlm_config import DESCRIBE_INSTRUCTIONS, mock_vlm_config
from robot_skills.vlm import NO, UNKNOWN, YES, region
from robot_skills.vlm_part import Vlm

GARMENT = {"garment": ("jacket", "shirt", "sweater")}
#: A 640 x 480 camera with focal length 500
CAMERA_INFO = CameraInfo(width=640, height=480, K=[500, 0, 320, 0, 500, 240, 0, 0, 1],
                         P=[500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0])  # fmt: skip
NOW = rospy.Time(10000)
#: Where the person is in ED's picture of them
PERSON_REGION = region(200, 100, 280, 300)


class FakeJob(object):
    """Answers every request with the same JSON and records (instructions, question, the picture's shape)"""

    def __init__(self, answer, error=None, timeout=20.0):
        self.answer, self.error, self.requests = answer, error, []
        self.timeout = timeout  # what the job's backend waits, as llm_client's Job

    def generate(self, system_prompt, messages, schema, schema_name="answer", images=None, timeout=None):
        picture = cv2.imdecode(np.frombuffer(images[0], np.uint8), cv2.IMREAD_COLOR)
        self.requests.append((system_prompt, messages[-1]["content"], picture.shape[:2]))
        if self.error:
            raise self.error
        return SimpleNamespace(text=json.dumps(self.answer), latency=0.5, profile="local")


def entity(uuid, etype, frame=None, shape=True):
    """An entity of 0.6 x 1.8 m, 0.4 m deep; by default 2 m in front of the camera (identity transform)"""
    hull = [kdl.Vector(-0.3, -0.9, 0), kdl.Vector(0.3, -0.9, 0), kdl.Vector(0.3, 0.9, 0), kdl.Vector(-0.3, 0.9, 0)]
    return Entity(uuid, etype, "map", frame or kdl.Frame(kdl.Vector(0, 0, 2.0)),
                  RightPrism(hull, 0.0, 0.4) if shape else Shape(), {}, [], rospy.Time(0))  # fmt: skip


def jpeg(height, width):
    return cv2.imencode(".jpg", np.full((height, width, 3), 128, np.uint8))[1].tobytes()


def transform(rotation=(0, 0, 0, 1), translation=(0, 0, 0)):
    """A TransformStamped from map to the camera with this rotation (x, y, z, w) and translation"""
    stamped = TransformStamped()
    q = stamped.transform.rotation
    q.x, q.y, q.z, q.w = rotation
    t = stamped.transform.translation
    t.x, t.y, t.z = translation
    return stamped


class VlmPartTest(unittest.TestCase):
    def setUp(self):
        self.ed = mock.Mock()
        self.ed_picture(age=1.0)
        rgb = CvBridge().cv2_to_imgmsg(np.zeros((480, 640, 3), np.uint8), "bgr8")
        rgb.header.frame_id = "camera_optical"
        self.perception = mock.Mock()
        self.perception.get_rgb_image_and_info.return_value = (rgb, CAMERA_INFO)
        self.tf = mock.Mock()
        self.tf.lookup_transform.return_value = transform()
        self.log = {}
        for name in ("loginfo", "logwarn", "logerr"):
            patcher = mock.patch("rospy." + name)
            self.log[name] = patcher.start()
            self.addCleanup(patcher.stop)
        patcher = mock.patch("rospy.Time.now", return_value=NOW)
        patcher.start()
        self.addCleanup(patcher.stop)

    def ed_picture(self, age, picture=True):
        """ED's last measurement of an entity: the whole camera image, the person in it, taken `age` seconds ago"""
        self.ed.get_entity_info.return_value = SimpleNamespace(
            measurement_image_unmasked=jpeg(480, 640) if picture else b"", measurement_image_roi=PERSON_REGION,
            measurement_stamp=NOW - rospy.Duration(age))  # fmt: skip

    def part(self, job, config=None):
        return Vlm("hero", self.tf, self.perception, self.ed, job=job, config=config or mock_vlm_config())


class TestDescribe(VlmPartTest):
    def test_a_person_is_cut_from_eds_recent_picture_as_evaluated(self):
        job = FakeJob({"garment": {"value": "jacket", "words": ""}})
        description = self.part(job).describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(("jacket", None), (description.value("garment"), description.failure))
        self.ed.get_entity_info.assert_called_once_with("person-1", GetEntityInfoRequest.WHOLE_IMAGE)
        instructions, question, shape = job.requests[0]
        self.assertEqual((DESCRIBE_INSTRUCTIONS, (448, 179)), (instructions, shape))  # 80 x 200 + 10 %, enlarged
        self.assertIn("The picture shows the person.", question)
        self.perception.get_rgb_image_and_info.assert_not_called()

    def test_an_object_is_never_named_by_its_type(self):
        job = FakeJob({"garment": {"value": "unknown", "words": ""}})
        self.part(job).describe(entity("coke-1", "coke"), GARMENT)
        self.assertIn("The picture shows the object.", job.requests[0][1])
        self.assertNotIn("coke", job.requests[0][1])

    def test_an_objects_picture_counts_longer_than_a_persons(self):
        ages = {"person": 5.0, "object": 300.0}  # people move, objects seldom (vlm.yaml picture.max_age)
        self.ed_picture(age=60.0)
        job = FakeJob({"garment": {"value": "unknown", "words": ""}})
        self.part(job, mock_vlm_config(max_picture_age=ages)).describe(entity("coke-1", "coke"), GARMENT)
        self.perception.get_rgb_image_and_info.assert_not_called()  # ED's picture of a minute ago
        self.ed_picture(age=10.0)
        description = self.part(FakeJob({}), mock_vlm_config(max_picture_age=ages)).describe(
            entity("person-1", "person", shape=False), GARMENT
        )
        self.assertIn("no picture of person-1 of the last 5.0 s", description.failure)

    def test_a_picture_that_always_counts_is_used_at_any_age(self):
        self.ed_picture(age=9000.0)  # 2.5 hours
        job = FakeJob({"garment": {"value": "unknown", "words": ""}})
        config = mock_vlm_config(max_picture_age={"person": 5.0, "object": float("inf")})
        self.part(job, config).describe(entity("coke-1", "coke"), GARMENT)
        self.perception.get_rgb_image_and_info.assert_not_called()

    def test_without_a_recent_picture_furniture_is_found_in_the_camera_image(self):
        self.ed_picture(age=400.0)  # older than an object's max_picture_age (300 s)
        job = FakeJob({"garment": {"value": "unknown", "words": ""}})
        self.part(job).describe(entity("cabinet", "cabinet"), GARMENT)
        self.assertEqual((540, 180), job.requests[0][2])  # the projected 150 x 450 with 10 %
        self.perception.get_rgb_image_and_info.assert_called_once()

    def test_without_a_recent_picture_a_person_without_a_shape_is_unknown(self):
        for age, picture in [(10.0, True), (0.0, False)]:
            self.ed_picture(age, picture)
            job = FakeJob({})
            description = self.part(job).describe(entity("person-1", "person", shape=False), GARMENT)
            self.assertEqual((UNKNOWN, []), (description.value("garment"), job.requests))
            self.assertIn("no picture of person-1", description.failure)

    def test_a_request_out_of_the_callers_time_is_out_of_time_not_a_broken_model(self):
        # the final check of P4 (r1 F3): a search's deadline that cuts a request is the search running out of time
        part = self.part(FakeJob({}, error=BackendError("read timed out", unavailable=True, timed_out=True)))
        check = part.check("is the person waving?", entity("person-1", "person"), timeout=2.0, recent_picture=True)
        description = part.describe(entity("person-1", "person"), GARMENT, timeout=2.0)
        self.assertEqual((UNKNOWN, True, True), (check.answer, check.out_of_time, description.out_of_time))
        self.assertIn("read timed out", check.failure)
        self.assertTrue(part._operational)
        # without a time of the caller's, a request that times out is a model that does not answer
        part.describe(entity("person-1", "person"), GARMENT)
        self.assertFalse(part._operational)

    def test_a_request_out_of_a_time_no_shorter_than_the_jobs_is_a_model_that_does_not_answer(self):
        # design review: a model that hangs under a caller's deadline is reported, not taken for the caller's time
        part = self.part(FakeJob({}, error=BackendError("read timed out", unavailable=True, timed_out=True)))
        description = part.describe(entity("person-1", "person"), GARMENT, timeout=20.0)  # the job's own 20 s
        self.assertEqual((False, False), (description.out_of_time, part._operational))
        self.assertIn("read timed out", description.failure)

    def test_an_unreachable_model_gives_unknown_and_the_part_is_not_operational_until_it_answers(self):
        part = self.part(FakeJob({}, error=BackendError("no connection", unavailable=True)))
        description = part.describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(UNKNOWN, description.value("garment"))
        self.assertIn("no connection", description.failure)
        self.assertFalse(part._operational)
        part._job = FakeJob({"garment": {"value": "jacket", "words": ""}})
        part.describe(entity("person-1", "person"), GARMENT)
        self.assertTrue(part._operational)

    def test_a_wrong_call_gives_unknown_and_is_logged_as_an_error(self):
        job = FakeJob({})
        description = self.part(job).describe(entity("person-1", "person"), {"garment": "jacket"})  # not a list
        self.assertEqual((UNKNOWN, []), (description.value("garment"), job.requests))
        self.assertIn("wrong call", description.failure)
        self.log["logerr"].assert_called_once()

    def test_any_other_failure_gives_unknown_not_an_exception(self):
        self.ed.get_entity_info.side_effect = RuntimeError("ED is gone")
        description = self.part(FakeJob({})).describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(UNKNOWN, description.value("garment"))
        self.assertIn("ED is gone", description.failure)

    def test_an_unreadable_picture_of_ed_is_a_failure_not_a_wrong_call(self):
        """Regression (review A8.2): a corrupt picture was logged as a bug of the caller"""
        self.ed.get_entity_info.return_value.measurement_image_unmasked = b"not a jpeg"
        job = FakeJob({})
        description = self.part(job).describe(entity("person-1", "person"), GARMENT)
        self.assertEqual((UNKNOWN, []), (description.value("garment"), job.requests))
        self.assertIn("cannot read ED's picture of person-1", description.failure)
        self.log["logerr"].assert_not_called()

    def test_the_subject_is_the_callers_name_or_the_person_by_any_of_its_types(self):
        job = FakeJob({"garment": {"value": "jacket", "words": ""}})
        self.part(job).describe(entity("person-1", "person"), GARMENT, subject="the guest")
        guest = Entity(
            "guest-1", "", "map", kdl.Frame(kdl.Vector(0, 0, 2.0)), Shape(), {}, ["person"], rospy.Time(0)
        )  # ED typed it only by a super type
        self.part(job).describe(guest, GARMENT)
        self.assertIn("The picture shows the guest.", job.requests[0][1])
        self.assertIn("The picture shows the person.", job.requests[1][1])

    def test_the_meanings_and_the_time_limit_reach_the_model(self):
        meanings = {"garment": "the outermost garment"}
        with mock.patch("robot_skills.vlm_part.vlm.describe", wraps=vlm.describe) as tool:
            self.part(FakeJob({"garment": {"value": "jacket", "words": ""}})).describe(
                entity("person-1", "person"), GARMENT, meanings, timeout=7.0
            )
        self.assertEqual((meanings, 7.0), (tool.call_args[1]["meanings"], tool.call_args[1]["timeout"]))

    def test_a_model_that_cannot_be_set_up_gives_unknown(self):
        from llm_client import SettingsError

        part = Vlm("hero", self.tf, self.perception, self.ed, config=mock_vlm_config())  # the job made at first use
        with mock.patch("llm_client.for_job", side_effect=SettingsError("no vlm job in llm_client.yaml")):
            description = part.describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(UNKNOWN, description.value("garment"))
        self.assertIn("no vlm job", description.failure)

    def test_questions_from_several_threads_set_the_part_up_once(self):
        # 37w: a person search asks about everyone at once; the first questions race to set the part up
        made = []

        def slow_job(name):
            time.sleep(0.2)  # long enough for the other threads to arrive while the first one sets up
            made.append(name)
            job = FakeJob({"seen": "", "answer": "yes"})
            job.describe = lambda: "fake vlm job"  # the part logs which model it uses
            return job

        part = Vlm("hero", self.tf, self.perception, self.ed, config=mock_vlm_config())  # the job made at first use
        with mock.patch("llm_client.for_job", side_effect=slow_job):
            with ThreadPoolExecutor(max_workers=4) as pool:
                answers = list(pool.map(lambda i: part.check("Is the person waving?", entity("person-{}".format(i),
                                                                                             "person"),
                                                             recent_picture=True).answer, range(4)))  # fmt: skip
        self.assertEqual(([YES] * 4, ["vlm"]), (answers, made))

    def test_a_wrong_argument_gives_unknown_not_an_exception(self):
        for attributes in (None, 3):
            result = self.part(FakeJob({})).describe(entity("person-1", "person"), attributes)
            self.assertIn("wrong call", result.failure)

    def test_a_robot_without_its_vlm_files_gives_unknown_not_an_exception(self):
        part = Vlm("hero", self.tf, self.perception, self.ed, job=FakeJob({}))  # the config from the bringup
        with mock.patch.dict("os.environ", {"ROBOT_BRINGUP_PATH": "/nonexistent_bringup"}):
            description = part.describe(entity("person-1", "person"), GARMENT)
        self.assertEqual(UNKNOWN, description.value("garment"))
        self.assertIn("vlm.yaml does not exist", description.failure)


class TestCheck(VlmPartTest):
    ANSWER = {"seen": "One door stands open.", "answer": "yes"}

    def check(self, job, question, an_entity=None, subject="the cabinet", timeout=None):
        """The part's check (with the subject's name when it is about an entity), and the region it gave the tool
        (None for the whole image)"""
        with mock.patch("robot_skills.vlm_part.vlm.check", wraps=vlm.check) as tool:
            result = self.part(job).check(question, an_entity, subject if an_entity else None, timeout)
        shown = tool.call_args[0][5] if tool.called and len(tool.call_args[0]) > 5 else None
        return result, shown and (shown.x_offset, shown.y_offset, shown.width, shown.height)

    def test_a_question_about_an_entity_shows_its_projected_region_with_its_surroundings(self):
        job = FakeJob(self.ANSWER)
        result, shown = self.check(job, "is the cabinet open?", entity("cabinet-1", "cabinet"))
        self.assertEqual((YES, "One door stands open.", None), (result.answer, result.seen, result.failure))
        self.assertEqual((245, 15, 150, 450), shown)
        self.assertIn("The cabinet is in the middle of the picture.", job.requests[0][1])
        # the transform at the image's own time: where the camera was when it took the picture (A12)
        self.assertEqual(("camera_optical", "map", self.perception.get_rgb_image_and_info()[0].header.stamp),
                         self.tf.lookup_transform.call_args[0][:3])  # fmt: skip

    def test_a_question_about_a_person_as_seen_uses_eds_recent_picture(self):
        # 37w: a person of the latest detection, asked about after the head turned on
        job = FakeJob(self.ANSWER)
        result = self.part(job).check("Is the person waving?", entity("person-1", "person"), "the person",
                                      recent_picture=True)  # fmt: skip
        self.assertEqual((YES, None), (result.answer, result.failure))
        self.ed.get_entity_info.assert_called_once_with("person-1", GetEntityInfoRequest.WHOLE_IMAGE)
        self.perception.get_rgb_image_and_info.assert_not_called()
        self.assertIn("The person is in the middle of the picture.", job.requests[0][1])

    def test_a_person_is_named_as_describe_names_them(self):
        # the robot's word for a person (vlm.yaml subjects), so that a caller need not repeat it
        job = FakeJob(self.ANSWER)
        result = self.part(job).check("Is the person waving?", entity("person-1", "person"), recent_picture=True)
        self.assertEqual((YES, None), (result.answer, result.failure))
        self.assertIn("The person is in the middle of the picture.", job.requests[0][1])

    def test_the_questions_about_a_person_are_read_once_per_set_of_attributes(self):
        part = self.part(FakeJob(self.ANSWER))
        with mock.patch("robot_skills.vlm_part.vlm.load_person_questions",
                        return_value={"garment": "A {{value}}?"}) as load:  # fmt: skip
            self.assertEqual({"garment": "A {{value}}?"}, part.person_questions(["garment"]))
            self.assertEqual({"garment": "A {{value}}?"}, part.person_questions(["garment"]))
        load.assert_called_once_with(("garment",))

    def test_a_question_about_an_entity_needs_its_name_from_the_caller(self):
        """The part does not name entities (decision of 2026-12-10, review U26): an ED type such as "waypoint" or none
        gave "The object is in the middle of the picture. Question: is the closet open?"; the caller names it
        (robot_smach_states spoken_name), else the call is wrong"""
        job = FakeJob(self.ANSWER)
        result, _ = self.check(job, "is the closet open?", entity("closet", ""), subject=None)
        self.assertEqual((UNKNOWN, []), (result.answer, job.requests))
        self.assertIn("wrong call", result.failure)
        self.log["logerr"].assert_called_once()

    def test_the_time_limit_reaches_the_model(self):
        with mock.patch("robot_skills.vlm_part.vlm.check", wraps=vlm.check) as tool:
            self.part(FakeJob(self.ANSWER)).check("is the cabinet open?", entity("cabinet-1", "cabinet"),
                                                  "the cabinet", timeout=7.0)  # fmt: skip
        self.assertEqual(7.0, tool.call_args[1]["timeout"])

    def test_the_region_follows_the_camera_transform(self):
        # A12: the camera turned a quarter about its y axis; the cabinet 2 m along map's -x is then in front of it
        self.tf.lookup_transform.return_value = transform((0, 0.7071068, 0, 0.7071068))
        cabinet = entity("cabinet-1", "cabinet", kdl.Frame(kdl.Vector(-2.0, 0, 0)))
        _, shown = self.check(FakeJob(self.ANSWER), "is the cabinet open?", cabinet)
        self.assertEqual((320, 0, 118, 480), shown)  # x 0..0.4 m at 1.7..2.3 m; y beyond the image clipped

    def test_the_region_follows_a_moved_camera(self):
        # A12: the map seen from a camera 1 m to the right of its origin: the cabinet in front of the origin appears
        # 1 m to the left (x -1.3..-0.7 m at 2..2.4 m: pixels -5..174, cut at the image's left edge)
        self.tf.lookup_transform.return_value = transform(translation=(-1.0, 0, 0))
        _, shown = self.check(FakeJob(self.ANSWER), "is the cabinet open?", entity("cabinet-1", "cabinet"))
        self.assertEqual((0, 15, 174, 450), shown)

    def test_an_entity_mostly_outside_the_image_is_unknown(self):
        # 2 m ahead and 1.6 m to the right: only its left edge is in view, less than half of it
        job = FakeJob(self.ANSWER)
        result, _ = self.check(
            job, "is the cabinet open?", entity("cabinet-1", "cabinet", kdl.Frame(kdl.Vector(1.6, 0, 2.0)))
        )
        self.assertEqual((UNKNOWN, []), (result.answer, job.requests))
        self.assertIn("not in view", result.failure)

    def test_a_question_without_an_entity_is_about_the_whole_image(self):
        job = FakeJob(self.ANSWER)
        result, shown = self.check(job, "is there a person in the room?")
        self.assertEqual((YES, None), (result.answer, shown))
        self.assertEqual((480, 640), job.requests[0][2])
        self.tf.lookup_transform.assert_not_called()

    def test_an_entity_that_cannot_be_shown_is_unknown_never_the_whole_image(self):
        # D1: an answer about the whole image would be about something else
        unreachable = mock.Mock(side_effect=RuntimeError("extrapolation into the future"))
        for case, an_entity, lookup in [
            ("behind the camera", entity("cabinet-1", "cabinet", kdl.Frame(kdl.Vector(0, 0, -3.0))), None),
            ("no transform", entity("cabinet-1", "cabinet"), unreachable),
            ("an empty shape (a room)", entity("kitchen", "room", shape=False), None),  # A1: no exception
        ]:  # fmt: skip
            self.tf.lookup_transform.side_effect = lookup
            job = FakeJob(self.ANSWER)
            result, _ = self.check(job, "is the cabinet open?", an_entity)
            self.assertEqual((UNKNOWN, []), (result.answer, job.requests), case)
            self.assertIsNotNone(result.failure, case)

    def test_without_a_usable_camera_image_nothing_is_asked(self):
        other_size = CameraInfo(width=1280, height=960, P=CAMERA_INFO.P)
        rgb_16 = CvBridge().cv2_to_imgmsg(np.zeros((480, 640), np.uint16), "16UC1")  # A2: no exception
        for camera, said in [((None, None), "no camera image"), ((rgb_16, other_size), "1280 x 960"),
                             ((rgb_16, CAMERA_INFO), "16UC1")]:  # fmt: skip
            self.perception.get_rgb_image_and_info.return_value = camera
            job = FakeJob(self.ANSWER)
            result, _ = self.check(job, "is the cabinet open?")
            self.assertEqual((UNKNOWN, []), (result.answer, job.requests), said)
            self.assertIn(said, result.failure)

    def test_an_unreadable_answer_gives_unknown(self):
        result, _ = self.check(FakeJob("not a check"), "is the cabinet open?")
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
        door = entity("door-1", "door")
        self.assertEqual(YES, robot.vlm.check("is the door open?", door, subject="the door").answer)
        unnamed = robot.vlm.check("is the door open?", door)  # as the real part: the caller names the entity
        self.assertEqual(UNKNOWN, unnamed.answer)
        self.assertIn("wrong call", unnamed.failure)

    def test_questions_about_a_person_are_answered_from_the_descriptions(self):
        from robot_skills.mockbot import Mockbot

        robot = Mockbot()
        person = entity("person-1", "person")
        question = robot.vlm.person_questions(["gesture"])["gesture"].replace("{{value}}", "raising their left arm")
        self.assertIsNotNone(robot.vlm.check(question, person, "the person").failure)  # nothing set: as no model
        robot.vlm.descriptions["person-1"] = {"gesture": "raising_left_arm"}
        self.assertEqual(YES, robot.vlm.check(question, person, "the person").answer)
        robot.vlm.descriptions["person-1"] = {"gesture": "pointing_left"}
        self.assertEqual(NO, robot.vlm.check(question, person, "the person").answer)
        robot.vlm.descriptions["person-1"] = {}
        self.assertEqual((UNKNOWN, None), (robot.vlm.check(question, person, "the person").answer,
                                           robot.vlm.check(question, person, "the person").failure))  # fmt: skip


if __name__ == "__main__":
    unittest.main()

"""
robot.vlm: the robot's questions about what it sees, answered by a vision-language model (LLM_PLANNING_DISCUSSION.md
37f-37i, 37q), through robot_skills.vlm's describe and check and llm_client.

Where the picture comes from:

- describe: ED's last measurement of the entity (the whole camera image of that measurement, with where the entity is
  in it) when it is at most max_picture_age old (vlm.yaml, one age for a person and one for an object); else the
  current camera image with the entity's region
  projected from its shape (furniture, an old picture);
- check: the current camera image, with the entity's projected region, or the whole image for a question without an
  entity. A question about an entity that cannot be shown (out of view, no shape) is answered UNKNOWN, never about the
  whole image instead. With recent_picture, the picture of describe: a person of the latest detection is asked about
  as they were seen, after the head has turned on.

It can be asked from several threads at once (a person search asks its checks in parallel, 37w); the model server
answers as many at the same time as it has slots.

It never raises into a skill: when it cannot ask (no picture, no camera image, the entity out of view, no model server)
or cannot read the answer, every answer is UNKNOWN with the reason in `failure`, and the reason is logged (a wrong call
as an error). While the model server cannot be reached the part is not operational.
"""

import threading

import cv2
import numpy as np
import PyKDL as kdl
import rospy
from cv_bridge import CvBridge
from ed_gui_server_msgs.srv import GetEntityInfoRequest
from llm_client import BackendError
from tf2_kdl import transform_to_kdl

from robot_skills import vlm
from robot_skills.robot_part import RobotPart
from robot_skills.util.llm_logs import forward_llm_client_logs
from robot_skills.vlm.projection import box_corners, project_box

#: llm_client's job for the VLM (llm_client.yaml)
VLM_JOB = "vlm"


class CannotAsk(Exception):
    """The model cannot be asked: no picture, no camera image, the entity out of view"""


class Vlm(RobotPart):
    """
    Describe an entity, or ask a yes-or-no question about what the camera sees, with a vision-language model.

    Example: robot.vlm.describe(person, {"garment": ["jacket", "shirt", ...]}) -> DescribeResult(garment=jacket)
             robot.vlm.check("is the cabinet open?", cabinet, "the cabinet") -> CheckResult(yes, 'One door stands
             open.')

    The caller names what it asks about (robot_smach_states.util.entity_descriptions.spoken_name): this part takes
    pictures and asks, it does not name things.
    """

    def __init__(self, robot_name, tf_buffer, perception, ed, job=None, config=None):
        """
        :param robot_name: the robot's name
        :param tf_buffer: tf2_ros Buffer
        :param perception: the robot's Perception part (camera images)
        :param ed: the robot's ED part (entities and their pictures)
        :param job: the model, anything with llm_client Job's generate and timeout; default llm_client.for_job("vlm")
        :param config: vlm.VlmConfig, the prompts and picture settings; default vlm.load_vlm_config() (the bringup's)
        Both defaults are made at the first question, so that a missing file shows when the VLM is used, not when the
        robot starts.
        """
        super(Vlm, self).__init__(robot_name=robot_name, tf_buffer=tf_buffer)
        self._perception = perception
        self._ed = ed
        self._job = job
        self._config = config
        self._person_questions = {}  # attributes -> their questions, read once
        self._setup_lock = threading.Lock()  # the first questions may come from several threads at once
        self._bridge = CvBridge()
        forward_llm_client_logs()

    def describe(self, entity, attributes, meanings=None, subject=None, timeout=None):
        """
        The attributes of a person or object, from ED's recent picture of it, else from the current camera image.

        Example: describe(person, {"garment": ["jacket", "shirt"]}, PERSON_ATTRIBUTE_MEANINGS)
            -> DescribeResult(garment=jacket)

        :param entity: ed Entity
        :param attributes: dict attribute -> its values (person_attributes_to_describe(),
            object_attributes_to_describe())
        :param meanings: dict attribute -> what it means (PERSON_ATTRIBUTE_MEANINGS); None for none
        :param subject: what the entity is, as the prompt names it; default the robot's name for a person or an object
            (vlm.yaml subjects: never its type, which would tell the model the answer)
        :param timeout: seconds for the answer; default the job's
        :return: vlm.DescribeResult with an answer for every attribute; all UNKNOWN with `failure` when it could not ask
        """

        def ask():
            job, config = self._setup()
            image, subject_region = self._entity_picture(entity, config)
            name = subject or config.subjects[subject_kind(entity)]
            return vlm.describe(job, config, image, attributes, name, subject_region, meanings=meanings,
                                timeout=timeout)  # fmt: skip

        return self._ask("describe {}".format(getattr(entity, "uuid", entity)), ask,
                         lambda failure: vlm.DescribeResult.unknown(attributes, failure), timeout)  # fmt: skip

    def check(self, question, entity=None, subject=None, timeout=None, recent_picture=False):
        """
        The answer to a yes-or-no question about the current camera image: about an entity in it (its region projected
        from ED's shape, shown with its surroundings), or about the whole image. Looking at the entity first is the
        caller's step.

        Example: check("is the cabinet open?", cabinet, "the cabinet") -> CheckResult(yes, 'One door stands open.')

        :param question: a closed question, e.g. "is the cabinet open?"
        :param entity: ed Entity the question is about; None for the whole image
        :param subject: the entity's name, as the question names it, e.g. "the cabinet" (spoken_name); needed with an
            entity other than a person (a person is named as describe names them): without it the call is wrong
            (UNKNOWN, logged as an error)
        :param timeout: seconds for the answer; default the job's
        :param recent_picture: ask about ED's recent picture of the entity, as describe does (a person of the latest
            detection), instead of the current camera image
        :return: vlm.CheckResult; UNKNOWN with `failure` when it could not ask, also when the entity cannot be shown
        """

        def ask():
            if entity is not None and not subject and not is_person(entity):
                raise ValueError("a question about {} needs its name (subject), e.g. from spoken_name".format(
                    getattr(entity, "uuid", entity)))  # fmt: skip
            job, config = self._setup()
            name = subject or (config.subjects[subject_kind(entity)] if entity is not None else None)
            if recent_picture and entity is not None:
                image, subject_region = self._entity_picture(entity, config)
            else:
                image, subject_region = self._camera_picture(config, entity)
            return vlm.check(job, config, image, question, name, subject_region, timeout=timeout)

        return self._ask("check '{}'".format(question), ask, vlm.CheckResult.unknown, timeout)

    def _ask(self, what, ask, unknown, timeout=None):
        """
        The answer of ask(), or unknown(failure) when it fails: never an exception into a skill. A request cut by the
        caller's timeout, shorter than the job's own, is out_of_time (the caller's time ran out, e.g. a search at its
        deadline) and leaves the part operational; a model that cannot answer otherwise (also within the job's own
        time) makes it not operational until it answers again.
        """
        try:
            result = ask()
        except CannotAsk as e:
            return self._failed(unknown, what, e, rospy.logwarn)
        except BackendError as e:
            own_timeout = self._job.timeout if self._job is not None else None
            out_of_time = e.timed_out and None not in (timeout, own_timeout) and timeout < own_timeout
            if e.unavailable and not out_of_time:
                self._operational = False
            result = self._failed(unknown, what, e, rospy.logwarn)
            result.out_of_time = out_of_time
            return result
        except vlm.VlmAnswerError as e:
            return self._failed(unknown, what, e, rospy.logwarn)
        except ValueError as e:  # arguments the tools refuse: a bug in the caller
            return self._failed(unknown, what, "wrong call: {}".format(e), rospy.logerr)
        except Exception as e:  # noqa: B902 settings, files, images: never into a skill
            return self._failed(unknown, what, "{}: {}".format(type(e).__name__, e), rospy.logerr)
        self._operational = True
        rospy.loginfo("VLM {}: {}{}".format(what, result, _cost(result.completion)))
        return result

    @staticmethod
    def _failed(unknown, what, failure, log):
        """
        The unknown answer of a question that could not be asked or answered, with why, logged.

        Example: _failed(vlm.CheckResult.unknown, "check 'is the door open?'", CannotAsk("no camera image"),
            rospy.logwarn) -> CheckResult(unknown, ''; failed: no camera image (CannotAsk))
        """
        failure = "{} ({})".format(failure, type(failure).__name__) if isinstance(failure, Exception) else failure
        log("VLM {}: {}".format(what, failure))
        return unknown(failure)

    def person_questions(self, attributes):
        """
        The robot's yes-or-no question about a person for each attribute (vlm.load_person_questions, its bringup), read
        once.

        Example: person_questions(["garment"]) -> {"garment": "Is the outermost garment on the person's upper body a
            {{value}}?"}

        :raises llm_client.SettingsError: when the robot's file lacks a question
        """
        key = tuple(sorted(attributes))
        with self._setup_lock:
            if key not in self._person_questions:
                self._person_questions[key] = vlm.load_person_questions(key)
        return dict(self._person_questions[key])

    def _setup(self):
        """The model and the robot's VLM configuration, made at the first question"""
        with self._setup_lock:
            if self._job is None:
                from llm_client import for_job

                self._job = for_job(VLM_JOB)
                rospy.loginfo("VLM: {}".format(self._job.describe()))
            if self._config is None:
                self._config = vlm.load_vlm_config()
        return self._job, self._config

    def _entity_picture(self, entity, config):
        """
        The image to describe an entity from, and its region in it: ED's picture of its last measurement when at most
        config.max_picture_age old (the age of its kind: a person moves, an object seldom), else the current camera
        image with the projected region.

        :raises CannotAsk: when there is neither
        """
        info = self._ed.get_entity_info(entity.uuid, GetEntityInfoRequest.WHOLE_IMAGE)  # every view can be cut from it
        picture = bytes(info.measurement_image_unmasked)
        max_age = config.max_picture_age[subject_kind(entity)]
        age = (rospy.Time.now() - info.measurement_stamp).to_sec() if picture else None
        if picture and age <= max_age:
            image = cv2.imdecode(np.frombuffer(picture, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise CannotAsk("cannot read ED's picture of {} ({} bytes)".format(entity.uuid, len(picture)))
            return image, info.measurement_image_roi
        if not _has_shape(entity):
            raise CannotAsk("ED has no picture of {} of the last {} s, and no shape to find it in the camera image"
                            .format(entity.uuid, max_age))  # fmt: skip
        return self._camera_picture(config, entity)

    def _camera_picture(self, config, entity=None):
        """
        The current camera image, and the entity's region in it (None without an entity).

        :raises CannotAsk: when there is no camera image, or the entity cannot be shown in it
        """
        image_msg, camera_info = self._perception.get_rgb_image_and_info()
        if image_msg is None:
            raise CannotAsk("no camera image")
        if (camera_info.width, camera_info.height) != (image_msg.width, image_msg.height):
            raise CannotAsk("the camera info is for a {} x {} image, the image is {} x {}".format(
                camera_info.width, camera_info.height, image_msg.width, image_msg.height))  # fmt: skip
        image = self._bridge.imgmsg_to_cv2(image_msg, "bgr8")
        if entity is None:
            return image, None
        return image, self._projected_region(config, entity, image_msg.header, camera_info)

    def _projected_region(self, config, entity, header, camera_info):
        """
        The entity's shape as a region of the camera image (sensor_msgs/RegionOfInterest).

        :raises CannotAsk: when it has no shape or pose, there is no transform, or it is out of view
        """
        if not _has_shape(entity) or entity.pose is None:
            raise CannotAsk("{} has no shape to find it in the camera image".format(entity.uuid))
        try:
            stamped = self.tf_buffer.lookup_transform(header.frame_id, entity.pose.header.frame_id, header.stamp,
                                                      rospy.Duration(config.tf_timeout))  # fmt: skip
        except Exception as e:  # noqa: B902 tf2 lookup, connectivity and extrapolation errors
            raise CannotAsk("no transform to {} from the camera: {}".format(entity.uuid, e))
        to_camera = transform_to_kdl(stamped) * entity.pose.frame
        shape = entity.shape
        corners = [
            to_camera * kdl.Vector(*corner)
            for corner in box_corners(shape.x_min, shape.x_max, shape.y_min, shape.y_max, shape.z_min, shape.z_max)
        ]
        subject_region = project_box([(c.x(), c.y(), c.z()) for c in corners], camera_info, config.min_visible_part)
        if subject_region is None:
            raise CannotAsk("{} is not in view of the camera".format(entity.uuid))
        return subject_region


def _has_shape(entity):
    """Whether ED gave the entity a shape with a volume (a room or a waypoint has none: an empty shape)"""
    return getattr(getattr(entity, "shape", None), "has_volume", False)


def subject_kind(entity):
    """
    The kind of subject an entity is, for its picture age and words (vlm.SUBJECT_KINDS): "person" or "object"
    (furniture too). Example: subject_kind(coke) -> "object"
    """
    return "person" if is_person(entity) else "object"


def is_person(entity):
    """Whether ED made the entity a person (the people plugin types every person "person")"""
    return entity.etype == "person" or "person" in (getattr(entity, "super_types", None) or [])


def _cost(completion):
    """The latency and profile of a request, for the log"""
    if completion is None:
        return ""
    return " ({:.1f} s, {})".format(completion.latency, completion.profile)

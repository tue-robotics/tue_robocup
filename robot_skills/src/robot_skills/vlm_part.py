"""
robot.vlm: the robot's questions about what it sees, answered by a vision-language model (LLM_PLANNING_DISCUSSION.md
37f-37i, 37q). It finds the picture (an entity's own image from ED, or the camera frame with the entity's region) and
asks robot_skills.vlm's describe or check through llm_client.

It never raises into a skill: when it cannot ask (no picture, no camera image, no model server) or cannot read the
answer, every answer is UNKNOWN with the reason in `failure`, and the reason is logged.
"""

import cv2
import numpy as np
import PyKDL as kdl
import rospy
from cv_bridge import CvBridge
from tf2_kdl import transform_to_kdl

from robot_skills import vlm
from robot_skills.robot_part import RobotPart
from robot_skills.util.llm_logs import forward_llm_client_logs
from robot_skills.vlm.projection import box_corners, project_box

#: llm_client's job for the VLM (llm_client.yaml)
VLM_JOB = "vlm"
#: Seconds to wait for a transform of the camera image's time
TF_TIMEOUT = 0.5


class Vlm(RobotPart):
    """
    Describe an entity, or ask a yes-or-no question about what the camera sees, with a vision-language model.

    Example: robot.vlm.describe(person, {"garment": ["jacket", "shirt", ...]}) -> DescribeResult(garment=jacket)
             robot.vlm.check("is the cabinet open?", cabinet) -> CheckResult(yes, 'One door stands open.')
    """

    def __init__(self, robot_name, tf_buffer, perception, ed, job=None, config=None):
        """
        :param robot_name: the robot's name
        :param tf_buffer: tf2_ros Buffer
        :param perception: the robot's Perception part (camera images)
        :param ed: the robot's ED part (entities and their images)
        :param job: the model, anything with llm_client Job's generate; default llm_client.for_job("vlm")
        :param config: vlm.VlmConfig, the prompts and picture settings; default vlm.load_vlm_config() (the bringup's)
        Both defaults are made at the first question, so that a missing file shows when the VLM is used, not when the
        robot starts.
        """
        super(Vlm, self).__init__(robot_name=robot_name, tf_buffer=tf_buffer)
        self._perception = perception
        self._ed = ed
        self._job = job
        self._config = config
        self._bridge = CvBridge()
        forward_llm_client_logs()

    def describe(self, entity, attributes, meanings=None, subject=None, timeout=None):
        """
        The attributes of a person or object, from ED's image of its last measurement (the entity cut out with a small
        border; ED keeps one for people too, 37q).

        :param entity: ed Entity
        :param attributes: dict attribute -> its values (person_attributes_to_describe(),
            object_attributes_to_describe())
        :param meanings: dict attribute -> what it means (PERSON_ATTRIBUTE_MEANINGS); None for none
        :param subject: what the entity is, as the prompt names it; default "the person" or "the object" (never its
            type: that would tell the model the answer)
        :param timeout: seconds for the answer; default the job's
        :return: vlm.DescribeResult with an answer for every attribute; all UNKNOWN with `failure` when it could not ask
        """
        if subject is None:
            subject = "the person" if _is_person(entity) else "the object"
        image = self._entity_image(entity)
        if image is None:
            return self._unknown_description(attributes, "ED has no picture of {}".format(entity.uuid))
        try:
            job, config = self._setup()
            description = vlm.describe(job, config, image, attributes, subject, meanings=meanings, timeout=timeout)
        except Exception as e:  # noqa: B902 llm_client.BackendError, vlm.VlmAnswerError, settings, files: never raise
            return self._unknown_description(attributes, "{} of {}: {}".format(type(e).__name__, entity.uuid, e))
        rospy.loginfo("VLM describe {}: {}{}".format(entity.uuid, description, _cost(description.completion)))
        return description

    def check(self, question, entity=None, subject=None, timeout=None):
        """
        The answer to a yes-or-no question about the current camera image: about an entity in it (its region projected
        from ED's shape, shown with its surroundings), or about the whole image.

        When the entity's region cannot be shown (behind or mostly outside the image, no shape, no transform), the whole
        image is asked, and the question must name the entity ("is the cabinet open?"). Looking at the entity first is
        the caller's step.

        :param question: a closed question, e.g. "is the cabinet open?"
        :param entity: ed Entity the question is about; None for the whole image
        :param subject: what the entity is, as the prompt names it; default "the <its type>", e.g. "the cabinet"
        :param timeout: seconds for the answer; default the job's
        :return: vlm.CheckResult; UNKNOWN with `failure` when it could not ask
        """
        rgb, _, camera_info = self._perception.get_rgb_depth_caminfo()
        if rgb is None or camera_info is None:
            return self._unknown_check("no camera image for '{}'".format(question))
        image = self._bridge.imgmsg_to_cv2(rgb, "bgr8")
        subject_region = self._entity_region(entity, rgb, camera_info) if entity is not None else None
        if entity is not None and subject is None:
            subject = "the {}".format(str(entity.etype or "object").replace("_", " "))
        try:
            job, config = self._setup()
            if subject_region is None:
                result = vlm.check(job, config, image, question, timeout=timeout)
            else:
                result = vlm.check(job, config, image, question, subject, subject_region, timeout=timeout)
        except Exception as e:  # noqa: B902 llm_client.BackendError, vlm.VlmAnswerError, settings, files: never raise
            return self._unknown_check("{} for '{}': {}".format(type(e).__name__, question, e))
        rospy.loginfo("VLM check '{}' ({}): {}{}".format(
            question, "whole image" if subject_region is None else "region {}".format(_corners(subject_region)), result,
            _cost(result.completion)))  # fmt: skip
        return result

    def _setup(self):
        """The model and the robot's VLM configuration, made at the first question"""
        if self._job is None:
            from llm_client import for_job

            self._job = for_job(VLM_JOB)
            rospy.loginfo("VLM: {}".format(self._job.describe()))
        if self._config is None:
            self._config = vlm.load_vlm_config()
        return self._job, self._config

    def _entity_image(self, entity):
        """ED's picture of the entity (BGR), or None"""
        data = bytes(self._ed.get_entity_info(entity.uuid).measurement_image_unmasked)
        if not data:
            return None
        return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

    def _entity_region(self, entity, rgb, camera_info):
        """The entity's shape as a region of the camera image (sensor_msgs/RegionOfInterest), or None when it cannot be
        shown"""
        shape = getattr(entity, "shape", None)
        if shape is None or entity.pose is None:
            return None
        try:
            stamped = self.tf_buffer.lookup_transform(
                rgb.header.frame_id, entity.pose.header.frame_id, rgb.header.stamp, rospy.Duration(TF_TIMEOUT)
            )
        except Exception as e:  # noqa: B902 tf2 lookup, connectivity and extrapolation errors
            rospy.logwarn("VLM: no transform for the region of {}: {}".format(entity.uuid, e))
            return None
        to_camera = transform_to_kdl(stamped) * entity.pose.frame
        corners = []
        for corner in box_corners(shape.x_min, shape.x_max, shape.y_min, shape.y_max, shape.z_min, shape.z_max):
            point = to_camera * kdl.Vector(*corner)
            corners.append((point.x(), point.y(), point.z()))
        return project_box(corners, camera_info)

    def _unknown_description(self, attributes, failure):
        rospy.logwarn("VLM describe: {}".format(failure))
        return vlm.DescribeResult.unknown(attributes, failure)

    def _unknown_check(self, failure):
        rospy.logwarn("VLM check: {}".format(failure))
        return vlm.CheckResult.unknown(failure)


def _is_person(entity):
    """Whether ED made the entity a person (the people plugin types every person "person")"""
    return entity.etype == "person" or entity.is_a("person")


def _cost(completion):
    """The latency and profile of a request, for the log"""
    if completion is None:
        return ""
    return " ({:.1f} s, {})".format(completion.latency, completion.profile)


def _corners(subject_region):
    """A region as (x_min, y_min, x_max, y_max), for the log"""
    x, y = subject_region.x_offset, subject_region.y_offset
    return x, y, x + subject_region.width, y + subject_region.height

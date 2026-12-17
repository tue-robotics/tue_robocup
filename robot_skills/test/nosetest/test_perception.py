"""
Perception.get_rgb_image_and_info and get_rgb_depth_caminfo: the camera's images of one frame taken after the call
(never an older one: the head may have moved since), or nothing when none comes in time.
"""

import unittest

import mock
import rospy
from sensor_msgs.msg import CameraInfo, Image

from robot_skills.perception import Perception

NOW = rospy.Time(10)


def frame(seconds):
    """An image and its camera info stamped at this time"""
    image, info = Image(), CameraInfo()
    image.header.stamp = info.header.stamp = rospy.Time(seconds)
    return image, info


class TestRgbImageAndInfo(unittest.TestCase):
    def setUp(self):
        self.perception = Perception.__new__(Perception)  # without the ROS connections of the constructor
        self.perception._camera_base_ns = "hero/head_rgbd_sensor"
        self.frames = []
        synchronizer = mock.Mock()
        synchronizer.registerCallback.side_effect = lambda callback: [callback(*f) for f in self.frames]
        for target, mocked in [
            ("message_filters.Subscriber", mock.Mock()),
            ("message_filters.TimeSynchronizer", mock.Mock(return_value=synchronizer)),
            ("rospy.Time.now", mock.Mock(return_value=NOW)),
            ("rospy.logwarn", mock.Mock()),
        ]:
            patcher = mock.patch("robot_skills.perception." + target, mocked)  # fmt: skip
            setattr(self, target.split(".")[-1], patcher.start())
            self.addCleanup(patcher.stop)

    def test_the_first_image_taken_after_the_call(self):
        self.frames = [frame(9), frame(10), frame(11)]
        image, info = self.perception.get_rgb_image_and_info(timeout=0.01)
        self.assertEqual((rospy.Time(10), rospy.Time(10)), (image.header.stamp, info.header.stamp))
        topics = [call[0][0] for call in self.Subscriber.call_args_list]
        self.assertEqual(
            ["hero/head_rgbd_sensor/rgb/image_rect_color", "hero/head_rgbd_sensor/rgb/camera_info"], topics
        )
        self.assertEqual(2, self.Subscriber.return_value.unregister.call_count)

    def test_only_older_images_or_none_is_nothing(self):
        for frames in ([frame(9)], []):
            self.frames = frames
            self.assertEqual((None, None), self.perception.get_rgb_image_and_info(timeout=0.01))


def depth_frame(seconds):
    """A depth camera info, depth image and colour image stamped at this time, in the order they are subscribed"""
    info, depth, rgb = CameraInfo(), Image(), Image()
    info.header.stamp = depth.header.stamp = rgb.header.stamp = rospy.Time(seconds)
    return info, depth, rgb


class TestRgbDepthCaminfo(unittest.TestCase):
    """KNOWN_ISSUES #31: the colour, depth and camera info of one frame taken after the call, else nothing"""

    def setUp(self):
        self.perception = Perception.__new__(Perception)  # without the ROS connections of the constructor
        self.perception._camera_base_ns = "hero/head_rgbd_sensor"
        self.frames = []
        synchronizer = mock.Mock()
        synchronizer.registerCallback.side_effect = lambda callback: [callback(*f) for f in self.frames]
        for target, mocked in [
            ("message_filters.Subscriber", mock.Mock()),
            ("message_filters.ApproximateTimeSynchronizer", mock.Mock(return_value=synchronizer)),
            ("rospy.Time.now", mock.Mock(return_value=NOW)),
            ("rospy.logwarn", mock.Mock()),
            ("rospy.loginfo", mock.Mock()),
        ]:
            patcher = mock.patch("robot_skills.perception." + target, mocked)  # fmt: skip
            setattr(self, target.split(".")[-1], patcher.start())
            self.addCleanup(patcher.stop)

    def test_the_first_frame_taken_after_the_call(self):
        self.frames = [depth_frame(9), depth_frame(10.5)]
        rgb, depth, info = self.perception.get_rgb_depth_caminfo(timeout=0.01)
        self.assertEqual([rospy.Time(10.5)] * 3, [rgb.header.stamp, depth.header.stamp, info.header.stamp])
        self.assertEqual(3, self.Subscriber.return_value.unregister.call_count)
        self.assertEqual(0.1, self.ApproximateTimeSynchronizer.call_args[1]["slop"])  # one frame apart, not 10 s

    def test_a_frame_from_before_the_call_is_nothing(self):
        self.frames = [depth_frame(9)]
        self.assertEqual((None, None, None), self.perception.get_rgb_depth_caminfo(timeout=0.01))

    def test_without_a_new_frame_nothing_not_the_frame_of_the_call_before(self):
        self.frames = [depth_frame(10.5)]
        self.assertIsNotNone(self.perception.get_rgb_depth_caminfo(timeout=0.01)[0])
        self.frames = []
        self.assertEqual((None, None, None), self.perception.get_rgb_depth_caminfo(timeout=0.01))


class TestPersonAttributeSources(unittest.TestCase):
    def test_read_from_the_robots_skills_parameters_and_none_without(self):
        """A13: who judges each person attribute comes from the robot's skills.yaml (/<robot>/skills/...)"""
        from robot_skills.robot_part import RobotPart

        for params, expected in [({"/hero/skills/person_attribute_sources": {"garment": "vlm"}}, {"garment": "vlm"}),
                                 ({}, {})]:  # fmt: skip
            with mock.patch(
                "rospy.get_param", side_effect=lambda name, default=None: params.get(name, default)
            ), mock.patch.object(RobotPart, "create_service_client"), mock.patch.object(RobotPart, "create_subscriber"):
                perception = Perception("hero", mock.Mock(), "/hero/rgb/image_raw", "/hero/projection")
            self.assertEqual(expected, perception.person_attribute_sources)


if __name__ == "__main__":
    unittest.main()

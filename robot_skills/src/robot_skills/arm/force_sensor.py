from __future__ import absolute_import

import PyKDL as kdl
import rospy
from geometry_msgs.msg import WrenchStamped
from numpy import array as np_array
from numpy.linalg import norm as np_norm

# TU/e Robotics
from robot_skills.robot_part import RobotPart
from robot_skills.util.exceptions import TimeOutException


class ForceSensor(RobotPart):
    def __init__(self, robot_name, tf_buffer, topic, force_norm_threshold=2.5):
        """
        Class for conveniently using a force sensor

        :param robot_name: Which robot is this part of?
        :param tf_buffer: tf2_ros.Buffer for use in RobotPart
        :param topic: Topic to use for WrenchStamped measurement
        :param force_norm_threshold: Edge up if norm exceeds this value [N] (defaults to 2.5N)
        """
        super(ForceSensor, self).__init__(robot_name=robot_name, tf_buffer=tf_buffer)
        self._topic = topic

        self._calibrated_msg = None
        self._edge_up = False
        self._force_norm_threshold = force_norm_threshold

    def _wrench_callback(self, msg):
        # type: (WrenchStamped) -> None
        """
        Process a WrenchStamped-message to determine if the norm(force) goes over the limit

        :param msg: WrenchStamped to see if it goes over self.force_norm_threshold
        :return: None but sets self.edge_up
        """
        def _detect_edge_up(calibrated_msg, msg):
            """
            Determine if the difference between calibrated_msg and msg is larger than self._force_norm_threshold

            :param calibrated_msg: Reference message
            :param msg: Comparision message, to be compared with the reference message
            :return: bool if the difference is larger than the threshold.
            """
            def _norm(v):
                return np_norm(np_array([v.x, v.y, v.z]))

            calibrated_force_norm = _norm(calibrated_msg.wrench.force)
            force_norm = _norm(msg.wrench.force)

            rospy.logdebug("Force norm: %.2f", force_norm - calibrated_force_norm)

            return abs(force_norm - calibrated_force_norm) > self._force_norm_threshold

        if self._calibrated_msg is None:
            self._calibrated_msg = msg
        else:
            self._edge_up = _detect_edge_up(self._calibrated_msg, msg)

    def _readings(self, samples, timeout):
        """Up to `samples` WrenchStamped messages of the sensor, waiting at most `timeout` seconds"""
        readings = []

        def collect(msg):
            if len(readings) < samples:
                readings.append(msg)

        subscriber = rospy.Subscriber(self._topic, WrenchStamped, collect, queue_size=samples)
        end_time = rospy.Time.now() + rospy.Duration.from_sec(timeout)
        while not rospy.is_shutdown() and len(readings) < samples and rospy.Time.now() < end_time:
            rospy.sleep(0.02)
        subscriber.unregister()
        if not readings:
            rospy.logwarn("No reading of the force sensor on {} within {} s".format(self._topic, timeout))
        return readings

    def measure_force(self, samples=10, timeout=2.0):
        """
        The force the sensor measures now, averaged over a few readings against noise, in the sensor's own frame.

        Example: HERO's wrist, empty gripper -> array([0.4, -0.2, 7.9]) (the gripper's own weight and the sensor's
        offset); the same pose holding an apple of 100 g differs by about 1 N.

        :param samples: number of readings to average
        :param timeout: seconds to wait for them
        :return: numpy array (x, y, z) in newton in the sensor frame, or None when no reading came within the timeout
        """
        readings = self._readings(samples, timeout)
        if not readings:
            return None
        return np_array([[r.wrench.force.x, r.wrench.force.y, r.wrench.force.z] for r in readings]).mean(axis=0)

    def measure_force_in(self, frame, tf_buffer, samples=10, timeout=2.0):
        """
        The force the sensor measures now, averaged, expressed in another frame, such as the robot's base. Readings
        taken with the hand in different orientations can then be compared: the weight of the hand itself points the
        same way (down) in the base frame, while in the sensor frame it turns with the hand.

        Example: the empty hand held level, then tilted: in the sensor frame the readings differ by several newton, in
        the base frame they are the same; an apple of 100 g adds about 1 N downwards in the base frame.

        :param frame: frame id to express the force in, e.g. the robot's base_link_frame
        :param tf_buffer: tf2_ros.Buffer
        :param samples: number of readings to average
        :param timeout: seconds to wait for them
        :return: numpy array (x, y, z) in newton in `frame`, or None when there is no reading or no transform
        """
        readings = self._readings(samples, timeout)
        if not readings:
            return None
        force = np_array([[r.wrench.force.x, r.wrench.force.y, r.wrench.force.z] for r in readings]).mean(axis=0)
        try:
            rotation = tf_buffer.lookup_transform(frame, readings[-1].header.frame_id, rospy.Time(0),
                                                  rospy.Duration(1.0)).transform.rotation
        except Exception as e:
            rospy.logwarn("No transform from the force sensor's frame to {}: {}".format(frame, e))
            return None
        turned = kdl.Rotation.Quaternion(rotation.x, rotation.y, rotation.z, rotation.w) * kdl.Vector(*force)
        return np_array([turned.x(), turned.y(), turned.z()])

    def wait_for_edge_up(self, timeout=10.0):
        """
        Returns if an edge up event is detected. Will raise a TimeOutException if no edge up is detected within timeout.

        :param timeout: Edge up wait patience
        """
        self._edge_up = False
        self._calibrated_msg = None
        subscriber = rospy.Subscriber(self._topic, WrenchStamped, self._wrench_callback, queue_size=1)

        end_time = rospy.Time.now() + rospy.Duration.from_sec(timeout)
        while not rospy.is_shutdown() and not self._edge_up:
            if rospy.Time.now() > end_time:
                raise TimeOutException("Force sensor edge up detection timeout of {} exceeded".format(timeout))
            rospy.Rate(10).sleep()
        subscriber.unregister()
        rospy.loginfo("Edge up detected!")

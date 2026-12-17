from __future__ import absolute_import

# ROS
import rospy
import smach

from pykdl_ros import VectorStamped


class RiseForHMI(smach.State):
    """
    State to pose the robot for conversations

    :var robot: Robot to execute state with
    """
    def __init__(self, robot):
        smach.State.__init__(self, outcomes=['succeeded', 'failed'])
        self._robot = robot

    def execute(self, userdata=None):
        # Get position to look at. Transform the position to map frame since taking the hmi pose may move base link
        goal = VectorStamped.from_xyz(1.0, 0.0, 1.6, rospy.Time.now(), self._robot.base_link_frame)
        tf_goal = self._robot.tf_buffer.transform(goal, 'map', timeout=rospy.Duration(1.0))

        self._robot.move_to_hmi_pose()

        self._robot.head.look_at_point(tf_goal)
        self._robot.head.wait_for_motion_done()
        return "succeeded"


from __future__ import print_function

from robot_skills import api, base, ears, ebutton, head, lights, perception, robot, sound_source_localisation, speech, \
    topological_planner, torso, world_model_ed
from robot_skills.arm import arms, gripper, handover_detector
from robot_skills.simulation import is_sim_mode, SimEButton


class Amigo(robot.Robot):
    """
    Amigo
    """
    def __init__(self, connection_timeout=robot.DEFAULT_CONNECTION_TIMEOUT):
        """
        Constructor

        :param connection_timeout: timeout to wait for ROS connections
        :type connection_timeout: Optional[float]
        """
        super(Amigo, self).__init__(robot_name="amigo", connection_timeout=connection_timeout)

        self.add_body_part('base', base.Base(self.robot_name, self.tf_buffer))
        self.add_body_part('torso', torso.Torso(self.robot_name, self.tf_buffer, self.get_joint_states))

        # construct left arm
        left_arm = arms.Arm(self.robot_name, self.tf_buffer, self.get_joint_states, "arm_left")
        left_arm.add_part('gripper', gripper.ParrallelGripper(self.robot_name, self.tf_buffer, 'gripper_left'))
        left_arm.add_part('handover_detector',
                          handover_detector.HandoverDetector(self.robot_name, self.tf_buffer, 'handoverdetector_left'))
        self.add_arm_part('leftArm', left_arm)

        # construct right arm
        right_arm = arms.Arm(self.robot_name, self.tf_buffer, self.get_joint_states, "arm_right")
        right_arm.add_part('gripper', gripper.ParrallelGripper(self.robot_name, self.tf_buffer, 'gripper_right'))
        right_arm.add_part('handover_detector',
                           handover_detector.HandoverDetector(self.robot_name, self.tf_buffer, 'handoverdetector_right'))
        self.add_arm_part('rightArm', right_arm)

        self.add_body_part('head', head.Head(self.robot_name, self.tf_buffer))
        self.add_body_part('perception', perception.Perception(self.robot_name, self.tf_buffer))
        self.add_body_part('ssl', sound_source_localisation.SSL(self.robot_name, self.tf_buffer))

        # Human Robot Interaction
        self.add_body_part('lights', lights.TueLights(self.robot_name, self.tf_buffer))
        self.add_body_part('speech', speech.Speech(self.robot_name, self.tf_buffer,
                                                   lambda: self.lights.set_color_rgba_msg(lights.SPEAKING),
                                                   lambda: self.lights.set_color_rgba_msg(lights.RESET)))
        self.add_body_part('hmi', api.Api(self.robot_name, self.tf_buffer,
                                          lambda: self.lights.set_color_rgba_msg(lights.LISTENING),
                                          lambda: self.lights.set_color_rgba_msg(lights.RESET)))
        self.add_body_part('ears', ears.Ears(self.robot_name, self.tf_buffer,
                                             lambda: self.lights.set_color_rgba_msg(lights.LISTENING),
                                             lambda: self.lights.set_color_rgba_msg(lights.RESET)))

        ebutton_class = SimEButton if is_sim_mode() else ebutton.EButton
        self.add_body_part('ebutton', ebutton_class(self.robot_name, self.tf_buffer))

        # Reasoning/world modeling
        self.add_body_part('ed', world_model_ed.ED(self.robot_name, self.tf_buffer))

        # Action planning
        self.add_body_part(
            'topological_planner', topological_planner.TopologicalPlanner(self.robot_name, self.tf_buffer)
        )

        self.configure()

    def move_to_inspect_pose(self, inspection_position):
        """
        Raises AMIGO's spindle so its head is at a good height to look at a point, and waits until it is there.

        A table top of 0.76 m wants the spindle at 0.35 m; the spindle stays between 0.15 m (not to crush the arms)
        and its upper limit. Example: a shelf at 0.9 m puts the spindle at 0.49 m (or its upper limit, when lower)

        :param inspection_position: kdl.Vector in map: the point to look at
        :return: True
        """
        spindle_target = max(0.15, min(inspection_position.z() - 0.41, self.torso.upper_limit[0]))
        # noinspection PyProtectedMember
        self.torso._send_goal([spindle_target], timeout=0)
        self.torso.wait_for_motion_done()
        return True

    def move_to_pregrasp_pose(self, arm, grasp_target):
        """
        This poses the robot for an inspect.

        :param arm: PublicArm with an available joint_trajectory 'prepare_grasp' to use for grasping the target
        :param grasp_target: kdl.Frame with the pose of the entity to be grasped.
        :return: boolean, false if something went wrong.
        """
        arm.send_joint_trajectory('prepare_grasp', timeout=0)
        return True

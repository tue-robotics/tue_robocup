"""
Module contains states to guide an operator to a designated location.
"""
from __future__ import absolute_import
import math

# ROS
import rospy
import smach
import PyKDL as kdl
from pykdl_ros import VectorStamped

# Robot skills
from ..util.designators import EdEntityDesignator
from . import navigation
from .constraint_functions import symbolic_constraint, look_at_constraint, combine_constraints


def _detect_operator_behind_robot(robot, distance=1.0, radius=0.5):
    # type: (Robot, float, float) -> bool
    """
    Checks if a person is within <radius> of the position <distance> behind the <robot>

    :param robot: (Robot) api object
    :param distance: (float) follow distance
    :param radius: (float) radius around the position at <distance> behind the robot
    :return: (bool) whether an operator was detected
    """
    image_data = robot.perception.get_rgb_depth_caminfo()
    success, found_people_ids = robot.ed.detect_people(*image_data)
    found_people = [robot.ed.get_entity(id_) for id_ in found_people_ids]

    rospy.loginfo("Found {} people: {}".format(len(found_people), found_people))
    found_people = [p for p in found_people if p]
    rospy.loginfo("{} people remaining after None-check".format(len(found_people)))

    # Assume the operator is a set distance behind the robot
    base_pose = robot.base.get_location()
    expected_person_pos = base_pose.frame * kdl.Vector(-distance, 0.0, 0.0)

    rospy.loginfo("\n\tBase pos, expected person pos: {}, {}".format(base_pose.frame.p, expected_person_pos))
    for person in found_people:
        rospy.loginfo("\n\tPerson at {}, distance: {} (radius = {})".format(
            person.pose.frame.p,
            (person.pose.frame.p - expected_person_pos).Norm(),
            radius
        ))
        if (person.pose.frame.p - expected_person_pos).Norm() < radius:
            return True
    return False


class TourGuide(object):
    def __init__(self, robot, x_threshold=0.75, y_threshold=1.5):
        # type: (Robot, float, float) -> ()
        """
        # Class to describe furniture near the robot.

        :param robot: (Robot) api object
        :param x_threshold: (float) threshold determining when a piece of furniture is close enough to be described [m]
        :param y_threshold: (float) threshold determining when a piece of furniture is close enough to be described [m]
        """
        self._robot = robot

        # Properties
        self._x_threshold = x_threshold
        self._y_threshold = y_threshold

        # State
        self._furniture_entities = []
        self._room_entities = []
        self._furniture_entities_room = {}  # map room entities to furniture entities
        self._passed_room_ids = []  # Will contain the ids of the rooms that are passed
        self._passed_furniture_ids = []  # Will contain the ids of the furniture that is passed

        self.initialize()

    def describe_near_objects(self):
        # type: () -> string
        """
        Describes near objects based on the robots current position
        :return: A description of the robots surroundings
        :rtype: string
        """
        position = self._robot.base.get_location()

        try:
            room = self.get_room(position.frame.p)
        except RuntimeError as e:
            rospy.logwarn(e)
            return ""

        if room.uuid not in self._passed_room_ids:
            self._passed_room_ids.append(room.uuid)
            rospy.logdebug("describe entering room: {}.\t passed rooms is now {}".format(room.uuid, self._passed_room_ids))
            return "We are now in the {}".format(room.uuid)

        # not entering a new room, checking furniture
        furniture_objects = self._furniture_entities_room[room]  # Furniture objects in our current room
        for entity in furniture_objects:  # type: Entity
            # Check if in passed ids
            if entity.uuid in self._passed_furniture_ids:
                continue

            # Compute the pose of the entity w.r.t. the 'path'
            entity_relative_pose = position.frame.Inverse() * entity.pose.frame

            # Check the distance
            if abs(entity_relative_pose.p.x()) < self._x_threshold and \
                    abs(entity_relative_pose.p.y()) < self._y_threshold:
                self._passed_furniture_ids.append(entity.uuid)
                side = "left" if entity_relative_pose.p.y() >= 0.0 else "right"
                rospy.logdebug(
                    "describe passing entity: {}.\t passed entities is now {}".format(entity.uuid,
                                                                                      self._passed_furniture_ids))
                return "On our {} you can see the {}".format(side, entity.uuid)

        # no furniture passed, nothing of interest
        return ""

    def initialize(self):
        entities = self._robot.ed.get_entities()
        self._furniture_entities = [entity for entity in entities if entity.is_a("furniture")]
        self._room_entities = [room for room in entities if room.etype == "room"]

        # Match the furniture entities to rooms
        self._furniture_entities_room = {room: [] for room in self._room_entities}
        for item in self._furniture_entities:  # type: Entity
            try:
                room = self.get_room(item._pose.p)
            except RuntimeError:
                rospy.logwarn("{} ({}) not in any room".format(item.uuid, item._pose.p))
                continue
            self._furniture_entities_room[room].append(item)
            rospy.logdebug("{} ({}) is in the {}".format(item.uuid, item._pose.p, room.uuid))

        self._passed_room_ids = []  # Will contain the ids of the rooms that are passed
        self._passed_furniture_ids = []  # Will contain the ids of the furniture that is passed

        # get initial room
        position = self._robot.base.get_location()
        try:
            room = self.get_room(position.frame.p)
            self._passed_room_ids.append(room.uuid)
        except RuntimeError:
            rospy.logwarn("position ({}) not in any room".format(position.frame.p))

        # get initial entities
        r = math.hypot(self._x_threshold, self._y_threshold)
        close_entities = self._robot.ed.get_entities(center_point=VectorStamped.from_framestamped(position), radius=r)
        close_furniture_entities = [entity for entity in close_entities if entity.is_a("furniture")]
        for entity in close_furniture_entities:
            self._passed_furniture_ids.append(entity.uuid)
        rospy.loginfo("TourGuide: passed rooms: {}.\t passed entities {}"
                      .format(self._passed_room_ids, self._passed_furniture_ids))

    def reset(self):
        """
        Resets the passed room ids and the passed furniture ids
        """
        self._passed_room_ids = []  # Will contain the ids of the rooms that are passed
        self._passed_furniture_ids = []  # Will contain the ids of the furniture that is passed

    def get_room(self, position):
        # type: (kdl.Vector) -> Entity
        """
        Checks if the given position is in one of the provided rooms

        :param position: position to check. N.B.: it is assumed this is w.r.t. the same frame as the room entities
        :type position: kdl.Vector
        :return: room entity
        :rtype: Entity
        :raises: (RuntimeError)
        """
        for room in self._room_entities:
            if room.in_volume(VectorStamped(position, room.last_update_time, "map"), "in"):
                return room
        raise RuntimeError("Position {} is not in any room".format(position))


class ExecutePlanGuidance(smach.State):
    """
    Similar to the "executePlan" smach state. The only difference is that after driving for x meters, "check for
    operator" is returned.
    """
    def __init__(self, robot, operator_distance=1.0, operator_radius=0.5, describe_near_objects=True,
                 max_dropped_goals=3):
        # type: (Robot, float, float, bool, int) -> None
        """
        :param robot: (Robot) robot api object
        :param operator_distance: (float) check for the operator to be within this range of the robot
        :param operator_radius: (float) from the point behind the robot defined by `distance`, the person must be within
            this radius
        :param describe_near_objects: (bool) If true robot will describe near objects while guiding
        :param max_dropped_goals: (int) goals dropped in a row while guiding (cancelled elsewhere) before giving up
        """
        smach.State.__init__(self, outcomes=["arrived", "blocked", "dropped", "aborted", "preempted", "lost_operator"])
        self.robot = robot
        self.max_dropped_goals = max_dropped_goals
        self.dropped_goals_in_a_row = 0
        self._distance_threshold = 1.0  # Only check if the operator is there once we've driven for this distance
        self._operator_distance = operator_distance  # Operator is expected to follow the robot around this distance
        self._operator_radius = operator_radius  # Operator is expected to be within this radius around the position
        self.describe_near_objects = describe_near_objects
        # defined by the follow distance
        self._tourguide = TourGuide(robot)

    def execute(self, userdata=None):

        # Look backwards to have the operator in view
        self.robot.head.look_at_point(VectorStamped.from_xyz(-1.0, -0.1, 1.75, stamp=rospy.Time.now(), frame_id=self.robot.base_link_frame))

        rospy.sleep(1)  # Allow robot to drive a bit before speaking
        self.robot.speech.speak("Keep looking at me while you follow me", block=True)

        rate = rospy.Rate(10.0)  # Loop at 10 Hz
        distance = 0.0
        old_position = self._get_base_position()
        while not rospy.is_shutdown():

            if self.preempt_requested():
                self.robot.base.local_planner.cancelCurrentPlan()
                rospy.loginfo("execute: preempt_requested")
                return "preempted"

            status = self.robot.base.local_planner.getStatus()

            if status == "arrived":
                return "arrived"
            elif status == "aborted":  # the local planner gave up without arriving
                return "aborted"
            elif status == "idle":  # the goal was cancelled elsewhere while guiding: plan again
                self.dropped_goals_in_a_row += 1
                if self.dropped_goals_in_a_row > self.max_dropped_goals:
                    rospy.logwarn("Guidance: the goal was dropped too often in a row: giving up")
                    return "aborted"
                rospy.logwarn("Guidance: the goal was dropped while driving: planning again")
                return "dropped"
            elif status == "controlling":
                self.dropped_goals_in_a_row = 0
            elif status == "blocked":
                return "blocked"

            new_position = self._get_base_position()
            distance += (new_position - old_position).Norm()
            old_position = new_position
            if distance > self._distance_threshold:
                rospy.logdebug(
                    "Distance {} exceeds threshold {}, check for operator".format(distance, self._distance_threshold))
                if self._operator_distance < 0 or self._check_operator():
                    distance = 0.0
                    rospy.loginfo("Found operator, continuing following plan")
                else:
                    rospy.loginfo("Lost operator while guiding, cancelling plan")
                    self.robot.base.local_planner.cancelCurrentPlan()
                    return "lost_operator"

            # Only describe objects if desired
            if self.describe_near_objects:
                sentence = self._tourguide.describe_near_objects()
                if sentence != "":
                    self.robot.speech.speak(sentence)

            rate.sleep()

    def reset_tourguide(self):
        """
        Resets the internal state of the tourguide so that all operators get complete information if this guide state
        is used more than once.
        """
        self._tourguide.reset()

    def _check_operator(self):
        """
        Checks if the operator is still sufficiently close

        :return: (bool)
        """
        # ToDo: make robust (use time stamp?)
        return _detect_operator_behind_robot(self.robot, self._operator_distance, self._operator_radius)

    def _get_base_position(self):
        # type: () -> kdl.Vector
        """
        Gets the base position as a kdl Vector

        :return: (kdl Vector) with current base position
        """
        frame_stamped = self.robot.base.get_location()
        return frame_stamped.frame.p


class WaitForOperator(smach.State):
    def __init__(self, robot, timeout=10.0, distance=1.0, radius=0.5):
        # type: (Robot, float, float, float) -> None
        """
        Smach state to check if the operator is still following the robot.

        :param robot: (Robot) robot api object
        :param timeout: (float) if the operator has not been detected for this period, "is_lost" will be returned
        :param distance: (float) check for the operator to be within this range of the robot [m]
        :param radius: (float) from the point behind the robot defined by `distance`, the person must be within this
            radius [m]
        """
        smach.State.__init__(self, outcomes=["is_following", "is_lost", "preempted"])
        self._robot = robot
        self._timeout = timeout
        self._distance = distance
        self._radius = radius

    def execute(self, ud):

        self._robot.speech.speak("It seems that we have lost each other. Please stand one meter behind me.")

        rate = rospy.Rate(2.0)
        t_start = rospy.Time.now()
        while not rospy.is_shutdown():

            # Check if the operator is there
            if _detect_operator_behind_robot(self._robot, self._distance, self._radius):
                self._robot.speech.speak("There you are", block=False)
                return "is_following"

            # Check timeout
            if (rospy.Time.now() - t_start).to_sec() > self._timeout:
                rospy.loginfo("Guide - Wait for operator: timeout {} exceeded".format(self._timeout))
                return "is_lost"

            rate.sleep()

        return "preempted"


class Guide(smach.StateMachine):
    def __init__(self, robot, constraint_function, operator_distance=1.0, operator_radius=0.5,
                 describe_near_objects=True):
        # type: (Robot, function, float, float, bool) -> None
        """
        Base Smach state to guide an operator to a designated position

        :param robot: (Robot) robot api object
        :param operator_distance: (float) check for the operator to be within this range of the robot
        :param operator_radius: (float) from the point behind the robot defined by `distance`, the person must be within this radius
        :param describe_near_objects: (bool) If true robot will describe near objects while guiding
        """
        smach.StateMachine.__init__(
            self, outcomes=["arrived", "unreachable", "goal_not_defined", "lost_operator", "preempted"])
        self.robot = robot
        self.operator_distance = operator_distance
        self.operator_radius = operator_radius
        self.describe_near_objects = describe_near_objects
        self.execute_plan = ExecutePlanGuidance(robot=self.robot,
                                                operator_distance=self.operator_distance,
                                                operator_radius=self.operator_radius,
                                                describe_near_objects=self.describe_near_objects)

        with self:
            @smach.cb_interface(outcomes=["done"])
            def _look_behind(userdata=None):
                """
                Look behind the robot so that the operator can be detected
                 """
                self.robot.head.look_at_point(VectorStamped.from_xyz(-1.0, -0.1, 1.75, stamp=rospy.Time.now(),
                                                                     frame_id=self.robot.base_link_frame))
                rospy.sleep(3.0)
                return "done"

            smach.StateMachine.add("LOOK_BEHIND", smach.CBState(_look_behind),
                                   transitions={"done": "RESET_MENTIONED_ENTITIES"})

            @smach.cb_interface(outcomes=["done"])
            def _reset_mentioned_entities(userdata=None):
                """
                Resets the entities that have been mentioned so that the robot will mention all entities to all
                 operators
                 """
                self.execute_plan.reset_tourguide()
                return "done"

            smach.StateMachine.add("RESET_MENTIONED_ENTITIES",
                                   smach.CBState(_reset_mentioned_entities),
                                   transitions={"done": "GET_AND_SET_PLAN"})

            smach.StateMachine.add("GET_AND_SET_PLAN", navigation.getPlan(self.robot, constraint_function),
                                   transitions={"unreachable": "unreachable",
                                                "goal_not_defined": "goal_not_defined",
                                                "goal_ok": "MONITOR_PLAN"})

            smach.StateMachine.add("MONITOR_PLAN", self.execute_plan,
                                   transitions={"arrived": "arrived",
                                                "blocked": "PLAN_BLOCKED",
                                                "dropped": "GET_AND_SET_PLAN",
                                                "aborted": "unreachable",
                                                "preempted": "preempted",
                                                "lost_operator": "WAIT_FOR_OPERATOR"})

            smach.StateMachine.add("WAIT_FOR_OPERATOR",
                                   WaitForOperator(robot=self.robot,
                                                   distance=self.operator_distance,
                                                   radius=self.operator_radius),
                                   transitions={"is_following": "GET_AND_SET_PLAN",
                                                "is_lost": "lost_operator"})

            self._plan_blocked = navigation.planBlocked(self.robot)
            smach.StateMachine.add("PLAN_BLOCKED", self._plan_blocked,
                                   transitions={"blocked": "GET_AND_SET_PLAN",
                                                "free": "MONITOR_PLAN",
                                                "unreachable": "unreachable"})

    def execute(self, parent_ud=smach.UserData()):
        """Guide to the goal; the counts of new plans and of dropped goals start at zero for every guidance"""
        self._plan_blocked.reset()
        self.execute_plan.dropped_goals_in_a_row = 0
        return smach.StateMachine.execute(self, parent_ud)


class GuideToSymbolic(Guide):
    """
    Guidance class to navigate to a semantically annotated goal, e.g., in front of the dinner table.
    """
    def __init__(self, robot, entity_designator_area_name_map, entity_lookat_designator, operator_distance=1.0,
                 operator_radius=0.5, describe_near_objects=True):
        # type: (Robot, dict, EdEntityDesignator, float, float, bool) -> None
        """
        Constructor

        :param robot: robot object
        :param entity_designator_area_name_map: dictionary mapping EdEntityDesignators to a string or designator
            resolving to a string, representing the area, e.g., entity_designator_area_name_map[<EdEntity>] = 'in_front_of'.
        :param entity_lookat_designator: EdEntityDesignator defining the entity the robot should look at. This is used
            to compute the orientation constraint.
        :param operator_distance: (float) check for the operator to be within this range of the robot [m]
        :param operator_radius: (float) from the point behind the robot defined by `distance`, the person must be within
            this radius [m]
        :param describe_near_objects: (bool) If true robot will describe near objects while guiding
        """
        constr_fun = lambda: combine_constraints(
            [lambda: symbolic_constraint(robot, entity_designator_area_name_map),
             lambda: look_at_constraint(entity_lookat_designator)]
        )
        super(GuideToSymbolic, self).__init__(robot=robot,
                                              constraint_function=constr_fun,
                                              operator_distance=operator_distance,
                                              operator_radius=operator_radius,
                                              describe_near_objects=describe_near_objects)

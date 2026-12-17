from __future__ import absolute_import, print_function

# System
import math
import sys
import numpy as np

# ROS
import geometry_msgs
import rospy
import smach

from pykdl_ros import VectorStamped

# TU/e Robotics
from ..navigation.navigate_to_waypoint import NavigateToWaypoint
from ..navigation.navigate_to_symbolic import NavigateToRoom
from robot_skills.util.deadline import Deadline

from ..util.designators import check_type, EntityByIdDesignator, is_writeable
from .find_people_in_room import FindFirstPerson, PeopleSearchReport


class FindPerson(smach.State):
    """
    Smach state to find a person. The robot looks around and tries to recognize all faces in view.
    """

    def __init__(self, robot, person_label='operator', search_timeout=60, look_distance=3.0, probability_threshold=1.5,
                 discard_other_labels=True, found_entity_designator=None, room=None, speak_when_found=True,
                 look_range=(np.pi/2, -np.pi/2), look_steps=8, search_report_designator=None,
                 deadline_designator=None):
        """
        Initialization method

        :param robot: robot api object
        :param person_label: (str) person label or a designator resolving to a str
        :param search_timeout: (float) seconds the robot waits for the person to appear (it looks around until then)
        :param look_distance: (float) robot only considers laser entities within this radius
        :param discard_other_labels: (bool) whether or not to discard recognitions based on the label
        :param room: has to be the id of a room type in the knowledge (f.e. bedroom)
        :param speak_when_found: bool indicating whether or not the robot should speak upon finding a person
        :param look_range: from what to what head angle should the robot search (defaults to -90 to +90 deg)
        :param look_steps: How many steps does it take in that range (default = 8)
        :param search_report_designator: (default: None) writeable designator of a PeopleSearchReport (see FindPeople),
            written at the end: the person found, or nobody, out_of_time when the deadline ended the wait
        :param deadline_designator: (default: None) designator of the robot_skills.util.deadline.Deadline by which the
            search must end, read when it starts (see FindPeople): when it comes before search_timeout, the search is
            out of time (37z); None: only search_timeout
        """
        smach.State.__init__(self, outcomes=['found', 'failed'])

        self._robot = robot

        check_type(person_label, str)
        self._person_label = person_label

        self._search_timeout = search_timeout
        self._look_distance = look_distance
        self._face_pos_pub = rospy.Publisher(
            '/%s/find_person/person_detected_face' % robot.robot_name,
            geometry_msgs.msg.PointStamped, queue_size=10)
        self._probability_threshold = probability_threshold
        self._discard_other_labels = discard_other_labels

        if found_entity_designator:
            is_writeable(found_entity_designator)
        self._found_entity_designator = found_entity_designator

        self._room = room

        self._look_angles = np.linspace(look_range[0], look_range[1], look_steps)

        self.speak_when_found = speak_when_found
        if search_report_designator:
            is_writeable(search_report_designator)
        self._search_report_designator = search_report_designator
        self._deadline_designator = deadline_designator

    def _report(self, people, out_of_time=False):
        """Write the search report, when asked: the people found ([(entity, [])]: no attributes), out of time"""
        if self._search_report_designator:
            self._search_report_designator.write(PeopleSearchReport(people, [], out_of_time))

    def execute(self, userdata=None):
        person_label = self._person_label.resolve() if hasattr(self._person_label, 'resolve') else self._person_label

        rospy.loginfo("Trying to find {}".format(person_label))
        self._robot.head.look_at_standing_person()
        self._robot.speech.speak("{}, please look at me while I am looking for you".format(person_label),
                                 block=False)
        callers = self._deadline_designator.resolve() if self._deadline_designator else None
        deadline = Deadline.in_seconds(self._search_timeout).or_sooner(callers)

        look_distance = 2.0  # magic number 4
        head_goals = [VectorStamped.from_xyz(x=look_distance * math.cos(angle), y=look_distance * math.sin(angle),
                                             z=1.3, stamp=rospy.Time.now(), frame_id=self._robot.base_link_frame)
                      for angle in self._look_angles]

        i = 0

        rate = rospy.Rate(2)
        while not deadline.passed() and not rospy.is_shutdown():
            if self.preempt_requested():
                self._report([])
                return 'failed'

            self._robot.head.look_at_point(head_goals[i])
            i += 1
            if i == len(head_goals):
                i = 0
            self._robot.head.wait_for_motion_done()

            self._image_data = self._robot.perception.get_rgb_depth_caminfo()
            if all(message is not None for message in self._image_data):  # (None, None, None) when none came
                success, found_people_ids = self._robot.ed.detect_people(*self._image_data)
            else:
                rospy.logwarn("Could not get_rgb_depth_caminfo")
                success, found_people_ids = False, []
            found_people = [self._robot.ed.get_entity(id) for id in found_people_ids]

            rospy.loginfo("Found {} people: {}".format(len(found_people), found_people))
            found_people = [p for p in found_people if p]
            rospy.loginfo("{} people remaining after None-check".format(len(found_people)))

            if not found_people:
                rospy.logwarn("Could not find any person")
                rate.sleep()
                continue

            found_names = {person.uuid: person for person in found_people}

            found_person = None

            if self._discard_other_labels:
                found_person = found_names.get(person_label, None)
            else:
                # find which of those is closest
                robot_pose = self._robot.base.get_location()
                found_person = min(found_people, key=lambda person: (person.pose.frame.p - robot_pose.frame.p).Norm())

            if self._room:
                room_entity = self._robot.ed.get_entity(uuid=self._room)
                if room_entity is not None:
                    if not room_entity.in_volume(VectorStamped.from_framestamped(found_person.pose), 'in', padding=-0.1):
                        # If the person is not in the room we are looking for, ignore the person
                        rospy.loginfo("We found a person '{}' but was not in desired room '{}' so ignoring that person"
                                      .format(found_person.uuid, room_entity.uuid))
                        found_person = None
                else:
                    rospy.loginfo(f"Room entity not found for {id=}, not applying room filter")

            if found_person:
                rospy.loginfo("I found {} who I assume is {} at {}".format(found_person.uuid, person_label,
                                                                           VectorStamped.from_framestamped(found_person.pose),
                                                                           block=False))
                if self.speak_when_found:
                    self._robot.speech.speak("I think I found {}.".format(person_label, block=False))
                self._robot.head.close()

                if self._found_entity_designator:
                    self._found_entity_designator.write(found_person)
                self._report([(found_person, [])])
                return 'found'
            else:
                rospy.logwarn("Could not find {}".format(person_label))
                rate.sleep()

        # the wait ended: out of time when the caller's deadline ended it (37z), else nobody came in the wait
        self._report([], out_of_time=callers is not None and callers.passed())
        self._robot.head.close()
        rospy.sleep(2.0)
        return 'failed'


class _DecideNavigateState(smach.State):
    """ Helper state to decide whether to use a NavigateToWaypoint or a NavigateToRoom state
    """
    def __init__(self, robot, waypoint_designator, room_designator):
        """
        Initialize method

        :param robot: Robot API object
        :param waypoint_designator: EdEntityDesignator that should resolve to a waypoint
        :param room_designator: EdEntityDesignator that should resolve to the room in which the waypoint is located
        """
        smach.State.__init__(self, outcomes=["waypoint", "room", "none"])
        self._robot = robot
        self._waypoint_designator = waypoint_designator
        self._room_designator = room_designator

    def execute(self, ud):

        # First: see if the waypoint exists
        entity = self._waypoint_designator.resolve()
        if entity:
            return "waypoint"

        # If not: try the room
        entity = self._room_designator.resolve()
        if entity:
            return "room"

        return "none"


class FindPersonInRoom(smach.StateMachine):
    """
    Uses NavigateToWaypoint or NavigateToRoom and subsequently tries to find a person in that room.

    Outcomes: found; not_found: it looked and found nobody who fits; unreachable: it could not get to the room (the
    drive failed, or the room or its waypoint is not known), so it did not look (honest results, 37t).
    """

    def __init__(self, robot, area, name, discard_other_labels=True, found_entity_designator=None,
                 look_range=(-np.pi/2, np.pi/2), look_steps=8, attributes=None, search_report_designator=None,
                 deadline_designator=None, search_timeout=60):
        """
        Constructor

        :param robot: robot object
        :param area: (str) if a waypoint "<area>_waypoint" is present in the world model, the robot will navigate
            to this waypoint. Else, it will navigate to the room called "<area>"
        :param name: (str) Name of the person to look for
        :param discard_other_labels: (bool) Whether or not to discard faces based on label
        :param found_entity_designator: (Designator) A designator that will resolve to the found object
        :param attributes: (dict) attributes of the person to look for instead of a name, e.g. {'gesture': 'waving'}:
            the robot then takes the nearest person in the room who fits them (see FindFirstPerson)
        :param search_report_designator: (Designator) written with the search's PeopleSearchReport (see FindPeople):
            the people found with what could not be checked of them, what failed in the perception, out of time
        :param deadline_designator: (Designator) the robot_skills.util.deadline.Deadline by which the search must end
            (see FindPeople, FindPerson)
        :param search_timeout: (float) with attributes: seconds the search may take at most (see FindPeople); inf to
            leave it to the deadline (37z). By name, the robot waits FindPerson's own time for the person to appear
        """
        smach.StateMachine.__init__(self, outcomes=["found", "not_found", "unreachable"])

        waypoint_designator = EntityByIdDesignator(robot=robot, uuid=area + "_waypoint")
        room_designator = EntityByIdDesignator(robot=robot, uuid=area)

        with self:
            smach.StateMachine.add("DECIDE_NAVIGATE_STATE",
                                   _DecideNavigateState(robot=robot, waypoint_designator=waypoint_designator,
                                                        room_designator=room_designator),
                                   transitions={"waypoint": "NAVIGATE_TO_WAYPOINT",
                                                "room": "NAVIGATE_TO_ROOM",
                                                "none": "unreachable"})

            smach.StateMachine.add("NAVIGATE_TO_WAYPOINT",
                                   NavigateToWaypoint(robot=robot,
                                                      waypoint_designator=waypoint_designator, radius=0.15),
                                   transitions={"arrived": "FIND_PERSON",
                                                "unreachable": "unreachable",
                                                "goal_not_defined": "unreachable"})

            smach.StateMachine.add("NAVIGATE_TO_ROOM", NavigateToRoom(robot=robot,
                                                                      entity_designator_room=room_designator),
                                   transitions={"arrived": "FIND_PERSON",
                                                "unreachable": "unreachable",
                                                "goal_not_defined": "unreachable"})

            if attributes:
                # "The waving person": the nearest person in the room who fits the attributes
                find_person = FindFirstPerson(robot=robot, found_person_designator=found_entity_designator,
                                              query_entity_designator=room_designator, nearest=True,
                                              attributes=attributes, look_range=look_range, look_steps=look_steps,
                                              search_report_designator=search_report_designator,
                                              deadline_designator=deadline_designator,
                                              search_timeout=search_timeout)
            else:
                # Wait for the operator to appear and detect what he's pointing at
                find_person = FindPerson(robot=robot, person_label=name,
                                         discard_other_labels=discard_other_labels,
                                         found_entity_designator=found_entity_designator,
                                         look_range=look_range,
                                         look_steps=look_steps,
                                         search_report_designator=search_report_designator,
                                         deadline_designator=deadline_designator)
            smach.StateMachine.add("FIND_PERSON", find_person,
                                   transitions={"found": "found",
                                                "failed": "not_found"})


if __name__ == "__main__":

    from robot_skills import get_robot

    if len(sys.argv) > 1:
        robot_name = sys.argv[1]
        _area = sys.argv[2]
        _name = sys.argv[3]

        rospy.init_node('test_find_person_in_room')
        _robot = get_robot(robot_name)
        sm = FindPersonInRoom(_robot, _area, _name)
        sm.execute()
    else:
        print("Please provide robot name as argument.")
        exit(1)

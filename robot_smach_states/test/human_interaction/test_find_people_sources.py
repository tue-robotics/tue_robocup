"""
FindPeople on Mockbot:

- without attributes, as every challenge uses it: the people in view within the look distance, in the room when one is
  given, nearest first when asked; the VLM is never asked;
- with the robot's attribute sources (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s, 37w): every person is checked by the
  VLM (one question per attribute), who does not fit is dropped, and the search report has the attributes it could
  not check per person and what failed in the perception (37t, 37v).
"""

import threading
import unittest
from types import SimpleNamespace

import mock
import PyKDL as kdl
import rospy
from ed.entity import Entity
from ed.volume import BoxVolume
from pykdl_ros import FrameStamped

from robot_skills import vlm
from robot_skills.mockbot import Mockbot
from robot_skills.util import deadline as deadline_module
from robot_skills.util.deadline import Deadline
from robot_smach_states.human_interaction.find_people_in_room import (
    FindFirstPerson,
    FindPeople,
    PeopleSearchReport,
    judge_people,
)
from robot_smach_states.human_interaction.find_person_in_room import FindPerson, FindPersonInRoom
from robot_smach_states.util.attribute_sources import AttributeSource
from robot_smach_states.util.designators import VariableDesignator


def person_at(uuid, x, y=0.0):
    return Entity(uuid, "person", "map", kdl.Frame(kdl.Vector(x, y, 0)), None, {}, ["person"], rospy.Time(0))


class PeopleInView(unittest.TestCase):
    """Mockbot sees anna (3 m), bob (1 m) and carl (2 m) in front of it"""

    def setUp(self):
        self.robot = Mockbot()
        self.robot.perception.person_attribute_sources = {"garment": "vlm"}
        self.robot.perception.get_rgb_depth_caminfo.return_value = ("rgb", "depth", "camera info")
        self.people = {"anna": person_at("anna", 3.0), "bob": person_at("bob", 1.0), "carl": person_at("carl", 2.0)}
        self.robot.ed.detect_people = mock.Mock(return_value=(True, list(self.people)))
        self.robot.ed.get_entity = lambda uuid=None: self.people[uuid]
        self.robot.base.get_location = lambda: FrameStamped(kdl.Frame(), rospy.Time(0), "map")
        for patcher in (mock.patch("rospy.Time.now", return_value=rospy.Time(0)), mock.patch("rospy.loginfo"),
                        mock.patch("rospy.logwarn")):  # fmt: skip
            patcher.start()
            self.addCleanup(patcher.stop)


class TestFindPeopleWithTheVlm(PeopleInView):
    def find(self, attributes, **kwargs):
        """The outcome, the people found and per person the attributes not checked; the report in self.report"""
        found = VariableDesignator(resolve_type=[Entity])
        report = VariableDesignator(PeopleSearchReport([], []), resolve_type=PeopleSearchReport)
        state = FindPeople(self.robot, found_people_designator=found.writeable, nearest=True, attributes=attributes,
                           search_report_designator=report.writeable, look_steps=2, **kwargs)  # fmt: skip
        outcome = state.execute()
        self.report = report.resolve()
        return outcome, [p.uuid for p in found.resolve() or []], {p.uuid: u for p, u in self.report.people}

    def described(self):
        """The people robot.vlm was asked about, one question per attribute"""
        return sorted(c[0][1].uuid for c in self.robot.vlm.check.call_args_list)

    def test_a_confirmed_fit_wins_over_a_nearer_person_who_could_not_be_told(self):
        self.robot.vlm.descriptions = {"anna": {"garment": "jacket"}, "bob": {"garment": "sweater"}}  # carl: unknown
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["anna"]), (outcome, found))  # B1: carl is nearer, but anna surely fits
        self.assertEqual({"anna": []}, unchecked)
        self.assertEqual(["anna", "bob", "carl"], self.described())  # everyone was asked (37r)
        self.assertEqual(1, self.robot.head.look_at_point.call_count)  # found at the first look

    def test_someone_who_might_fit_only_after_the_whole_search_and_a_second_look(self):
        self.robot.vlm.descriptions = {"bob": {"garment": "sweater"}}  # anna and carl: unknown
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))  # nearest first
        self.assertEqual({"carl": ["garment"], "anna": ["garment"]}, unchecked)
        self.assertEqual(3, self.robot.head.look_at_point.call_count)  # both looks, then the look again

    def test_each_person_is_judged_once_per_search(self):
        # 37x: the same three people in both looks and the look again: each is described once, not three times
        self.robot.vlm.descriptions = {"bob": {"garment": "sweater"}}  # anna and carl: unknown
        self.find({"garment": "jacket"})
        self.assertEqual(["anna", "bob", "carl"], self.described())
        self.assertEqual(3, self.robot.ed.detect_people.call_count)  # one detection per look

    def test_the_nearest_who_might_fit_over_the_whole_sweep(self):
        # 37x: carl (nearer) is seen only in the first look, anna only in the second; before, the look again went to
        # the last look with someone who might fit (anna)
        self.people = {"carl": person_at("carl", 1.5, 1.0), "anna": person_at("anna", 3.0, -1.0)}
        self.robot.ed.detect_people = mock.Mock(side_effect=[(True, ["carl"]), (True, ["anna"]), (True, ["carl"])])
        self.robot.vlm.descriptions = {"carl": {}, "anna": {}}  # nobody's garment could be told
        outcome, found, _ = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))  # everyone who might fit, nearest first (37v)
        looked_at = self.robot.head.look_at_point.call_args[0][0]  # the look again: at the nearest, carl
        self.assertEqual((1.5, 1.0, "map"), (looked_at.vector.x(), looked_at.vector.y(), looked_at.header.frame_id))

    def test_nobody_fits_when_everyone_was_told_is_not_found(self):
        # pinned before area 10: the search that could check everyone and found no fit stays a plain failure
        self.robot.vlm.descriptions = {name: {"garment": "sweater"} for name in self.people}
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("failed", [], {}), (outcome, found, unchecked))

    def test_with_the_vlm_failing_everyone_might_fit_and_the_report_says_what_failed(self):
        # 37t, 37v: before, nobody was given; now the caller asks them, and knows the VLM failed
        outcome, found, unchecked = self.find({"garment": "jacket"})  # the mock's VLM fails for everyone
        self.assertEqual(("found", ["bob", "carl", "anna"]), (outcome, found))
        self.assertEqual({"bob": ["garment"], "carl": ["garment"], "anna": ["garment"]}, unchecked)
        self.assertIn("the VLM: mockbot: no description set for bob", self.report.perception_failures)

    def test_a_model_that_could_not_tell_anyone_is_no_perception_failure(self):
        self.robot.vlm.descriptions = {name: {} for name in self.people}  # it answered unknown
        outcome, found, _ = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["bob", "carl", "anna"]), (outcome, found))
        self.assertEqual([], self.report.perception_failures)

    def test_requests_cut_by_the_searchs_deadline_are_no_perception_failure(self):
        # the final check of P4 (r1 F3, 37z): a request that ran out of the search's time leaves the person unchecked;
        # who might fit is given to the caller to ask, and nothing reports the perception as failed
        self.robot.vlm.check.side_effect = lambda *args, **kwargs: vlm.CheckResult(
            vlm.UNKNOWN, failure="read timed out", out_of_time=True
        )
        outcome, found, _ = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["bob", "carl", "anna"]), (outcome, found))
        self.assertEqual(([], True), (self.report.perception_failures, self.report.out_of_time))  # cut: not complete

    def test_no_camera_image_is_a_perception_failure(self):
        self.robot.perception.get_rgb_depth_caminfo.return_value = (None, None, None)  # as it gives no frame
        outcome, found, _ = self.find({"garment": "jacket"})
        self.assertEqual(("failed", []), (outcome, found))
        self.assertEqual(PeopleSearchReport([], ["no camera image"]), self.report)

    def test_a_colour_extractor_that_fails_is_a_perception_failure_and_who_might_fit_is_given(self):
        # The people pipeline judges the colour; its colour extractor failed for bob and carl, anna wears blue
        self.robot.perception.person_attribute_sources = {"clothing_color": "people_recognition"}
        for name, colours, failed in (("anna", ["blue"], []), ("bob", [], ["shirt_colors"]),
                                      ("carl", [], ["shirt_colors"])):  # fmt: skip
            self.people[name].person_properties = SimpleNamespace(tags=[], posture="", shirt_colors=colours,
                                                                  failed_properties=failed)  # fmt: skip
        outcome, found, unchecked = self.find({"clothing_color": "red"})
        self.assertEqual(("found", ["bob", "carl"]), (outcome, found))
        self.assertEqual({"bob": ["clothing_color"], "carl": ["clothing_color"]}, unchecked)
        self.assertEqual(["the people pipeline could not measure shirt_colors"], self.report.perception_failures)

    def test_the_search_ends_at_its_deadline_and_reports_who_might_fit(self):
        # 37y, 37z: before the step's time is up; the look in progress asks the model with only the time left; the
        # report has everyone who might fit from the memory (the caller asks them) and says the time ran out
        now = {"t": 0.0}
        self.robot.head.wait_for_motion_done.side_effect = lambda *a, **k: now.update(t=now["t"] + 4.0)
        self.robot.vlm.descriptions = {"bob": {"garment": "sweater"}, "anna": {}, "carl": {}}  # anna, carl might fit
        deadline = VariableDesignator(Deadline(6.0), resolve_type=Deadline)
        with mock.patch.object(deadline_module, "robot_time", lambda: now["t"]):
            outcome, found, _ = self.find({"garment": "jacket"}, deadline_designator=deadline)
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))  # bob (nearer) is in a sweater
        self.assertEqual(2, self.robot.head.look_at_point.call_count)  # 2 looks of 4 s, no look again after 6 s
        # both looks were made, only the look again was skipped: the search looked everywhere
        self.assertEqual(([], False), (self.report.perception_failures, self.report.out_of_time))
        self.assertEqual(2.0, self.robot.vlm.check.call_args[1]["timeout"])  # judged at 4 s: 2 s left

    def test_a_search_cut_short_by_its_deadline_says_so_and_reports_who_might_fit(self):
        now = {"t": 0.0}
        self.robot.head.wait_for_motion_done.side_effect = lambda *a, **k: now.update(t=now["t"] + 4.0)
        self.robot.vlm.descriptions = {"bob": {"garment": "sweater"}, "anna": {}, "carl": {}}
        deadline = VariableDesignator(Deadline(3.0), resolve_type=Deadline)  # passed during the first of 2 looks
        with mock.patch.object(deadline_module, "robot_time", lambda: now["t"]):
            outcome, found, _ = self.find({"garment": "jacket"}, deadline_designator=deadline)
        self.assertEqual(("found", ["carl", "anna"], True), (outcome, found, self.report.out_of_time))
        self.assertEqual(1, self.robot.head.look_at_point.call_count)

    def test_a_search_that_never_got_to_look_says_so(self):
        # 37z: the deadline had passed when the search started (a long drive): no look, out of time, nobody
        deadline = VariableDesignator(Deadline(0.0), resolve_type=Deadline)
        with mock.patch.object(deadline_module, "robot_time", lambda: 10.0):
            outcome, found, _ = self.find({"garment": "jacket"}, deadline_designator=deadline)
        self.assertEqual(("failed", [], True), (outcome, found, self.report.out_of_time))
        self.robot.head.look_at_point.assert_not_called()

    def test_a_search_that_looked_everywhere_is_not_out_of_time(self):
        self.robot.vlm.descriptions = {name: {"garment": "sweater"} for name in self.people}
        self.assertEqual("failed", self.find({"garment": "jacket"})[0])
        self.assertFalse(self.report.out_of_time)

    def test_a_stopped_search_reports(self):
        found = VariableDesignator(resolve_type=[Entity])
        report = VariableDesignator(PeopleSearchReport([("old", [])], []), resolve_type=PeopleSearchReport)
        state = FindPeople(self.robot, found_people_designator=found.writeable, attributes={"garment": "jacket"},
                           search_report_designator=report.writeable)  # fmt: skip
        state.request_preempt()
        self.assertEqual("failed", state.execute())
        self.assertEqual(PeopleSearchReport([], []), report.resolve())

    def test_a_people_detector_that_fails_is_a_perception_failure(self):
        self.robot.ed.detect_people = mock.Mock(return_value=(False, []))
        self.assertEqual("failed", self.find({"garment": "jacket"})[0])
        self.assertEqual(["the people detector"], self.report.perception_failures)

    def test_an_attribute_without_a_source_is_unchecked_for_everyone(self):
        self.robot.perception.person_attribute_sources = {}  # the people pipeline only: no garment
        outcome, found, unchecked = self.find({"garment": "jacket"})
        self.assertEqual(("found", ["bob", "carl", "anna"]), (outcome, found))
        self.assertEqual({"bob": ["garment"], "carl": ["garment"], "anna": ["garment"]}, unchecked)
        self.robot.vlm.check.assert_not_called()

    def test_people_outside_the_room_are_not_asked_about(self):
        self.robot.vlm.descriptions = {"anna": {"garment": "jacket"}, "carl": {"garment": "jacket"}}
        room = Entity("kitchen", "room", "map", kdl.Frame(), None, {"in": BoxVolume(kdl.Vector(1.5, -1, -1),
                      kdl.Vector(5, 1, 3))}, [], rospy.Time(0))  # fmt: skip
        outcome, found, unchecked = self.find({"garment": "jacket"}, query_entity_designator=VariableDesignator(room))
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))
        self.assertEqual(["anna", "carl"], self.described())  # B4: bob, in the next room, was not asked
        self.assertEqual({"anna", "carl"}, set(unchecked))  # B8: and is not in what the search reports


class TestJudgePeople(unittest.TestCase):
    def test_the_people_of_a_look_are_judged_at_the_same_time(self):
        # 37w: the model server answers several requests at once
        together = threading.Barrier(3, timeout=5)  # people judged one after the other would wait here in vain

        class Waiting(AttributeSource):
            name = "waiting"

            def can_judge(self, attribute):
                return True

            def judge(self, entity, wanted, timeout=None):
                together.wait()
                return {name: True for name in wanted}

        people = [person_at(name, x) for name, x in (("anna", 3.0), ("bob", 1.0), ("carl", 2.0))]
        judged = judge_people(people, {"garment": "jacket"}, {"garment": Waiting()})
        self.assertEqual(["anna", "bob", "carl"], [p.uuid for p, j in judged if j.fits])


class TestPassingTheUncheckedAttributesOn(unittest.TestCase):
    def test_find_person_in_room_hands_the_designator_to_the_search(self):
        # B8: the find action reads the search report through FindPersonInRoom and FindFirstPerson
        report = VariableDesignator(PeopleSearchReport([], []), resolve_type=PeopleSearchReport)
        found = VariableDesignator(resolve_type=Entity)
        machine = FindPersonInRoom(Mockbot(), "kitchen", "someone", found_entity_designator=found.writeable,
                                   attributes={"gesture": "waving"},
                                   search_report_designator=report.writeable)  # fmt: skip

        def searches(state):
            if isinstance(state, FindPeople):
                return [state]
            return [found for child in getattr(state, "get_children", dict)().values() for found in searches(child)]

        (search,) = searches(machine)
        self.assertIs(report.writeable, search._search_report_designator)
        self.assertEqual({"gesture": "waving"}, search._attributes)


class TestFindPersonByName(PeopleInView):
    """FindPerson waits its own time for the named person and ends at the caller's deadline too, with the same report
    as FindPeople (design review: it kept only its own 60 s and wrote no report)"""

    def search(self, deadline=None, search_timeout=8.0):
        now = {"t": 0.0}
        self.robot.head.wait_for_motion_done.side_effect = lambda *a, **k: now.update(t=now["t"] + 4.0)
        report = VariableDesignator(PeopleSearchReport([], []), resolve_type=PeopleSearchReport)
        found = VariableDesignator(resolve_type=Entity)
        state = FindPerson(
            self.robot,
            "dave",
            search_timeout=search_timeout,
            found_entity_designator=found.writeable,
            search_report_designator=report.writeable,
            deadline_designator=VariableDesignator(deadline, resolve_type=Deadline) if deadline else None,
        )
        with mock.patch.object(deadline_module, "robot_time", lambda: now["t"]), mock.patch("rospy.sleep"), mock.patch(
            "rospy.Rate"
        ):
            outcome = state.execute()
        return outcome, report.resolve(), self.robot.head.look_at_point.call_count

    def test_nobody_in_its_own_wait_is_not_out_of_time(self):
        self.assertEqual(("failed", PeopleSearchReport([], [], False), 2), self.search())

    def test_the_callers_deadline_ends_it_out_of_time(self):
        self.assertEqual(("failed", PeopleSearchReport([], [], True), 1), self.search(deadline=Deadline(3.0)))

    def test_the_person_found_is_reported(self):
        self.people["dave"] = person_at("dave", 2.0)
        self.robot.ed.detect_people = mock.Mock(return_value=(True, ["dave"]))
        outcome, report, _ = self.search(deadline=Deadline(60.0))
        self.assertEqual(
            ("found", [("dave", [])], False), (outcome, [(p.uuid, u) for p, u in report.people], report.out_of_time)
        )


class TestFindPersonInRoomOutcomes(unittest.TestCase):
    def test_a_room_it_could_not_get_to_is_unreachable_not_not_found(self):
        # area 11 simulation: a failed drive was told as "I couldn't find someone" without looking (37t)
        for attributes in ({"gesture": "waving"}, None):  # by description and by name
            found = VariableDesignator(resolve_type=Entity)
            machine = FindPersonInRoom(Mockbot(), "kitchen", "someone", found_entity_designator=found.writeable,
                                       attributes=attributes)  # fmt: skip
            transitions = machine._transitions
            self.assertIn("unreachable", machine.get_registered_outcomes())
            self.assertEqual(
                {"unreachable": "unreachable", "goal_not_defined": "unreachable"},
                {k: v for k, v in transitions["NAVIGATE_TO_ROOM"].items() if k != "arrived"},
            )
            self.assertEqual("unreachable", transitions["NAVIGATE_TO_WAYPOINT"]["unreachable"])
            self.assertEqual("unreachable", transitions["DECIDE_NAVIGATE_STATE"]["none"])
            self.assertEqual("not_found", transitions["FIND_PERSON"]["failed"])  # it looked and found nobody


class TestFindPeopleWithoutAttributes(PeopleInView):
    """FindPeople as the other challenges use it (pinned before P4f changes how attributes are judged)"""

    def find_without_attributes(self, **kwargs):
        found = VariableDesignator(resolve_type=[Entity])
        outcome = FindPeople(self.robot, found_people_designator=found.writeable, **kwargs).execute()
        return outcome, [p.uuid for p in found.resolve() or []]

    def test_everyone_in_view_nearest_first(self):
        self.assertEqual(("found", ["bob", "carl", "anna"]), self.find_without_attributes(nearest=True))
        self.robot.vlm.check.assert_not_called()

    def test_people_beyond_the_look_distance_are_left_out(self):
        self.assertEqual(("found", ["bob", "carl"]), self.find_without_attributes(nearest=True, look_distance=2.5))

    def test_only_the_people_in_the_room(self):
        room = Entity("kitchen", "room", "map", kdl.Frame(), None, {"in": BoxVolume(kdl.Vector(1.5, -1, -1),
                      kdl.Vector(5, 1, 3))}, [], rospy.Time(0))  # fmt: skip
        outcome, found = self.find_without_attributes(nearest=True, query_entity_designator=VariableDesignator(room))
        self.assertEqual(("found", ["carl", "anna"]), (outcome, found))

    def test_nobody_in_view_fails(self):
        self.robot.ed.detect_people = mock.Mock(return_value=(True, []))
        self.assertEqual(("failed", []), self.find_without_attributes(look_steps=1))

    def test_the_search_ends_at_the_first_look_with_someone(self):
        self.assertEqual("found", self.find_without_attributes(look_steps=8)[0])
        self.assertEqual(1, self.robot.head.look_at_point.call_count)

    def test_a_failed_search_leaves_the_found_people_as_they_were(self):
        self.robot.ed.detect_people = mock.Mock(return_value=(True, []))
        found = VariableDesignator([self.people["anna"]], resolve_type=[Entity])
        search = FindPeople(self.robot, found_people_designator=found.writeable, look_steps=1)
        self.assertEqual("failed", search.execute())
        self.assertEqual(["anna"], [p.uuid for p in found.resolve()])


class TestFindFirstPerson(PeopleInView):
    """FindFirstPerson as the restaurant, stickler for the rules and serving drinks use it"""

    def find_first(self, **kwargs):
        found = VariableDesignator(resolve_type=Entity)
        outcome = FindFirstPerson(self.robot, found.writeable, look_steps=1, **kwargs).execute()
        return outcome, getattr(found.resolve(), "uuid", None)

    def test_the_nearest_person(self):
        self.assertEqual(("found", "bob"), self.find_first(nearest=True))

    def test_nobody_in_view_fails(self):
        self.robot.ed.detect_people = mock.Mock(return_value=(True, []))
        self.assertEqual(("failed", None), self.find_first(nearest=True))


if __name__ == "__main__":
    unittest.main()

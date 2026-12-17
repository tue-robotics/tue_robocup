#! /usr/bin/env python

# ------------------------------------------------------------------------------------------------------------------------
# By Rokus Ottervanger, 2017
# ------------------------------------------------------------------------------------------------------------------------

import random
import sys

import rospy
from robocup_knowledge import load_knowledge
from robot_skills import get_robot
from robot_smach_states.navigation import NavigateToWaypoint
from robot_smach_states.startup import StartChallengeRobust
from robot_smach_states.util.designators import EntityByIdDesignator

import hmi
from action_server import Client as ActionClient
from conversation_engine import DEFAULT_PARSER, ConversationEngine

#: A question to the user (missing information, the planner's question) that is not answered this many times ends the
#: command (known issue #23): the user may have walked away
MAX_UNANSWERED = 3


class ConversationEngineWithHmi(ConversationEngine):
    def __init__(self, robot, grammar, command_target, knowledge, parser=DEFAULT_PARSER, llm_fallback_to_ner=True):
        client = ActionClient(robot.robot_name)
        super(ConversationEngineWithHmi, self).__init__(client, grammar, command_target, give_examples=False,
                                                        parser=parser, llm_fallback_to_ner=llm_fallback_to_ner)

        self.robot = robot
        self.knowledge = knowledge
        self.timeout_count = 0
        self.test = False
        self.skip = False

        self.time_limit = 0
        self.tasks_to_be_done = 0
        self.tasks_done = 0
        self.finished = False
        #: True when GPSR said goodbye (all tasks done or out of time): it no longer asks for commands
        self.challenge_done = False
        self.start_time = rospy.get_time()

        self._tc_fuckup_time = 6.0  # The TC usually needs some time to get in position and out the way of the robot

    def _say_to_user(self, message):
        rospy.loginfo("_say_to_user('{}')".format(message))
        self.robot.speech.speak(message)

    def _on_task_successful(self, message):
        rospy.loginfo("_on_task_successful('{}')".format(message))

        self.tasks_done += 1

        self.task_finished(message)

    def task_finished(self, message):
        # Navigate to the GPSR meeting point

        self.finished = rospy.get_time() - self.start_time > (60 * self.time_limit - 45) and self.tasks_done >= 1

        if not self.skip and not self.finished:
            self.robot.speech.speak("Moving to the meeting point.", block=False)
            nwc = NavigateToWaypoint(robot=self.robot,
                                     waypoint_designator=EntityByIdDesignator(robot=self.robot,
                                                                              uuid=self.knowledge.starting_pose),
                                     radius=0.3)
            nwc.execute()
            # Report to the user and ask for a new task
            #  Report to the user
            self.robot.head.look_at_standing_person()
            self._say_to_user(message)
            self._say_to_user("I performed {} {} so far, still going strong!".format(self.tasks_done, "tasks" if self.tasks_done == 1 else "tasks"))
            self.timeout_count = 0
            # Listening for the next command is left to the conversation engine (_start_new_conversation, right after
            # this): it first ends this command (memory), then listens. Listening here, inside the task's callback,
            # dropped the next command as "hold on" (known issue #22).
        else:
            rospy.logwarn("Not going to meeting point, challenge has param skip:=true set")

        if (self.tasks_done >= self.tasks_to_be_done or self.finished) and not self.skip:
            nwc = NavigateToWaypoint(robot=self.robot,
                                     waypoint_designator=EntityByIdDesignator(robot=self.robot,
                                                                              uuid=self.knowledge.exit_waypoint),
                                     radius=0.3)
            self.robot.speech.speak("I'm done now. Thank you very much, and goodbye!", block=True)
            nwc.execute()
            self.challenge_done = True
            return

    def _on_request_missing_information(self, description, grammar, target):
        rospy.loginfo("_request_missing_information('{}', '{}...', '{}')".format(description, grammar[:10], target))

        unanswered = 0
        while not rospy.is_shutdown():
            try:
                if self.give_examples:
                    example = self._parser.get_random_sentence(self._state.target)
                    description += " For example: '{}'".format(example)
                self._say_to_user(description)

                sentence, semantics = self.robot.hmi.query(description=description,
                                                           grammar=grammar,
                                                           target=target,
                                                           timeout=20)

                if not self.is_text_valid_input(sentence):
                    self._say_to_user("I don't understand what you're saying, please rephrase")
                    continue

                self.timeout_count = 0
                correct = True
                if not self.test:
                    correct = self.heard_correct(sentence)

                if correct:
                    # Pass the heard sentence to the conv.engine. This parses it again, but fuck efficiency for now
                    self.user_to_robot_text(sentence)
                    break
            except hmi.TimeoutException as e:
                rospy.logwarn("HMI failed when getting command: {}" .format(e))
                unanswered += 1
                if unanswered >= MAX_UNANSWERED:
                    # Nobody answers: end this command instead of asking forever (known issue #23)
                    rospy.logwarn("[GPSR] No answer to '{}' after {} tries: ending the command".format(description,
                                                                                                    unanswered))
                    self._record_reply = "I did not get an answer, so I stopped."
                    self._say_to_user(self._record_reply)
                    self._start_new_conversation()
                    return
                self.robot.speech.speak(random.sample(self.knowledge.not_understood_sentences, 1)[0])
                if self.timeout_count >= 3:
                    self.robot.hmi.restart_dragonfly()
                    self.timeout_count = 0
                    rospy.logwarn("[GPSR] Dragonfly restart")
                else:
                    self.timeout_count += 1
                    rospy.logwarn("[GPSR] Timeout_count: {}".format(self.timeout_count))

    def _on_task_outcome_failed(self, message):
        rospy.loginfo("_on_task_outcome_failed('{}')".format(message))
        self._say_to_user(message)

        self.task_finished(message)

    def _on_task_outcome_unknown(self, message):
        rospy.loginfo("_on_task_outcome_unknown('{}')".format(message))
        self._say_to_user(message)

        self.task_finished(message)

    def _start_wait_for_command(self, grammar, target):
        rospy.loginfo("_start_wait_for_command()")
        if self.challenge_done:
            rospy.loginfo("[GPSR] Done: not asking for another command")
            return

        # Keep what the robot saw and holds: the next command may refer to it (memory, known issue #19)
        self.robot.reset(keep_world_model=True, keep_held=True)
        self.robot.head.look_at_standing_person()

        self.robot.speech.speak("Please trigger me by stating my name directly into the microphone after the ping.", block=True)

        self.wait_to_be_called()

        self.robot.speech.speak("Please state your command clearly into the microphone after the ping!.", block=True)

        while not rospy.is_shutdown():
            try:
                sentence, semantics = self.robot.hmi.query(description="",
                                                           grammar=grammar,
                                                           target=target)
                if not self.is_text_valid_input(sentence):
                    self._say_to_user("I don't understand what you're saying, please try again.")
                    continue

                self.timeout_count = 0
                correct = True
                if not self.test:
                    correct = self.heard_correct(sentence)

                if correct:
                    # Pass the heard sentence to the conv.engine. This parses it again, but fuck efficiency for now
                    self.user_to_robot_text(sentence)
                    rospy.sleep(self._tc_fuckup_time)
                    break
            except hmi.TimeoutException as e:
                rospy.logwarn("HMI failed when getting command: {}" .format(e))
                self.robot.speech.speak(random.sample(self.knowledge.not_understood_sentences, 1)[0])
                if self.timeout_count >= 3:
                    self.robot.hmi.restart_dragonfly()
                    self.timeout_count = 0
                    rospy.logwarn("[GPSR] Dragonfly restart")
                else:
                    self.timeout_count += 1
                    rospy.logwarn("[GPSR] Timeout_count: {}".format(self.timeout_count))

    def wait_to_be_called(self):
        while True and not self.test:
            try:
                self.robot.hmi.query(description="", grammar="T -> %s" % self.robot.robot_name, target="T")
                self.timeout_count = 0
                break
            except hmi.TimeoutException as e:
                rospy.logwarn("HMI failed when waiting for name: {}" .format(e))
                if self.timeout_count >= 3:
                    self.robot.hmi.restart_dragonfly()
                    self.timeout_count = 0
                    rospy.logwarn("[GPSR] Dragonfly restart")
                else:
                    self.timeout_count += 1
                    rospy.logwarn("[GPSR] Timeout_count: {}".format(self.timeout_count))

    def heard_correct(self, sentence):
        self.robot.speech.speak('I heard %s, is this correct? Please speak loudly into the microphone!' % sentence)
        try:
            if 'no' == self.robot.hmi.query('', 'T -> yes | no', 'T').sentence:
                self.robot.speech.speak('Sorry, please try again')
                return False
            else:
                rospy.loginfo("'{}' was correct".format(sentence))
                return True
        except hmi.TimeoutException as e:
            rospy.logwarn("HMI failed when getting confirmation: {}" .format(e))
            return True


def task_result_to_report(task_result):
    output = ""
    for message in task_result.messages:
        output += message
    # if not task_result.succeeded:
    #     output += " I am truly sorry, let's try this again! "
    return output


def request_missing_field(grammar, grammar_target, semantics, missing_field):
    return semantics


def main():
    rospy.init_node("gpsr")
    random.seed()

    skip        = rospy.get_param('~skip', False)
    restart     = rospy.get_param('~restart', False)
    robot_name  = rospy.get_param('~robot_name')
    no_of_tasks = rospy.get_param('~number_of_tasks', 999)
    test        = rospy.get_param('~test_mode', False)
    time_limit  = rospy.get_param('~time_limit', 999)
    # What turns a command into a task: 'ner' (the NER model) or 'llm' (a language model, see action_server.llm);
    # default 'llm', with the NER model as its fallback (the robot's bringup may choose: conversation_engine.yaml)
    parser      = rospy.get_param('~parser', DEFAULT_PARSER)
    # With 'llm': parse a command with the NER model when the language model cannot be used
    llm_fallback_to_ner = rospy.get_param('~llm_fallback_to_ner', True)

    rospy.loginfo("[GPSR] Parameters:")
    rospy.loginfo("[GPSR] robot_name = {}".format(robot_name))
    rospy.loginfo("[GPSR] parser = {}".format(parser))
    if skip:
        rospy.loginfo("[GPSR] skip = {}".format(skip))
    if no_of_tasks:
        rospy.loginfo("[GPSR] number_of_tasks = {}".format(no_of_tasks))
    if restart:
        rospy.loginfo("[GPSR] running a restart")
    if test:
        rospy.loginfo("[GPSR] running in test mode")
    rospy.loginfo("[GPSR] time_limit = {}".format(time_limit))


    robot = get_robot(robot_name)
    knowledge = load_knowledge('challenge_gpsr')

    conversation_engine = ConversationEngineWithHmi(robot, knowledge.grammar, knowledge.grammar_target, knowledge,
                                                    parser=parser, llm_fallback_to_ner=llm_fallback_to_ner)
    conversation_engine.test = test
    conversation_engine.skip = skip
    conversation_engine.tasks_to_be_done = no_of_tasks
    conversation_engine.time_limit = time_limit

    if not skip and not restart:

        # Wait for door, enter arena
        s = StartChallengeRobust(robot, knowledge.initial_pose)
        s.execute()

        if not skip:
            robot.speech.speak("Moving to the meeting point.", block=False)
            nwc = NavigateToWaypoint(robot=robot,
                                     waypoint_designator=EntityByIdDesignator(robot=robot,
                                                                              uuid=knowledge.starting_pose),
                                     radius=0.3)
            nwc.execute()

        # Move to the start location
        robot.speech.speak("Let's see if my operator has a task for me!", block=False)

    if restart:
        robot.speech.speak("Performing a restart. So sorry about that last time!", block=False)

    conversation_engine._start_wait_for_command(knowledge.grammar, knowledge.grammar_target)
    rospy.spin()


if __name__ == "__main__":
    sys.exit(main())

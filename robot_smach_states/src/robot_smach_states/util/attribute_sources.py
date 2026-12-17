"""
Who judges whether a seen person has the attribute values of a description (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s).

Each person attribute (gesture, pose, clothing colour, garment) is judged by one source, chosen per robot (skills.yaml,
person_attribute_sources): `people_recognition`, from the people pipeline's tags, posture and shirt colours, or `vlm`,
robot.vlm checks each attribute of the person with a yes-or-no question, all at once (37w). Every source is an AttributeSource, made by its entry in SOURCES: a new source (face
recognition) is one class and one line there; the matching (judge_attributes) and its callers do not change.

A verdict per attribute is FITS, DOES_NOT_FIT or UNCHECKED. A source that could not tell (the VLM answered unknown, the
pipeline measured no posture) leaves the attribute unchecked, and so does an attribute that has no source; the caller
can then say what it could not check. A source whose perception failed (a VLM request that failed: no model server, no
picture; the people pipeline's colour extractor) raises PerceptionFailed: the attributes it could not judge are
unchecked too, and the judgement keeps what failed, so that a caller can tell "could not look" from "looked and could
not tell" (LLM_PLANNING_DISCUSSION.md 37t).
"""

from abc import ABC, abstractmethod
from collections import namedtuple
from concurrent.futures import ThreadPoolExecutor

import rospy

from robot_skills import vlm

from .entity_descriptions import (
    PEOPLE_RECOGNITION_ATTRIBUTES,
    PERSON_ATTRIBUTES,
    failed_measurements,
    people_recognition_verdict,
    spoken_value,
)

#: The verdicts: truth values, so that a yes-or-no answer is one (robot_skills.vlm.truth)
FITS = True
DOES_NOT_FIT = False
UNCHECKED = None

#: What judge_attributes found: whether the person fits (no attribute DOES_NOT_FIT), the attributes left unchecked,
#: what failed in the perception while judging (PerceptionFailed), e.g. ("the VLM: no model server",), and whether the
#: caller's time ran out while judging (OutOfTime, 37z)
Judgement = namedtuple("Judgement", ["fits", "unchecked", "failures", "out_of_time"], defaults=((), False))


class PerceptionFailed(Exception):
    """
    A source could not judge because its perception failed (a VLM request that failed, a module of the people pipeline
    that failed), not because it could not tell from what it saw. The message says what failed: "the VLM: cannot reach
    the model server". A failure of part of the perception keeps the verdicts the source could still give.
    """

    def __init__(self, failure, verdicts=None):
        """
        :param failure: what failed, e.g. "the people pipeline could not measure shirt_colors"
        :param verdicts: dict attribute -> verdict the source could still give (the others are unchecked)
        """
        super().__init__(failure)
        self.verdicts = verdicts or {}


class OutOfTime(Exception):
    """
    A source could not judge everything within the time its caller gave (e.g. a search at its deadline, 37z): nothing
    failed, the caller's time ran out. It keeps the verdicts the source could still give.
    """

    def __init__(self, verdicts=None):
        """:param verdicts: dict attribute -> verdict the source could still give (the others are unchecked)"""
        super().__init__("out of time")
        self.verdicts = verdicts or {}


class AttributeSource(ABC):
    """Judges attribute values of seen people"""

    #: The source's name in a robot's configuration and in logs
    name = None

    @abstractmethod
    def can_judge(self, attribute):
        """Whether this source can ever judge the attribute (the people pipeline cannot see a garment)"""

    @abstractmethod
    def judge(self, entity, wanted, timeout=None):
        """
        The verdict per wanted attribute, all at once.

        :param entity: ed Entity of a person
        :param wanted: dict attribute -> value, e.g. {"garment": "jacket"}; only attributes this source can judge
        :param timeout: seconds the source may take (a model's request); None for its own default
        :return: dict attribute -> FITS, DOES_NOT_FIT or UNCHECKED
        """


class PeopleRecognitionSource(AttributeSource):
    """The people pipeline's answers stored with the person entity (tags, posture, shirt colours)"""

    name = "people_recognition"

    def can_judge(self, attribute):
        return attribute in PEOPLE_RECOGNITION_ATTRIBUTES

    def judge(self, entity, wanted, timeout=None):
        """
        A person entity's person_properties decide (none: nothing that could be checked fits); no time is needed.

        :raises PerceptionFailed: when a module of the pipeline failed to measure what an attribute is judged from
            (the colour extractor: shirt_colors), with the verdicts of the other attributes
        """
        verdicts = {
            name: people_recognition_verdict(entity.person_properties, name, value) for name, value in wanted.items()
        }
        failed = failed_measurements(entity.person_properties, wanted)
        if failed:
            raise PerceptionFailed("the people pipeline could not measure {}".format(", ".join(failed)), verdicts)
        return verdicts


class VlmSource(AttributeSource):
    """
    robot.vlm checks each wanted attribute of the person with a yes-or-no question about ED's picture of them (37w), the
    questions at the same time: yes fits, no does not fit, unknown is unchecked; a failed request is unchecked too, and
    raises PerceptionFailed with the verdicts of the others; a request that ran out of the caller's time is unchecked,
    and raises OutOfTime (the search tells it ran out of time, 37z).

    Example: judge(anna, {"garment": "jacket", "gesture": "waving"}) asks "Is the outermost garment on the person's upper
        body a jacket?" and "Is the person waving?" -> {"garment": FITS, "gesture": UNCHECKED}
    """

    name = "vlm"

    def __init__(self, robot, questions):
        """
        :param robot: the robot, with its vlm part
        :param questions: dict attribute -> question template with {{value}} (robot.vlm.person_questions)
        """
        self._robot = robot
        self._questions = questions

    def can_judge(self, attribute):
        return attribute in self._questions

    def judge(self, entity, wanted, timeout=None):
        """
        :raises PerceptionFailed: when a request failed (result.failure), not for an answer of unknown
        :raises OutOfTime: when no request failed but one ran out of the given time (result.out_of_time)
        """
        questions = {name: person_check_question(self._questions, name, value) for name, value in wanted.items()}
        with ThreadPoolExecutor(max_workers=len(questions)) as pool:
            answers = dict(zip(questions, pool.map(self._check(entity, timeout), questions.values())))
        verdicts = {name: vlm.truth(answer.answer) for name, answer in answers.items()}  # yes FITS, unknown UNCHECKED
        failures = sorted({answer.failure for answer in answers.values() if answer.failure and not answer.out_of_time})
        if failures:
            raise PerceptionFailed("the VLM: {}".format("; ".join(failures)), verdicts)
        if any(answer.out_of_time for answer in answers.values()):
            raise OutOfTime(verdicts)
        return verdicts

    def _check(self, entity, timeout):
        """A function that asks robot.vlm one question about the person, as they were seen"""
        return lambda question: self._robot.vlm.check(question, entity, timeout=timeout, recent_picture=True)


def person_check_question(questions, attribute, value):
    """
    The robot's yes-or-no question whether a person has an attribute value (37w), as VlmSource asks it and the photo
    evaluation measures it.

    >>> person_check_question({"gesture": "Is the person {{value}}?"}, "gesture", "raising_left_arm")
    'Is the person raising their left arm?'

    :param questions: dict attribute -> question template with {{value}} (robot.vlm.person_questions)
    """
    return vlm.fill_person_question(questions[attribute], spoken_value(attribute, value))


def _vlm_source(robot):
    """The VLM as the source of person attributes: a configuration error on a robot without a vlm part"""
    if not hasattr(robot, "vlm"):
        raise ValueError("The attribute source 'vlm' needs a robot with a vlm part; {} has none".format(
            getattr(robot, "robot_name", "the robot")))  # fmt: skip
    return VlmSource(robot, robot.vlm.person_questions(PERSON_ATTRIBUTES))


#: How each source a robot's configuration can name is made: name -> function(robot) -> AttributeSource
SOURCES = {
    PeopleRecognitionSource.name: lambda robot: PeopleRecognitionSource(),
    VlmSource.name: _vlm_source,
}

#: The sources of a robot that configures none: the people pipeline for what it can judge
DEFAULT_PERSON_ATTRIBUTE_SOURCES = {name: PeopleRecognitionSource.name for name in PEOPLE_RECOGNITION_ATTRIBUTES}


def judge_attributes(entity, attributes, sources, timeout=None):
    """
    Whether a person fits the attributes of a description, each attribute judged by its source; each source is asked
    once for all its attributes.

    Example: judge_attributes(person, {"gesture": "waving", "garment": "jacket"}, {"gesture": vlm_source})
        -> Judgement(fits=True, unchecked=["garment"]) when the VLM sees the person waving: "garment" is not in the
        sources, so nobody judges it

    :param entity: ed Entity of a person
    :param attributes: dict attribute -> wanted value; None values are ignored
    :param sources: dict attribute -> AttributeSource
    :param timeout: seconds each source may take; None for their own defaults
    :return: Judgement; a source that raised PerceptionFailed leaves the attributes it could not judge unchecked,
        with what failed; one that raised OutOfTime leaves them unchecked, and the judgement out_of_time
    """
    unchecked, by_source = [], {}
    for name, value in (attributes or {}).items():
        if value is None:
            continue
        source = sources.get(name)
        if source is None or not source.can_judge(name):
            unchecked.append(name)
        else:
            by_source.setdefault(id(source), (source, {}))[1][name] = value
    fits, failures, out_of_time = True, [], False
    for source, wanted in by_source.values():
        try:
            verdicts = source.judge(entity, wanted, timeout=timeout)
        except (PerceptionFailed, OutOfTime) as e:
            verdicts = {name: e.verdicts.get(name, UNCHECKED) for name in wanted}
            if isinstance(e, OutOfTime):
                out_of_time = True
            else:
                failures.append(str(e))
        for name, verdict in verdicts.items():
            if verdict is UNCHECKED:
                unchecked.append(name)
            elif not verdict:
                fits = False
    return Judgement(fits, sorted(unchecked), tuple(failures), out_of_time)


def unjudgeable_attributes(attributes, sources):
    """
    The attributes of a description that no source can judge, so that a caller can say so before it starts.

    >>> unjudgeable_attributes({"gesture": "waving", "garment": "jacket"}, {"gesture": PeopleRecognitionSource(),
    ...                                                                     "garment": PeopleRecognitionSource()})
    ['garment']
    """
    return sorted(name for name, value in (attributes or {}).items()
                  if value is not None and (name not in sources or not sources[name].can_judge(name)))  # fmt: skip


def make_sources(robot, names):
    """
    One AttributeSource per source name, so that attributes with the same source share it (one request per person).

    Example: make_sources(hero, {"vlm", "people_recognition"}) -> {"vlm": VlmSource, "people_recognition":
        PeopleRecognitionSource}

    :param robot: the robot (the VLM source needs its vlm part)
    :param names: the source names, keys of SOURCES
    :return: dict name -> AttributeSource
    :raises ValueError: for an unknown name, or the VLM on a robot without a vlm part
    """
    unknown = sorted(str(name) for name in set(names) - set(SOURCES))
    if unknown:
        raise ValueError("Unknown attribute source {}; the sources are {}".format(
            ", ".join(repr(n) for n in unknown), ", ".join(sorted(SOURCES))))  # fmt: skip
    return {name: SOURCES[name](robot) for name in set(names)}


def person_attribute_sources(robot):
    """
    The robot's source per person attribute: its configuration (robot.perception.person_attribute_sources, from
    skills.yaml) over DEFAULT_PERSON_ATTRIBUTE_SOURCES; checked here, so that a wrong configuration stops the robot's
    server at start instead of failing the first search.

    Example: with skills.yaml person_attribute_sources {garment: vlm} -> {"gesture": PeopleRecognitionSource,
        "pose": PeopleRecognitionSource, "clothing_color": PeopleRecognitionSource, "garment": VlmSource}

    :return: dict attribute -> AttributeSource; attributes with the same source share it
    :raises ValueError: for an attribute that is not a person attribute, a source name that is unknown or not a word, a
        source that cannot judge its attribute (people_recognition and garment), or the VLM on a robot without a vlm
        part
    """
    configured = dict(DEFAULT_PERSON_ATTRIBUTE_SOURCES)
    configured.update(getattr(getattr(robot, "perception", None), "person_attribute_sources", None) or {})
    unknown = sorted(str(attribute) for attribute in set(configured) - set(PERSON_ATTRIBUTES))
    if unknown:
        raise ValueError("Not person attributes in person_attribute_sources: {}".format(", ".join(unknown)))
    not_words = sorted("{}: {!r}".format(a, n) for a, n in configured.items() if not isinstance(n, str))
    if not_words:
        raise ValueError("person_attribute_sources must name one source per attribute: {}".format(", ".join(not_words)))
    made = make_sources(robot, set(configured.values()))
    sources = {attribute: made[name] for attribute, name in configured.items()}
    cannot = sorted("{} cannot judge {}".format(s.name, a) for a, s in sources.items() if not s.can_judge(a))
    if cannot:
        raise ValueError("person_attribute_sources: {}".format(", ".join(cannot)))
    rospy.logdebug("Person attribute sources: {}".format({a: s.name for a, s in sources.items()}))
    return sources

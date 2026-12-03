"""
Who judges whether a seen entity has the attribute values of a description (LLM_PLANNING_DISCUSSION.md 37k, 37r, 37s).

An attribute's source is configuration, per robot (skills.yaml, `person_attribute_sources`): `people_recognition` (the
people pipeline's tags, posture and shirt colours), `vlm` (robot.vlm describes the entity), or `both` (they must agree).
Every source is an AttributeSource, so one can be added, swapped or removed without touching the matching
(judge_attributes) or its callers (FindPeople, the find action).

A verdict per attribute is FITS, DOES_NOT_FIT or UNCHECKED: a source that cannot see an attribute (people_recognition
and the garment) or could not tell (the VLM answered unknown) leaves it unchecked; the entity then still fits, and the
caller can say what it could not check.
"""

from abc import ABC, abstractmethod
from collections import namedtuple

import rospy

from robot_skills import vlm

from .entity_descriptions import (
    PERSON_ATTRIBUTE_MEANINGS,
    PERSON_ATTRIBUTES,
    people_recognition_verdict,
    person_attributes_to_describe,
)

FITS = True
DOES_NOT_FIT = False
UNCHECKED = None

#: Source names in a robot's configuration
PEOPLE_RECOGNITION = "people_recognition"
VLM = "vlm"
BOTH = "both"

#: The sources of a robot that configures none (the people pipeline, as before the VLM); an attribute not listed has no
#: source and is unchecked
DEFAULT_PERSON_ATTRIBUTE_SOURCES = {"gesture": PEOPLE_RECOGNITION, "pose": PEOPLE_RECOGNITION,
                                    "clothing_color": PEOPLE_RECOGNITION}  # fmt: skip

#: What judge_attributes found: whether the entity fits (no attribute DOES_NOT_FIT), and the attributes left unchecked
Judgement = namedtuple("Judgement", ["fits", "unchecked"])


class AttributeSource(ABC):
    """Judges attribute values of seen entities"""

    #: The name of the source in a robot's configuration and in logs
    name = None

    @abstractmethod
    def can_judge(self, attribute):
        """Whether this source can ever judge the attribute (people_recognition cannot see a garment)"""

    @abstractmethod
    def judge(self, entity, wanted):
        """
        The verdict per wanted attribute.

        :param entity: ed Entity
        :param wanted: dict attribute -> value, e.g. {"garment": "jacket"}; only attributes this source can judge
        :return: dict attribute -> FITS, DOES_NOT_FIT or UNCHECKED
        """

    def parts(self):
        """
        The sources that actually judge: itself, or those a combination is made of. judge_attributes asks each part
        once per entity, for all attributes that need it, however the parts are combined.
        """
        return [self]

    def combine(self, verdicts):
        """The verdict of this source from its parts' verdicts on one attribute (in the order of parts())"""
        return verdicts[0]


class PeopleRecognitionSource(AttributeSource):
    """The people pipeline's answers stored with the person entity (tags, posture, shirt colours)"""

    name = PEOPLE_RECOGNITION

    def can_judge(self, attribute):
        return attribute in ("gesture", "pose", "clothing_color")

    def judge(self, entity, wanted):
        """A person entity's person_properties decide (none: nothing that could be checked fits)"""
        return {
            name: people_recognition_verdict(entity.person_properties, name, value) for name, value in wanted.items()
        }


class VlmSource(AttributeSource):
    """
    robot.vlm describes the entity, one request for all wanted attributes; an answer equal to the wanted value fits,
    UNKNOWN (or a failed request) is unchecked, anything else does not fit.
    """

    name = VLM

    def __init__(self, robot, vocabulary, meanings=None):
        """
        :param robot: the robot, with its vlm part
        :param vocabulary: dict attribute -> its values (person_attributes_to_describe(), object_attributes_to_describe())
        :param meanings: dict attribute -> what it means, for the model
        """
        self._robot = robot
        self._vocabulary = vocabulary
        self._meanings = meanings

    def can_judge(self, attribute):
        return attribute in self._vocabulary

    def judge(self, entity, wanted):
        description = self._robot.vlm.describe(entity, {name: self._vocabulary[name] for name in wanted},
                                               meanings=self._meanings)  # fmt: skip
        verdicts = {}
        for name, value in wanted.items():
            answered = description.value(name)
            verdicts[name] = UNCHECKED if answered == vlm.UNKNOWN else answered == str(value).lower()
        return verdicts


class AgreeingSources(AttributeSource):
    """Several sources that must agree: FITS or DOES_NOT_FIT when all say so, else UNCHECKED"""

    name = BOTH

    def __init__(self, sources):
        self._sources = list(sources)

    def can_judge(self, attribute):
        return all(source.can_judge(attribute) for source in self._sources)

    def parts(self):
        return [part for source in self._sources for part in source.parts()]

    def combine(self, verdicts):
        """
        >>> AgreeingSources([]).combine([True, True]), AgreeingSources([]).combine([True, None])
        (True, None)
        """
        seen = set(verdicts)
        return seen.pop() if len(seen) == 1 else UNCHECKED

    def judge(self, entity, wanted):
        all_verdicts = [part.judge(entity, wanted) for part in self.parts()]
        return {name: self.combine([verdicts[name] for verdicts in all_verdicts]) for name in wanted}


def judge_attributes(entity, attributes, sources):
    """
    Whether an entity fits the attributes of a description, each judged by its source. Every part of the sources
    (AttributeSource.parts) judges all attributes that need it at once: one VLM request per entity, also when some
    attributes are the VLM's alone and others need both sources to agree.

    Example: judge_attributes(person, {"gesture": "waving", "garment": "jacket"}, {"gesture": vlm_source}) ->
        Judgement(fits=True, unchecked=["garment"]) when the VLM sees waving (the garment has no source)

    :param entity: ed Entity
    :param attributes: dict attribute -> wanted value; None values are ignored
    :param sources: dict attribute -> AttributeSource
    :return: Judgement
    """
    unchecked, judged, by_part = [], {}, {}
    for name, value in (attributes or {}).items():
        if value is None:
            continue
        source = sources.get(name)
        if source is None or not source.can_judge(name):
            unchecked.append(name)
            continue
        judged[name] = source
        for part in source.parts():
            by_part.setdefault(id(part), (part, {}))[1][name] = value
    verdicts_of = {key: part.judge(entity, wanted) for key, (part, wanted) in by_part.items()}
    fits = True
    for name, source in judged.items():
        verdict = source.combine([verdicts_of[id(part)][name] for part in source.parts()])
        if verdict is UNCHECKED:
            unchecked.append(name)
        elif not verdict:
            fits = False
    return Judgement(fits, sorted(unchecked))


def unjudgeable_attributes(attributes, sources):
    """
    The attributes of a description that no source can judge, so that a caller can say so before it starts.

    >>> unjudgeable_attributes({"gesture": "waving", "garment": "jacket"}, {"gesture": PeopleRecognitionSource(),
    ...                                                                     "garment": PeopleRecognitionSource()})
    ['garment']
    """
    return sorted(name for name, value in (attributes or {}).items()
                  if value is not None and (name not in sources or not sources[name].can_judge(name)))  # fmt: skip


def make_sources(robot, names, vocabulary=None, meanings=None):
    """
    The AttributeSource of each name a configuration uses, sharing their parts: BOTH is made of the same
    PeopleRecognitionSource and VlmSource as the names PEOPLE_RECOGNITION and VLM.

    :param robot: the robot (for the VLM)
    :param names: the source names used, from PEOPLE_RECOGNITION, VLM and BOTH
    :param vocabulary: the VLM's attribute values; default the person attributes
    :param meanings: the VLM's meanings; default the person attribute meanings
    :return: dict name -> AttributeSource
    :raises ValueError: for an unknown name, or the VLM on a robot without a vlm part (configuration errors, not to be
        ignored)
    """
    unknown = sorted(set(names) - {PEOPLE_RECOGNITION, VLM, BOTH})
    if unknown:
        raise ValueError("Unknown attribute source {}; the sources are {}".format(
            ", ".join(repr(n) for n in unknown), (PEOPLE_RECOGNITION, VLM, BOTH)))  # fmt: skip
    people_recognition, vlm_source = PeopleRecognitionSource(), None
    if VLM in names or BOTH in names:
        if not hasattr(robot, "vlm"):
            raise ValueError("The attribute source 'vlm' needs a robot with a vlm part; {} has none".format(
                getattr(robot, "robot_name", "the robot")))  # fmt: skip
        vlm_source = VlmSource(
            robot, vocabulary or person_attributes_to_describe(), meanings or PERSON_ATTRIBUTE_MEANINGS
        )
    made = {
        PEOPLE_RECOGNITION: people_recognition,
        VLM: vlm_source,
        BOTH: AgreeingSources([people_recognition, vlm_source]),
    }
    return {name: made[name] for name in set(names)}


def person_attribute_sources(robot):
    """
    The robot's source per person attribute: its configuration (robot.perception.person_attribute_sources, from
    skills.yaml) over DEFAULT_PERSON_ATTRIBUTE_SOURCES (all of a robot that configures none, or has no perception).

    :return: dict attribute -> AttributeSource; the parts are shared (make_sources)
    :raises ValueError: for an attribute that is not a person attribute, an unknown source name, or the VLM on a robot
        without a vlm part
    """
    configured = dict(DEFAULT_PERSON_ATTRIBUTE_SOURCES)
    configured.update(getattr(getattr(robot, "perception", None), "person_attribute_sources", None) or {})
    unknown = sorted(set(configured) - set(PERSON_ATTRIBUTES))
    if unknown:
        raise ValueError("Not person attributes in person_attribute_sources: {}".format(", ".join(unknown)))
    made = make_sources(robot, set(configured.values()))
    sources = {attribute: made[name] for attribute, name in configured.items()}
    rospy.logdebug("Person attribute sources: {}".format({a: s.name for a, s in sources.items()}))
    return sources

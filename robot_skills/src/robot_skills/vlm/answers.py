"""
What describe and check answer, and how a model's JSON becomes those answers.

Every attribute describe asks for is answered with a value of its list, OTHER (seen, but no value of the list fits; a
few words say what it is) or UNKNOWN (the picture does not show it). A check is answered YES, NO or UNKNOWN, with what
the model saw. A model's answer is read leniently: a value outside the list becomes OTHER with that value as its words,
a missing attribute UNKNOWN; only an answer that is no JSON object, or a check without a readable answer, is an error.
"""

import json
import re
from collections import namedtuple

#: The picture does not show it (hidden, cut off, too small, too dark): the model may not guess
UNKNOWN = "unknown"
#: Seen, but no value of the list fits; the answer's words say what it is
OTHER = "other"
#: The answers of a check
YES = "yes"
NO = "no"
CHECK_ANSWERS = (YES, NO, UNKNOWN)


class VlmAnswerError(ValueError):
    """A model's answer that is no JSON object, or not of the shape that was asked for"""


#: The answer for one attribute: value is a value of the attribute's list, OTHER or UNKNOWN; words say what it is when
#: the value is OTHER (e.g. AttributeAnswer("other", "red pliers")), and are empty otherwise
AttributeAnswer = namedtuple("AttributeAnswer", ["value", "words"])


class Description(object):
    """The answers of describe: one AttributeAnswer per attribute asked for, and the model's Completion"""

    def __init__(self, answers, completion=None, failure=None):
        """
        :param answers: dict attribute -> AttributeAnswer
        :param completion: llm_client Completion of the request (latency, tokens); None when there was none
        :param failure: why the model could not be asked or answered (no picture, no model server); None when it
            answered, also when it answered UNKNOWN
        """
        self.answers = answers
        self.completion = completion
        self.failure = failure

    @classmethod
    def unknown(cls, attributes, failure):
        """
        A description that knows nothing, because the model could not be asked or answered.

        >>> Description.unknown({"garment": ["jacket", "shirt"]}, "no picture of person-1")
        Description(garment=unknown; failed: no picture of person-1)
        """
        return cls({name: AttributeAnswer(UNKNOWN, "") for name in attributes}, failure=failure)

    def value(self, attribute):
        """
        The value answered for one attribute: a value of its list, OTHER or UNKNOWN.

        :raises KeyError: for an attribute that was not asked for
        """
        return self.answers[attribute].value

    def __repr__(self):
        return "Description({}{})".format(
            ", ".join(
                "{}={}".format(name, a.value if a.value != OTHER else "other ({})".format(a.words))
                for name, a in self.answers.items()
            ),
            "; failed: {}".format(self.failure) if self.failure else "",
        )


class CheckResult(object):
    """The answer of check: YES, NO or UNKNOWN, what the model saw, and the model's Completion"""

    def __init__(self, answer, seen="", completion=None, failure=None):
        """
        :param answer: YES, NO or UNKNOWN
        :param seen: what the model saw that decided it, in a sentence
        :param completion: llm_client Completion of the request; None when there was none
        :param failure: why the model could not be asked or answered; None when it answered, also UNKNOWN
        """
        self.answer = answer
        self.seen = seen
        self.completion = completion
        self.failure = failure

    @classmethod
    def unknown(cls, failure):
        """
        A check that knows nothing, because the model could not be asked or answered.

        >>> CheckResult.unknown("no camera image")
        CheckResult(unknown, ''; failed: no camera image)
        """
        return cls(UNKNOWN, failure=failure)

    def __repr__(self):
        return "CheckResult({}, {!r}{})".format(
            self.answer, self.seen, "; failed: {}".format(self.failure) if self.failure else ""
        )


def description_schema(attributes):
    """
    The JSON schema of describe's answer for these attributes: per attribute an object with its value (one of its list,
    OTHER or UNKNOWN) and words.

    Example: description_schema({"pose": ("sitting", "standing")}) ->
        {"type": "object", "properties": {"pose": {"type": "object", "properties": {
            "value": {"type": "string", "enum": ["sitting", "standing", "other", "unknown"]},
            "words": {"type": "string"}}, ...}}, "required": ["pose"], "additionalProperties": False}

    :param attributes: dict attribute -> its values
    :return: the schema, as a dict
    """
    properties = {}
    for name, values in attributes.items():
        properties[name] = {
            "type": "object",
            "properties": {
                "value": {"type": "string", "enum": list(values) + [OTHER, UNKNOWN]},
                "words": {"type": "string"},
            },
            "required": ["value", "words"],
            "additionalProperties": False,
        }
    return {"type": "object", "properties": properties, "required": list(attributes), "additionalProperties": False}


def check_schema():
    """
    The JSON schema of check's answer: first what the model saw, then yes, no or unknown (seeing first makes the model
    look before it answers).
    """
    return {
        "type": "object",
        "properties": {"seen": {"type": "string"}, "answer": {"type": "string", "enum": list(CHECK_ANSWERS)}},
        "required": ["seen", "answer"],
        "additionalProperties": False,
    }


def normalise(value):
    """
    A value as the lists write them: lower case, words joined by underscores.

    >>> normalise(" T-shirt ")
    't_shirt'
    >>> normalise("Raising Left Arm")
    'raising_left_arm'
    """
    return re.sub(r"[\s\-]+", "_", str(value).strip().lower())


def read_description(text, attributes):
    """
    The answers in a model's JSON for the attributes that were asked for.

    A value of the attribute's list is taken as it is (written in any case, with spaces or hyphens); OTHER and
    UNKNOWN too; any other value becomes OTHER with that value as its words; a missing attribute is UNKNOWN. A value
    given without its object ({"pose": "sitting"}) is accepted.

    >>> answers = read_description('{"pose": {"value": "Sitting", "words": ""}, "garment": {"value": "hoodie", '
    ...                            '"words": ""}}', {"pose": ("sitting",), "garment": ("sweater",), "gesture": ()})
    >>> answers["pose"], answers["garment"], answers["gesture"]
    (AttributeAnswer(value='sitting', words=''), AttributeAnswer(value='other', words='hoodie'), \
AttributeAnswer(value='unknown', words=''))

    :param text: the model's answer
    :param attributes: dict attribute -> its values, as asked
    :return: dict attribute -> AttributeAnswer, for every attribute asked
    :raises VlmAnswerError: when the answer is no JSON object
    """
    answer = _json_object(text)
    answers = {}
    for name, values in attributes.items():
        given = answer.get(name)
        if isinstance(given, dict):
            value, words = given.get("value"), given.get("words") or ""
        else:
            value, words = given, ""
        answers[name] = _attribute_answer(value, words, values)
    return answers


def read_check(text):
    """
    The answer in a model's JSON for a check: YES, NO or UNKNOWN (true and false read as yes and no), and what it saw.

    >>> read_check('{"seen": "both doors are shut", "answer": "No"}')
    CheckResult(no, 'both doors are shut')

    :param text: the model's answer
    :return: CheckResult, without a completion
    :raises VlmAnswerError: when the answer is no JSON object or has no readable answer
    """
    answer = _json_object(text)
    given = answer.get("answer")
    value = {True: YES, False: NO}.get(given) if isinstance(given, bool) else normalise(given or "")
    value = {"true": YES, "false": NO}.get(value, value)
    if value not in CHECK_ANSWERS:
        raise VlmAnswerError("A check must answer yes, no or unknown, got {!r}".format(given))
    return CheckResult(value, str(answer.get("seen") or "").strip())


def _attribute_answer(value, words, values):
    """The AttributeAnswer of one given value: from the list, OTHER, UNKNOWN, or OTHER with the value as its words"""
    words = str(words).strip()
    if value is None or str(value).strip() == "":
        return AttributeAnswer(UNKNOWN, "")
    normalised = normalise(value)
    if normalised == UNKNOWN:
        return AttributeAnswer(UNKNOWN, "")
    if normalised == OTHER:
        return AttributeAnswer(OTHER, words)
    for allowed in values:
        if normalise(allowed) == normalised:
            return AttributeAnswer(allowed, "")
    return AttributeAnswer(OTHER, words or str(value).strip())


def _json_object(text):
    """The JSON object a model answered; a model may wrap it in a Markdown code block"""
    stripped = (text or "").strip()
    fenced = re.match(r"^```(?:json)?\s*(.*?)\s*```$", stripped, re.DOTALL)
    if fenced:
        stripped = fenced.group(1)
    try:
        answer = json.loads(stripped)
    except ValueError:
        raise VlmAnswerError("The answer is no JSON: {!r}".format((text or "")[:200]))
    if not isinstance(answer, dict):
        raise VlmAnswerError("The answer is no JSON object: {!r}".format((text or "")[:200]))
    return answer

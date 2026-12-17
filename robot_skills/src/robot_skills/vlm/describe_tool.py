"""
describe: the attributes of one person or object in a camera image, from a vision-language model (GLOSSARY.md
Describe). Every attribute asked for is answered with a value of its list, OTHER (seen, but no value of the list fits;
a few words say what it is) or UNKNOWN (the picture does not show it). A model's answer is read leniently: a value
outside the list becomes OTHER with that value as its words, a missing attribute UNKNOWN.
"""

from collections import namedtuple

from llm_client import render_prompt

from . import views
from robocup_knowledge.detector_labels import normalize

from .answers import OTHER, UNKNOWN, read_json_object

#: The answer for one attribute: value is a value of the attribute's list, OTHER or UNKNOWN; words say what it is when
#: the value is OTHER (e.g. AttributeAnswer("other", "red pliers")), and are empty otherwise
AttributeAnswer = namedtuple("AttributeAnswer", ["value", "words"])


class DescribeResult(object):
    """The answers of describe: one AttributeAnswer per attribute asked for, and the model's Completion"""

    def __init__(self, answers, completion=None, failure=None, out_of_time=False, too_small_to_see=""):
        """
        :param answers: dict attribute -> AttributeAnswer
        :param completion: llm_client Completion of the request (latency, tokens); None when there was none
        :param failure: why the model could not be asked or answered (no picture, no model server); None when it
            answered, also when it answered UNKNOWN
        :param out_of_time: the request ran out of the time its caller gave (a failure, the caller's time ran out)
        :param too_small_to_see: set when the subject is too small in the picture to see anything (views.too_small,
            37t): the model was not asked and every answer is UNKNOWN. This is not a failure: nothing broke, there was
            just nothing to see. The text says why, e.g. "the subject is 10 pixels across, less than 16". Empty when
            the model was asked.
        """
        self.answers = answers
        self.completion = completion
        self.failure = failure
        self.out_of_time = out_of_time
        self.too_small_to_see = too_small_to_see

    @classmethod
    def unknown(cls, attributes, failure):
        """
        A result that knows nothing, because the model could not be asked or answered.

        >>> DescribeResult.unknown({"garment": ["jacket", "shirt"]}, "no picture of person-1")
        DescribeResult(garment=unknown; failed: no picture of person-1)

        :param attributes: dict attribute -> its values; anything else (a wrong call) gives no answers
        """
        names = attributes if isinstance(attributes, dict) else {}
        return cls({name: AttributeAnswer(UNKNOWN, "") for name in names}, failure=failure)

    def value(self, attribute):
        """
        The value answered for one attribute: a value of its list, OTHER or UNKNOWN.

        :raises KeyError: for an attribute that was not asked for
        """
        return self.answers[attribute].value

    def __repr__(self):
        answers = ", ".join("{}={}".format(name, a.value if a.value != OTHER else "other ({})".format(a.words))
                            for name, a in self.answers.items())  # fmt: skip
        note = "; failed: {}".format(self.failure) if self.failure else ""
        if not self.failure and self.too_small_to_see:
            note = "; {}".format(self.too_small_to_see)
        return "DescribeResult({}{})".format(answers, note)


def describe(
    job, config, image, attributes, subject, subject_region=None, view=views.CROP, meanings=None, timeout=None
):
    """
    Ask a VLM for the attributes of one person or object in a camera image.

    Example: describe(for_job("vlm"), load_vlm_config(), frame, person_attributes_to_describe(), "the person",
                      region(210, 40, 330, 470), meanings=PERSON_ATTRIBUTE_MEANINGS) ->
        DescribeResult(gesture=waving, pose=sitting, clothing_color=blue, garment=sweater)

    :param job: the model, e.g. llm_client.for_job("vlm")
    :param config: config.VlmConfig: the prompts and picture settings
    :param image: the camera image, numpy height x width x 3, BGR
    :param attributes: dict attribute -> its values (e.g. robot_smach_states' person_attributes_to_describe())
    :param subject: what is described, as the prompt names it, e.g. "the person", "the object"
    :param subject_region: the subject's sensor_msgs/RegionOfInterest in the image; None when the image shows only it
    :param view: views.CROP, CONTEXT or MARKED (WHOLE shows no subject)
    :param meanings: dict attribute -> what it means (e.g. PERSON_ATTRIBUTE_MEANINGS)
    :param timeout: seconds for the answer; default the job's
    :return: DescribeResult with an answer for every attribute; all UNKNOWN without asking when the subject is too
        small to see (views.too_small)
    :raises ValueError: for wrong attributes, the WHOLE view, or a view the region does not allow
    :raises llm_client.BackendError: when the model cannot answer
    :raises answers.VlmAnswerError: when its answer cannot be read
    """
    _check_attributes(attributes)
    if view == views.WHOLE:
        raise ValueError("describe is about one subject; the whole view shows none")
    small = views.too_small(config, image, subject_region)
    if small:  # the picture cannot show enough: an honest unknown, not a failure (37t)
        return DescribeResult({name: AttributeAnswer(UNKNOWN, "") for name in attributes}, too_small_to_see=small)
    picture = views.make_picture(config, image, view, subject_region, subject)
    completion = job.generate(
        config.describe.instructions,
        [{"role": "user", "content": describe_question(config, attributes, meanings, picture.where)}],
        describe_answer_schema(attributes),
        schema_name="description",
        images=[picture.jpeg],
        timeout=timeout,
    )
    return DescribeResult(read_describe_answer(completion.text, attributes), completion)


def describe_question(config, attributes, meanings=None, where=None):
    """
    The question of describe: where the subject is, then every attribute with what it means and its values.

    Example: describe_question(config, {"pose": ("sitting", "standing")}, {"pose": "whether the person sits or stands"},
                               "The picture shows the person.") ->
        "The picture shows the person.\\n\\nAttributes:\\n- pose (whether the person sits or stands): sitting, standing"

    :param config: config.VlmConfig
    :param attributes: dict attribute -> its values
    :param meanings: dict attribute -> what it means; attributes without one are only named
    :param where: the sentence that says where the subject is (views.Picture.where); None to leave it out
    """
    meanings = meanings or {}
    lines = ["- {}{}: {}".format(name, " ({})".format(meanings[name]) if meanings.get(name) else "", ", ".join(values))
             for name, values in attributes.items()]  # fmt: skip
    return render_prompt(config.describe.question, {"where": where or "", "attributes": "\n".join(lines)})


def describe_answer_schema(attributes):
    """
    The JSON schema the model's answer of describe must follow: per attribute an object with its value (one of its
    list, OTHER or UNKNOWN) and words.

    Example: describe_answer_schema({"pose": ("sitting", "standing")}) ->
        {"type": "object", "properties": {"pose": {"type": "object", "properties": {
            "value": {"type": "string", "enum": ["sitting", "standing", "other", "unknown"]},
            "words": {"type": "string"}}, ...}}, "required": ["pose"], "additionalProperties": False}
    """
    properties = {
        name: {
            "type": "object",
            "properties": {
                "value": {"type": "string", "enum": list(values) + [OTHER, UNKNOWN]},
                "words": {"type": "string"},
            },
            "required": ["value", "words"],
            "additionalProperties": False,
        }
        for name, values in attributes.items()
    }
    return {"type": "object", "properties": properties, "required": list(attributes), "additionalProperties": False}


def read_describe_answer(text, attributes):
    """
    The answers in a model's JSON for the attributes that were asked for.

    A value of the attribute's list is taken as it is (written in any case, with spaces or hyphens); OTHER and
    UNKNOWN too; any other value becomes OTHER with that value as its words; a missing attribute is UNKNOWN. A value
    given without its object ({"pose": "sitting"}) is accepted.

    >>> answers = read_describe_answer('{"pose": {"value": "Sitting", "words": ""}, "garment": {"value": "hoodie", '
    ...                                '"words": ""}}', {"pose": ("sitting",), "garment": ("sweater",), "gesture": ()})
    >>> answers["pose"], answers["garment"], answers["gesture"]
    (AttributeAnswer(value='sitting', words=''), AttributeAnswer(value='other', words='hoodie'), \
AttributeAnswer(value='unknown', words=''))

    :param text: the model's answer
    :param attributes: dict attribute -> its values, as asked
    :return: dict attribute -> AttributeAnswer, for every attribute asked
    :raises VlmAnswerError: when the answer is no JSON object
    """
    answer = read_json_object(text)
    answers = {}
    for name, values in attributes.items():
        given = answer.get(name)
        value, words = (given.get("value"), given.get("words") or "") if isinstance(given, dict) else (given, "")
        answers[name] = _attribute_answer(value, words, values)
    return answers


def _check_attributes(attributes):
    """Raise ValueError unless every attribute has a non-empty list of values, without OTHER or UNKNOWN"""
    if not isinstance(attributes, dict) or not attributes:
        raise ValueError("describe needs a dict of at least one attribute and its values, got {!r}".format(attributes))
    for name, values in attributes.items():
        if isinstance(values, str) or not values or not all(isinstance(v, str) for v in values):
            raise ValueError("The values of '{}' must be a non-empty list of words, got {!r}".format(name, values))
        if OTHER in values or UNKNOWN in values:
            raise ValueError("'{}' lists {} or {}, which every attribute has already".format(name, OTHER, UNKNOWN))


def _attribute_answer(value, words, values):
    """The AttributeAnswer of one given value: from the list, OTHER, UNKNOWN, or OTHER with the value as its words"""
    words = str(words).strip()
    if value is None or str(value).strip() == "":
        return AttributeAnswer(UNKNOWN, "")
    normalised = normalize(str(value))
    if normalised == UNKNOWN:
        return AttributeAnswer(UNKNOWN, "")
    if normalised == OTHER:
        return AttributeAnswer(OTHER, words)
    for allowed in values:
        if normalize(str(allowed)) == normalised:
            return AttributeAnswer(allowed, "")
    return AttributeAnswer(OTHER, words or str(value).strip())

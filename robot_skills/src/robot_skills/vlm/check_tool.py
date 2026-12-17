"""
check: the answer to one closed (yes-or-no) question about a camera image, from a vision-language model (GLOSSARY.md
Check): YES, NO or UNKNOWN (the picture does not show enough to tell), with what the model saw that decided it.
"""

from llm_client import render_prompt

from . import views
from robocup_knowledge.detector_labels import normalize

from .answers import NO, UNKNOWN, YES, VlmAnswerError, read_json_object

#: The answers of a check
CHECK_ANSWERS = (YES, NO, UNKNOWN)


class CheckResult(object):
    """The answer of check: YES, NO or UNKNOWN, what the model saw, and the model's Completion"""

    def __init__(self, answer, seen="", completion=None, failure=None, out_of_time=False):
        """
        :param answer: YES, NO or UNKNOWN
        :param seen: what the model saw that decided it, in a sentence
        :param completion: llm_client Completion of the request; None when there was none
        :param failure: why the model could not be asked or answered; None when it answered, also UNKNOWN
        :param out_of_time: the request ran out of the time its caller gave (a failure, the caller's time ran out)
        """
        self.answer = answer
        self.seen = seen
        self.completion = completion
        self.failure = failure
        self.out_of_time = out_of_time

    @classmethod
    def unknown(cls, failure):
        """
        A result that knows nothing, because the model could not be asked or answered.

        >>> CheckResult.unknown("no camera image")
        CheckResult(unknown, ''; failed: no camera image)
        """
        return cls(UNKNOWN, failure=failure)

    def __repr__(self):
        return "CheckResult({}, {!r}{})".format(
            self.answer, self.seen, "; failed: {}".format(self.failure) if self.failure else ""
        )


def check(job, config, image, question, subject=None, subject_region=None, view=None, timeout=None):
    """
    Ask a VLM one yes-or-no question about a camera image.

    Example: check(for_job("vlm"), load_vlm_config(), frame, "is the cabinet open?", "the cabinet",
                   region(100, 20, 400, 470)) -> CheckResult(no, 'Both doors of the cabinet are closed.')

    :param job: the model, e.g. llm_client.for_job("vlm")
    :param config: config.VlmConfig: the prompts and picture settings
    :param image: the camera image, numpy height x width x 3, BGR
    :param question: a closed question, e.g. "is the cabinet open?"
    :param subject: what the question is about, as the prompt names it; needed with a region
    :param subject_region: the subject's sensor_msgs/RegionOfInterest in the image; None for the whole image
    :param view: views.CROP, CONTEXT, MARKED or WHOLE; default CONTEXT with a region, else WHOLE
    :param timeout: seconds for the answer; default the job's
    :return: CheckResult; UNKNOWN without asking when the subject is too small to see (views.too_small)
    :raises ValueError: for an empty question, a region without a subject, or a view the region does not allow
    :raises llm_client.BackendError: when the model cannot answer
    :raises answers.VlmAnswerError: when its answer cannot be read
    """
    if not question or not question.strip():
        raise ValueError("check needs a question")
    if subject_region is not None and not subject:
        raise ValueError("check with a region needs the subject it shows")
    if view is None:
        view = views.CONTEXT if subject_region is not None else views.WHOLE
    small = views.too_small(config, image, subject_region) if subject_region is not None else None
    if small:  # the picture cannot show enough: an honest unknown, not a failure (37t)
        return CheckResult(UNKNOWN, small)
    picture = views.make_picture(config, image, view, subject_region, subject)
    completion = job.generate(
        config.check.instructions,
        [{"role": "user", "content": check_question(config, question.strip(), picture.where)}],
        check_answer_schema(),
        schema_name="check",
        images=[picture.jpeg],
        timeout=timeout,
    )
    result = read_check_answer(completion.text)
    result.completion = completion
    return result


def check_question(config, question, where=None):
    """
    The question of check as the model gets it: where the subject is, then the question.

    Example: check_question(config, "is the cabinet open?", "The cabinet is inside the cyan box.") ->
        "The cabinet is inside the cyan box.\\n\\nQuestion: is the cabinet open?"

    :param config: config.VlmConfig
    :param question: the closed question
    :param where: the sentence that says where the subject is; None for the whole image
    """
    return render_prompt(config.check.question, {"where": where or "", "question": question})


def check_answer_schema():
    """
    The JSON schema the model's answer of check must follow: first what the model saw, then yes, no or unknown (seeing
    first makes the model look before it answers).
    """
    return {
        "type": "object",
        "properties": {"seen": {"type": "string"}, "answer": {"type": "string", "enum": list(CHECK_ANSWERS)}},
        "required": ["seen", "answer"],
        "additionalProperties": False,
    }


def read_check_answer(text):
    """
    The answer in a model's JSON for a check: YES, NO or UNKNOWN (true and false read as yes and no), and what it saw.

    >>> read_check_answer('{"seen": "both doors are shut", "answer": "No"}')
    CheckResult(no, 'both doors are shut')

    :param text: the model's answer
    :return: CheckResult, without a completion
    :raises VlmAnswerError: when the answer is no JSON object or has no readable answer
    """
    answer = read_json_object(text)
    given = answer.get("answer")
    value = {True: YES, False: NO}.get(given) if isinstance(given, bool) else normalize(str(given or ""))
    value = {"true": YES, "false": NO}.get(value, value)
    if value not in CHECK_ANSWERS:
        raise VlmAnswerError("A check must answer yes, no or unknown, got {!r}".format(given))
    return CheckResult(value, str(answer.get("seen") or "").strip())

"""
describe and check: one question about a camera image to a vision-language model (GLOSSARY.md Describe, Check).

They take the model as a `job` (llm_client.for_job("vlm"), or anything with its generate method), so a test passes
a fake one and the photo evaluation any model, and the robot's prompts and picture settings as a `config`
(config.load_vlm_config(), from the bringup). Failures are raised: llm_client's BackendError (no server, timeout) and
VlmAnswerError (an answer that cannot be read). The robot part turns them into UNKNOWN; an evaluation counts them.
"""

from . import answers, prompts, views


def describe(job, config, image, attributes, subject, box=None, view=views.CROP, meanings=None, timeout=None):
    """
    Ask a VLM for the attributes of one person or object in a camera image.

    Example: describe(for_job("vlm"), load_vlm_config(), frame, person_attributes_to_describe(), "the person",
                      Box(210, 40, 330, 470), meanings=PERSON_ATTRIBUTE_MEANINGS) ->
        Description(gesture=waving, pose=sitting, clothing_color=blue, garment=sweater)

    :param job: the model, e.g. llm_client.for_job("vlm")
    :param config: config.VlmConfig: the prompts and picture settings
    :param image: the camera image, numpy height x width x 3, BGR
    :param attributes: dict attribute -> its values (e.g. robot_smach_states' person_attributes_to_describe())
    :param subject: what is described, as the prompt names it, e.g. "the person", "the object"
    :param box: the subject's views.Box in the image; None when the image shows only the subject
    :param view: views.CROP, CONTEXT or MARKED (WHOLE shows no subject)
    :param meanings: dict attribute -> what it means (e.g. PERSON_ATTRIBUTE_MEANINGS)
    :param timeout: seconds for the answer; default the job's
    :return: answers.Description with an answer for every attribute asked
    :raises ValueError: for no attributes, the WHOLE view, or a view the box does not allow
    :raises llm_client.BackendError: when the model cannot answer
    :raises answers.VlmAnswerError: when its answer cannot be read
    """
    if not attributes:
        raise ValueError("describe needs at least one attribute")
    if view == views.WHOLE:
        raise ValueError("describe is about one subject; the whole view shows none")
    picture = views.make_picture(config, image, view, box, subject)
    question = prompts.describe_question(config, attributes, meanings, picture.where)
    completion = job.generate(
        config.describe.instructions,
        [{"role": "user", "content": question}],
        answers.description_schema(attributes),
        schema_name="description",
        images=[picture.jpeg],
        timeout=timeout,
    )
    return answers.Description(answers.read_description(completion.text, attributes), completion)


def check(job, config, image, statement, subject=None, box=None, view=None, timeout=None):
    """
    Ask a VLM whether one statement holds in a camera image.

    Example: check(for_job("vlm"), load_vlm_config(), frame, "the cabinet is open", "the cabinet", Box(100, 20, 400, 470))
        ->
        CheckResult(no, 'Both doors of the cabinet are closed.')

    :param job: the model, e.g. llm_client.for_job("vlm")
    :param config: config.VlmConfig: the prompts and picture settings
    :param image: the camera image, numpy height x width x 3, BGR
    :param statement: what should hold, as a sentence, e.g. "the cabinet is open"
    :param subject: what the statement is about, as the prompt names it; needed with a box
    :param box: the subject's views.Box in the image; None for a statement about the whole image
    :param view: views.CROP, CONTEXT, MARKED or WHOLE; default CONTEXT with a box, else WHOLE
    :param timeout: seconds for the answer; default the job's
    :return: answers.CheckResult
    :raises ValueError: for an empty statement, a box without a subject, or a view the box does not allow
    :raises llm_client.BackendError: when the model cannot answer
    :raises answers.VlmAnswerError: when its answer cannot be read
    """
    if not statement or not statement.strip():
        raise ValueError("check needs a statement")
    if box is not None and not subject:
        raise ValueError("check with a box needs the subject it shows")
    if view is None:
        view = views.CONTEXT if box is not None else views.WHOLE
    picture = views.make_picture(config, image, view, box, subject or "the subject")
    completion = job.generate(
        config.check.instructions,
        [{"role": "user", "content": prompts.check_question(config, statement.strip(), picture.where)}],
        answers.check_schema(),
        schema_name="check",
        images=[picture.jpeg],
        timeout=timeout,
    )
    result = answers.read_check(completion.text)
    result.completion = completion
    return result

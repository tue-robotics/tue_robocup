"""
The VLM's prompts and picture settings, read from the robot's bringup (<robot>_bringup/parameters/llm/: vlm.yaml,
vlm_describe.md, vlm_check.md, vlm_views.md, vlm_person_questions.md), so that the robot and the photo evaluation ask
the same, and both are changed in one place.
"""

from collections import namedtuple

import yaml
from llm_client import SettingsError, llm_config_file, load_prompt, prompt_parts, render_prompt

from .answers import OTHER, UNKNOWN
from .views import SUBJECT_VIEWS

SETTINGS_FILE = "vlm.yaml"
DESCRIBE_FILE = "vlm_describe.md"
CHECK_FILE = "vlm_check.md"
VIEWS_FILE = "vlm_views.md"
PERSON_QUESTIONS_FILE = "vlm_person_questions.md"

#: A tool's prompt: its instructions (the same for every request) and the template of its question
Prompt = namedtuple("Prompt", ["instructions", "question"])

#: What describe and check need besides the model: the Prompt of each tool, the template of each view's sentence that
#: says where the subject is (view -> template), and the picture settings of vlm.yaml
VlmConfig = namedtuple(
    "VlmConfig",
    [
        "describe",
        "check",
        "where",
        "crop_margin",
        "crop_margin_pixels",
        "context_scale",
        "mark_colour",
        "mark_name",
        "min_subject_side",
        "min_long_side",
        "jpeg_quality",
        "max_picture_age",
        "min_visible_part",
        "tf_timeout",
        "subjects",
    ],
)

#: The kinds of subject the robot describes, each with its own picture age and words (vlm.yaml)
SUBJECT_KINDS = ("person", "object")

#: The placeholders each template may use
DESCRIBE_QUESTION_VALUES = ("where", "attributes")
CHECK_QUESTION_VALUES = ("where", "question")
WHERE_VALUES = ("subject", "Subject", "mark_name")


def load_vlm_config(environ=None):
    """
    The robot's VLM configuration, from its bringup.

    Example: load_vlm_config() -> VlmConfig(describe=Prompt(instructions='You look at pictures from the camera ...',
        question='{{where}}\\n\\nAttributes:\\n{{attributes}}'), ..., crop_margin=0.1, ..., min_long_side=448, ...)

    :param environ: process environment (ROBOT_BRINGUP_PATH), default os.environ
    :return: VlmConfig
    :raises llm_client.SettingsError: when a file is missing, or has a missing setting or an unknown placeholder
    """

    settings = yaml.safe_load(llm_config_file(SETTINGS_FILE, environ=environ).read_text()) or {}
    where = prompt_parts(load_prompt(VIEWS_FILE, environ=environ))
    for view in SUBJECT_VIEWS:
        _check_template(where.get(view), WHERE_VALUES, "{} '## {}'".format(VIEWS_FILE, view))
    try:
        views, picture = settings["views"], settings["picture"]
        return VlmConfig(
            describe=_prompt(load_prompt(DESCRIBE_FILE, environ=environ), DESCRIBE_FILE, DESCRIBE_QUESTION_VALUES),
            check=_prompt(load_prompt(CHECK_FILE, environ=environ), CHECK_FILE, CHECK_QUESTION_VALUES),
            where=where,
            crop_margin=float(views["crop_margin"]),
            crop_margin_pixels=int(views["crop_margin_pixels"]),
            context_scale=float(views["context_scale"]),
            mark_colour=tuple(int(c) for c in views["mark_colour"]),
            mark_name=str(views["mark_name"]),
            min_subject_side=int(views["min_subject_side"]),
            min_long_side=int(picture["min_long_side"]),
            jpeg_quality=int(picture["jpeg_quality"]),
            max_picture_age=_picture_ages(picture["max_age"]),
            min_visible_part=float(views["min_visible_part"]),
            tf_timeout=float(picture["tf_timeout"]),
            subjects=_per_kind(settings["subjects"], "subjects", str),
        )
    except (KeyError, TypeError, ValueError) as e:
        raise SettingsError("{} lacks or has a wrong setting: {}".format(SETTINGS_FILE, e))


def load_person_questions(attributes, environ=None):
    """
    The robot's yes-or-no question about a person for each attribute, from its bringup (LLM_PLANNING_DISCUSSION.md
    37w); {{value}} is the wanted value as the robot says it.

    Example: load_person_questions(["gesture", "garment"]) -> {"gesture": "Is the person {{value}}?", "garment": "Is the
        outermost garment on the person's upper body a {{value}}?"}

    :param attributes: the attributes that need a question (robot_smach_states' PERSON_ATTRIBUTES)
    :param environ: process environment (ROBOT_BRINGUP_PATH), default os.environ
    :return: dict attribute -> question template
    :raises llm_client.SettingsError: when the file is missing, or an attribute's question is missing or has another
        placeholder
    """
    questions = prompt_parts(load_prompt(PERSON_QUESTIONS_FILE, environ=environ))
    for attribute in attributes:
        _check_template(questions.get(attribute), ("value",), "{} '## {}'".format(PERSON_QUESTIONS_FILE, attribute))
    return {attribute: questions[attribute] for attribute in attributes}


def fill_person_question(template, value):
    """
    A question of load_person_questions with the wanted value filled in.

    >>> fill_person_question("Is the person {{value}}?", "raising their left arm")
    'Is the person raising their left arm?'
    """
    return render_prompt(template, {"value": value})


def _per_kind(values, name, convert):
    """
    A setting with one value per kind of subject (SUBJECT_KINDS), each converted.

    >>> _per_kind({"person": "the person", "object": "the object"}, "subjects", str)
    {'person': 'the person', 'object': 'the object'}

    :raises ValueError: a kind missing or another kind
    """
    if not isinstance(values, dict) or set(values) != set(SUBJECT_KINDS):
        raise ValueError("{} needs a value for each of {}, has {!r}".format(name, SUBJECT_KINDS, values))
    return {kind: convert(values[kind]) for kind in SUBJECT_KINDS}


def _picture_ages(ages):
    """
    How long ED's picture of a person and of an object counts, in seconds (vlm.yaml picture.max_age); .inf: always.

    >>> _picture_ages({"person": 5, "object": float("inf")})
    {'person': 5.0, 'object': inf}

    :raises ValueError: a kind missing, another kind, or a negative age
    """
    ages = _per_kind(ages, "picture.max_age", float)
    if min(ages.values()) < 0:
        raise ValueError("picture.max_age cannot be negative: {}".format(ages))
    return ages


def _prompt(text, name, question_values):
    """The Prompt of a tool's file: its instructions filled with the answer values, its question checked"""
    parts = prompt_parts(text)
    _check_template(parts.get("instructions"), ("other", "unknown"), "{} '## instructions'".format(name))
    _check_template(parts.get("question"), question_values, "{} '## question'".format(name))
    return Prompt(render_prompt(parts["instructions"], {"other": OTHER, "unknown": UNKNOWN}), parts["question"])


def _check_template(template, names, where):
    """Raise SettingsError when the template is missing or uses a placeholder other than names"""
    if not template:
        raise SettingsError("{} is missing or empty".format(where))
    try:
        render_prompt(template, {name: "" for name in names})
    except SettingsError as e:
        raise SettingsError("{}: {}".format(where, e))

"""
What describe and check have in common in their answers: the answer values and reading a model's JSON.
"""

import json
import re

#: The picture does not show it (hidden, cut off, too small, too dark): the model may not guess
UNKNOWN = "unknown"
#: Seen, but no value of the list fits; the answer's words say what it is
OTHER = "other"
#: The answers of a check
YES = "yes"
NO = "no"


def truth(answer):
    """
    A check's answer as a truth value: True for yes, False for no, None when the model could not tell (unknown).

    >>> truth("yes"), truth("no"), truth("unknown")
    (True, False, None)
    """
    return {YES: True, NO: False}.get(answer)


class VlmAnswerError(ValueError):
    """A model's answer that is no JSON object, or not of the shape that was asked for"""


def normalise(value):
    """
    A value as the lists write them: lower case, words joined by underscores.

    >>> normalise(" T-shirt "), normalise("Raising Left Arm")
    ('t_shirt', 'raising_left_arm')
    """
    return re.sub(r"[\s\-]+", "_", str(value).strip().lower())


def read_json_object(text):
    """
    The JSON object a model answered; a model may wrap it in a Markdown code block.

    >>> read_json_object('```json\\n{"answer": "yes"}\\n```')
    {'answer': 'yes'}

    :raises VlmAnswerError: when the answer is no JSON object
    """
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

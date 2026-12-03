"""
The instructions and questions describe and check send to the model.

The instructions are the same for every request of a tool (the model server then reuses its cache of them); what varies
(the attributes, the statement, where the subject is) is in the user's turn. The same text goes to every model: a model
is compared on the same question, never on one tuned for it.
"""

from .answers import OTHER, UNKNOWN

DESCRIBE_INSTRUCTIONS = """\
You look at pictures from the camera of a household service robot and describe one person or object for the robot.

For every attribute you are asked about, choose exactly one of its listed values as "value":
- a listed value when it fits what you see;
- "{other}" when you can see it but no listed value fits; then write in "words" what it is, in at most five words \
(for example "red pliers");
- "{unknown}" when the picture does not show it: hidden, cut off, blurred or too small. Never guess.
"words" stays empty unless the value is "{other}".

Left and right are always a person's own left and right, not the picture's.""".format(other=OTHER, unknown=UNKNOWN)

CHECK_INSTRUCTIONS = """\
You look at pictures from the camera of a household service robot and tell the robot whether one statement about the \
picture is true.

First write in "seen", in one short sentence, what you see that decides it. Then answer:
- "yes" when the statement is true;
- "no" when it is false;
- "{unknown}" when the picture does not show enough to tell: hidden, cut off, blurred, too small or too dark. Never \
guess.

Left and right are always a person's own left and right, not the picture's.""".format(unknown=UNKNOWN)


def describe_question(attributes, meanings=None, where=None):
    """
    The user's turn of describe: where the subject is, then every attribute with what it means and its values.

    Example: describe_question({"pose": ("sitting", "standing")}, {"pose": "whether the person sits or stands"},
                               "The picture shows the person.") ->
        "The picture shows the person.\\n\\nAttributes:\\n- pose (whether the person sits or stands): sitting, standing"

    :param attributes: dict attribute -> its values
    :param meanings: dict attribute -> what it means; attributes without one are only named
    :param where: the sentence that says where the subject is (views.Picture.where); None to leave it out
    :return: the text
    """
    meanings = meanings or {}
    lines = []
    for name, values in attributes.items():
        meaning = " ({})".format(meanings[name]) if meanings.get(name) else ""
        lines.append("- {}{}: {}".format(name, meaning, ", ".join(values)))
    return "{}Attributes:\n{}".format(where + "\n\n" if where else "", "\n".join(lines))


def check_question(statement, where=None):
    """
    The user's turn of check: where the subject is, then the statement.

    Example: check_question("the cabinet is open", "The cabinet is inside the cyan box.") ->
        "The cabinet is inside the cyan box.\\n\\nStatement: the cabinet is open"
    """
    return "{}Statement: {}".format(where + "\n\n" if where else "", statement)

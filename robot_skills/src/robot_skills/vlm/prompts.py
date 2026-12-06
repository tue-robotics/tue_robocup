"""
The questions describe and check send to the model, filled in from the templates of the robot's prompt files
(config.VlmConfig; the files are in the bringup). The instructions are the same for every request of a tool (the model
server then reuses its cache of them); what varies (the attributes, the statement, where the subject is) is in the
question. The same text goes to every model: a model is compared on the same question, never on one tuned for it.
"""

from llm_client import render_prompt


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
    :return: the text
    """
    meanings = meanings or {}
    lines = []
    for name, values in attributes.items():
        meaning = " ({})".format(meanings[name]) if meanings.get(name) else ""
        lines.append("- {}{}: {}".format(name, meaning, ", ".join(values)))
    return render_prompt(config.describe.question, {"where": where or "", "attributes": "\n".join(lines)})


def check_question(config, statement, where=None):
    """
    The question of check: where the subject is, then the statement.

    Example: check_question(config, "the cabinet is open", "The cabinet is inside the cyan box.") ->
        "The cabinet is inside the cyan box.\\n\\nStatement: the cabinet is open"

    :param config: config.VlmConfig
    :param statement: what should hold
    :param where: the sentence that says where the subject is; None for the whole image
    :return: the text
    """
    return render_prompt(config.check.question, {"where": where or "", "statement": statement})

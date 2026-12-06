"""
Whether an entity, or another description, fits a description.

A description is what a step of a task says about the object it needs, without naming one entity: {'type': 'coke'}
asks for a coke, {'category': 'drink'} for any drink. HERO picks the entity that fits when it sees what is there.

There are three rules, so that every action decides "does this fit" the same way:

- entity_matches: while the task runs, does a seen entity fit the description? Used by Find.
- description_satisfies: while the task is set up, before anything is seen, does the object that an earlier step
  will hold fit what a later step asks for? Used by pick-up, hand-over and place to decide whether they still need
  to fetch the object.
- people_recognition_verdict: does a seen person fit one attribute value of a description ("waving"), judged from the
  people pipeline's tags, posture and shirt colours? It is the people_recognition source of
  robot_smach_states.util.attribute_sources, which decides per attribute who judges a person.

Example, "find a drink on the dinner table and give it to me", with the object list saying coke is a drink:

- entity_matches, while HERO looks at the table: an entity of type 'coke' fits {'category': 'drink'}, and so does one
  of type 'drink' (the detector only knew "a bottle"); one of type 'apple' does not.
      entity_matches('coke', {'category': 'drink'}, knowledge)  -> True
      entity_matches('apple', {'category': 'drink'}, knowledge) -> False
- description_satisfies, while the task is set up: the hand-over asks for {'category': 'drink'}, the find before it
  will give {'category': 'drink'}, so nothing more has to be fetched. Had the hand-over asked for {'type': 'coke'},
  the found drink might be a water, so HERO must still fetch a coke.
      description_satisfies({'category': 'drink'}, {'category': 'drink'}, knowledge) -> True
      description_satisfies({'category': 'drink'}, {'type': 'coke'}, knowledge)      -> False

Descriptions are dicts, or objects with the same attributes (the action server's EntityDescription). Names are
compared without regard to case, because the action server lowercases the whole task.

spoken_name gives the name the robot uses for a seen entity when it speaks or asks about it ("the kitchen cabinet").
"""

import re


def _get(description, key):
    """The value of a key of a description, as a dict or as an object; None when it has none"""
    if description is None:
        return None
    if isinstance(description, dict):
        value = description.get(key)
    else:
        value = getattr(description, key, None)
    return value or None


def _same(a, b):
    return a is not None and b is not None and str(a).lower() == str(b).lower()


def _category_of(knowledge, object_type):
    try:
        return knowledge.get_object_category(object_type)
    except Exception:  # unknown name, or knowledge without object categories
        return None


def entity_matches(entity_type, description, knowledge):
    """
    Whether an entity of this type fits the description.

    - A type asks for exactly that type: an entity of type 'coke' fits {'type': 'coke'}; an entity of type 'drink'
      (the detector could only tell the category) does not.
    - A category asks for an object of it, or an entity that is only known by the category: entities of type 'coke'
      and of type 'drink' both fit {'category': 'drink'}; one of type 'apple' does not.
    - A description without type or category fits nothing.

    >>> from types import SimpleNamespace
    >>> knowledge = SimpleNamespace(get_object_category={'coke': 'drink', 'apple': 'food'}.get)
    >>> [entity_matches(t, {'category': 'drink'}, knowledge) for t in ('coke', 'drink', 'apple', '')]
    [True, True, False, False]
    >>> [entity_matches(t, {'type': 'coke'}, knowledge) for t in ('coke', 'Coke', 'drink')]
    [True, True, False]

    :param entity_type: the type of the entity in the world model; empty when it has none
    :param description: dict (or object) with 'type' and/or 'category'
    :param knowledge: the 'common' knowledge of the environment (get_object_category)
    :return: True when the entity fits
    """
    wanted_type = _get(description, "type")
    if wanted_type is not None:
        return _same(entity_type, wanted_type)
    wanted_category = _get(description, "category")
    if wanted_category is not None:
        return bool(entity_type) and (_same(entity_type, wanted_category) or
                                      _same(_category_of(knowledge, entity_type), wanted_category))
    return False


def description_satisfies(held, wanted, knowledge):
    """
    Whether an object known by the description 'held' certainly fits the description 'wanted'. Used while a task is
    set up, when it is not yet known which entity an earlier step will pick up, only how it was described.

    - held {'type': 'coke'} fits wanted {'type': 'coke'} and wanted {'category': 'drink'} (coke is a drink);
    - held {'category': 'drink'} fits wanted {'category': 'drink'}, but not wanted {'type': 'coke'}: it may be
      another drink, so the coke still has to be fetched;
    - nothing fits a wanted description without type or category, and an empty held description fits nothing.
    - a wanted description with an id asks for one particular object the robot saw before (e.g. from memory), so only
      a held description with that same id fits it. Wanted {'id': 'e3f1', 'type': 'apple'} is fitted by held
      {'id': 'e3f1', 'type': 'apple'}, but not by held {'type': 'apple'} (some apple, not necessarily e3f1), nor by
      held {'id': 'a7b2', 'type': 'apple'} (a different apple).

    >>> from types import SimpleNamespace
    >>> knowledge = SimpleNamespace(get_object_category={'coke': 'drink', 'apple': 'food'}.get)
    >>> description_satisfies({'type': 'coke'}, {'category': 'drink'}, knowledge)
    True
    >>> description_satisfies({'category': 'drink'}, {'type': 'coke'}, knowledge)
    False
    >>> description_satisfies({'category': 'drink'}, {'category': 'food'}, knowledge)
    False
    >>> description_satisfies({'id': 'e3f1', 'type': 'apple'}, {'id': 'e3f1', 'type': 'apple'}, knowledge)
    True
    >>> description_satisfies({'type': 'apple'}, {'id': 'e3f1', 'type': 'apple'}, knowledge)
    False
    >>> description_satisfies({'id': 'a7b2', 'type': 'apple'}, {'id': 'e3f1', 'type': 'apple'}, knowledge)
    False

    :param held: dict (or object) with 'type' and/or 'category' of the object an earlier step provides, and its 'id'
        when that is known
    :param wanted: dict (or object) with 'type' and/or 'category' that this step asks for, and an 'id' when it asks
        for one object the robot saw before
    :param knowledge: the 'common' knowledge of the environment (get_object_category)
    :return: True when every object fitting 'held' also fits 'wanted'
    """
    wanted_id = _get(wanted, "id")
    if wanted_id is not None:
        return _get(held, "id") == wanted_id
    held_type = _get(held, "type")
    if held_type is not None:
        return entity_matches(held_type, wanted, knowledge)
    held_category = _get(held, "category")
    wanted_type, wanted_category = _get(wanted, "type"), _get(wanted, "category")
    return held_category is not None and wanted_type is None and _same(held_category, wanted_category)


def spoken_name(entity, knowledge):
    """
    The name the robot uses for a seen entity when it speaks or asks about it: "the fridge", "the kitchen cabinet".

    Only a name the environment knows (its objects, categories, furniture and rooms) is used: the entity's type
    ("coke"), else its id ("kitchen_cabinet"), else its id without the number the world model added ("cup-2"). None when
    none of these is known: a door typed "waypoint", an object with a generated id and no type.

    >>> from types import SimpleNamespace
    >>> knowledge = SimpleNamespace(object_names=[], object_categories=[], location_names=["kitchen_cabinet"],
    ...                             location_rooms=[])
    >>> spoken_name(SimpleNamespace(uuid="kitchen_cabinet", etype="furniture"), knowledge)
    'kitchen cabinet'

    :param entity: ed Entity
    :param knowledge: the environment's robocup_knowledge
    :return: the name, underscores as spaces, or None
    """
    names = (set(knowledge.object_names) | set(knowledge.object_categories) | set(knowledge.location_names)
             | set(knowledge.location_rooms))  # fmt: skip
    uuid = getattr(entity, "uuid", None) or ""
    for candidate in (getattr(entity, "etype", None), uuid, re.sub(r"-\d+$", "", uuid)):
        if candidate and candidate in names:
            return candidate.replace("_", " ")
    return None


#: The colours a description can name, of a person's clothes or of an object (one list for both; the rulebook's colours
#: plus green, brown, purple and pink)
COLOURS = ("black", "blue", "brown", "gray", "green", "orange", "pink", "purple", "red", "white", "yellow")

#: What each attribute of an object means, for whoever has to judge it from a picture (the VLM). type and category are
#: those of a description; color the main colour, from COLOURS
OBJECT_ATTRIBUTE_MEANINGS = {
    "type": "which object of the list it is",
    "category": "which group of objects it belongs to",
    "color": "its main colour",
}


def object_attributes_to_describe(knowledge, color=False):
    """
    The attributes of an object and their values as describing an object answers them: its type and category from the
    environment's object list, and its colour when asked (a command may describe an object by its colour).

    Example, with impuls: object_attributes_to_describe(knowledge, color=True) ->
        {"type": ("apple", "banana", ..., "water"), "category": ("cleaning_stuff", ..., "snack"),
         "color": ("black", "blue", ..., "yellow")}

    :param knowledge: the 'common' knowledge of the environment (object_names, object_categories)
    :param color: whether to ask for the colour
    :return: dict attribute -> tuple of values, sorted (the same text in every request)
    """
    attributes = {"type": tuple(sorted(knowledge.object_names)), "category": tuple(sorted(knowledge.object_categories))}
    if color:
        attributes["color"] = COLOURS
    return attributes


# ---------------------------------------------------------------------------------------------------------------------
# People
#
# A person is described by attributes with values from the rulebook's lists (GPSR command generator): "the waving
# person" is {'gesture': 'waving'}, "the person in the red shirt who is sitting" is {'clothing_color': 'red',
# 'pose': 'sitting'}. People perception (people_recognition) gives each person tags, a posture and shirt colours; this
# is where those are compared with the attributes.

#: Every attribute of a person, with its allowed values (the planner's schema offers exactly these)
PERSON_ATTRIBUTES = {
    "gesture": ("waving", "raising_left_arm", "raising_right_arm", "pointing_left", "pointing_right"),
    "pose": ("sitting", "standing", "lying"),
    "clothing_color": COLOURS,
    "garment": ("blouse", "coat", "jacket", "shirt", "sweater", "t_shirt"),
}

#: What each attribute of a person means, for whoever has to judge it from a picture (the VLM)
PERSON_ATTRIBUTE_MEANINGS = {
    "gesture": (
        "what the person does with their arms; left and right are the person's own; waving rather than a raised arm "
        "when both fit"
    ),
    "pose": "whether the person sits, stands or lies",
    "clothing_color": "the main colour of the garment",
    "garment": "the outermost garment on the upper body",
}

#: The gesture of a person who makes none. A description never asks for it; describing a person may answer it.
NO_GESTURE = "none"


def person_attributes_to_describe():
    """
    The attributes of a person and their values as describing a person answers them: those of PERSON_ATTRIBUTES, and
    for gesture also NO_GESTURE (seen, no gesture), which differs from not knowing.

    Example: person_attributes_to_describe()["gesture"] -> ("waving", ..., "pointing_right", "none")

    :return: dict attribute -> tuple of values
    """
    attributes = dict(PERSON_ATTRIBUTES)
    attributes["gesture"] = PERSON_ATTRIBUTES["gesture"] + (NO_GESTURE,)
    return attributes


# Tags of people_recognition per gesture or pose. One camera image cannot tell waving from a raised arm, so waving is
# either arm raised. L and R are the person's own arms; PointingLeft/PointingRight are directions as the person sees it.
_GESTURE_TAGS = {"waving": {"lwaving", "rwaving"}, "raising_left_arm": {"lwaving"},
                 "raising_right_arm": {"rwaving"}, "pointing_left": {"pointingleft"},
                 "pointing_right": {"pointingright"}}
_POSE_TAGS = {"sitting": {"lsitting", "rsitting"}, "lying": {"llaying", "rlaying"}}
_COLOR_NAMES = {"gray": {"gray", "grey"}}


def _lower_set(values):
    return {str(v).lower() for v in (values or [])}


#: The attributes the people pipeline can judge: it has no garment classifier, only shirt colours
PEOPLE_RECOGNITION_ATTRIBUTES = ("gesture", "pose", "clothing_color")


def people_recognition_verdict(person_properties, name, value):
    """
    Whether a person fits one attribute value, judged from the people pipeline's tags, posture and shirt colours: True,
    False, or None when it cannot tell (an attribute not in PEOPLE_RECOGNITION_ATTRIBUTES; a pose when no posture was
    measured).

    >>> from types import SimpleNamespace
    >>> waving = SimpleNamespace(tags=['RWaving'], posture='sitting', shirt_colors=['grey', 'blue'])
    >>> [people_recognition_verdict(waving, *a) for a in [('gesture', 'waving'), ('gesture', 'raising_left_arm'),
    ...                                                    ('clothing_color', 'gray'), ('garment', 'jacket')]]
    [True, False, True, None]

    :param person_properties: the person_properties of a person entity (ed_python PersonProperties: tags, posture,
        shirt_colors); None when perception gave none (then nothing it could check fits)
    :param name: the attribute, see PERSON_ATTRIBUTES
    :param value: the wanted value
    :return: True, False or None
    """
    value = str(value).lower()
    if name not in PEOPLE_RECOGNITION_ATTRIBUTES:
        return None
    if person_properties is None:  # perception told nothing about them: do not take them for "the waving one"
        return False
    tags = _lower_set(getattr(person_properties, "tags", None))
    if name == "gesture":
        return bool(tags & _GESTURE_TAGS.get(value, set()))
    if name == "pose":
        posture = str(getattr(person_properties, "posture", "") or "").lower()
        if posture:
            return posture == value
        if value in _POSE_TAGS:
            return bool(tags & _POSE_TAGS[value])
        return None  # 'standing' needs a measured posture
    return bool(_lower_set(getattr(person_properties, "shirt_colors", None)) & _COLOR_NAMES.get(value, {value}))

__author__ = 'rokus'

# ROS
import smach
import rospy

# TU/e Robotics
from robot_skills.classification_result import ClassificationResult
from robot_smach_states.world_model.world_model import Inspect
from ..util.designators import FuncDesignator, VariableDesignator
from ..utility import CheckBool
from ..util.entity_descriptions import entity_matches


def entities_from_description(robot, knowledge, entity_description, list_of_entity_ids=None):
    """
    Query entities and return those that satisfy the given description

    @param robot: The robot object
    @param knowledge: Knowledge object
    @param entity_description: A dict that contains a 'type' field
    @param list_of_entity_ids: The entity ids to choose from, e.g. what a look segmented; None to choose from the whole
        world model. An empty list means the look saw nothing: no entity fits, also when one of the type is elsewhere.

    @return: entities
        entities  - list of entities that fulfill the description
                    (each element has type Entity)

    Example: a look at the cabinet segmented nothing ([]) while the world model has an apple on the dinner table:
    {'type': 'apple'} gives [], not that apple.
    Example: {'id': 'e3f1', 'type': 'apple'} (an apple seen before) gives e3f1 first when this look saw it, followed by
    the other apples it saw; when it did not see e3f1, the other apples.
    """
    assert list_of_entity_ids is None or isinstance(list_of_entity_ids, list), "Input should be a list or None"
    assert isinstance(entity_description, dict), "Entity description should be a dict"
    assert 'type' in entity_description or 'category' in entity_description

    # Get all entities from the world model
    entities = robot.ed.get_entities()

    # Select entities based on the description (see util/entity_descriptions.py, entity_matches):
    # - a type asks for exactly that type: {'type': 'coke'} matches only entities of type 'coke';
    # - a category asks for an object of it, or an entity only known by the category: {'category': 'drink'} matches
    #   an entity of type 'coke' (the object list says coke is a drink) and one of type 'drink' (the detector could only
    #   tell the category: COCO says 'bottle', which the label map translates into 'drink').
    # Example, a dinner table with entities of type 'coke', 'drink' and 'apple': {'category': 'drink'} matches the
    # 'coke' and the 'drink' entity, {'type': 'coke'} only the 'coke' entity.
    if not (entity_description.get('type') or entity_description.get('category')):
        return []
    entities = [e for e in entities if entity_matches(e.etype, entity_description, knowledge)]

    # Only what this look saw, when a list is given: an empty look finds nothing
    if list_of_entity_ids is not None:
        entities = [e for e in entities if e.uuid in list_of_entity_ids]

    # Sort entities by distance; an entity the description names by its id (one seen before) comes first, others of the
    # type stay as the fallback (the world model's association decides whether this look saw that same object)
    robot_location = robot.base.get_location()
    robot_pos = robot_location.frame.p
    wanted_id = entity_description.get('id')
    entities = sorted(entities, key=lambda entity: (entity.uuid != wanted_id, entity.distance_to_2d(robot_pos)))

    return entities


class CheckIfDescribedEntityAvailable(smach.State):
    """
    Check if a described entity is in the world model
    """
    def __init__(self,
                 robot,
                 knowledge,
                 description_designator,
                 found_entity_designator,
                 candidate_entities_designator=None):
        smach.State.__init__(self, outcomes=['succeeded', 'failed'])
        self._robot = robot
        self._knowledge = knowledge
        self._description_designator = description_designator
        self._found_entity_designator = found_entity_designator
        self._candidate_entities_designator = candidate_entities_designator

    def execute(self, userdata=None):
        # Without candidates every entity of the world model may be chosen; with candidates (what a look segmented, also
        # when that is nothing) only those
        ids_to_select_from = None if self._candidate_entities_designator is None else \
            [e.uuid for e in self._candidate_entities_designator.resolve()]
        rospy.logdebug('list of entities to select from: {}'.format(ids_to_select_from))
        description = self._description_designator.resolve()

        rospy.logdebug('description used for selection: {}'.format(description))

        satisfying_entities = entities_from_description(robot=self._robot,
                                                        knowledge=self._knowledge,
                                                        entity_description=description,
                                                        list_of_entity_ids=ids_to_select_from)

        rospy.logdebug('entities that satisfy the selection criteria: {}'.format(satisfying_entities))

        if satisfying_entities:
            self._found_entity_designator.write(satisfying_entities[0])
            return 'succeeded'
        else:
            return 'failed'


class Find(smach.StateMachine):
    """
    Find an entity based on a description. The description designator should
    have resolve type dict and it should contain at least a 'type' field
    """
    def __init__(self, robot, knowledge, source_entity_designator, description_designator, found_entity_designator,
                 area_name="on_top_of", navigation_area=None, perception_failure_designator=None):
        """
        :param robot: Robot object
        :param knowledge: Robocup knowledge object. Used to find an object by its properties
        :param source_entity_designator: Designator resolving to EdEntity to inspect
        :param description_designator: dict which contains at least a 'type' field
        :param found_entity_designator: Designator the found entity can be written to
        :param area_name: str or str Designator describing the area of the source entity to inspect
        :param navigation_area: str or str Designator describing the area to drive to for the inspect.
                                None=NavigateToObserve
        :param perception_failure_designator: (default: None) writeable str designator, written with what failed in
            the perception when the outcome is perception_failed (see SegmentObjects)
        :return outcomes: succeeded; inspect_failed: it could not get there; perception_failed: it could not look
            (no camera image, the segmentation not running); not_found: it looked and did not see such an object
        """
        smach.StateMachine.__init__(self, outcomes=['succeeded', 'inspect_failed', 'perception_failed', 'not_found'])

        segmented_entities_designator = VariableDesignator([], resolve_type=[ClassificationResult])
        if perception_failure_designator is None:
            perception_failure_designator = VariableDesignator("", resolve_type=str).writeable

        with self:
            smach.StateMachine.add('INSPECT_SOURCE_ENTITY',
                                   Inspect(robot=robot,
                                           entityDes=source_entity_designator,
                                           objectIDsDes=segmented_entities_designator,
                                           searchArea=area_name,
                                           navigation_area=navigation_area,
                                           perception_failure_designator=perception_failure_designator),
                                   transitions={'done': 'CHECK_IF_LOOKED',
                                                'failed': 'inspect_failed'})

            smach.StateMachine.add('CHECK_IF_LOOKED',
                                   CheckBool(FuncDesignator(perception_failure_designator, bool, resolve_type=bool)),
                                   transitions={'true': 'perception_failed',
                                                'false': 'CHECK_IF_ENTITY_FOUND'})

            smach.StateMachine.add('CHECK_IF_ENTITY_FOUND',
                                   CheckIfDescribedEntityAvailable(
                                       robot=robot,
                                       knowledge=knowledge,
                                       description_designator=description_designator,
                                       found_entity_designator=found_entity_designator.writeable,
                                       candidate_entities_designator=segmented_entities_designator),
                                   transitions={'succeeded': 'succeeded',
                                                'failed': 'not_found'})

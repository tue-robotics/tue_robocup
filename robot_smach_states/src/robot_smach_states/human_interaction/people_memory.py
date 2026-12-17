"""
The people one search has seen, so that a person seen in several looks is judged once and the search can choose over
all of them (LLM_PLANNING_DISCUSSION.md 37x).

ED gives the unknown people of every detection new ids and removes those of the detection before (the leak fix), so
the same person seen at two head angles is two unrelated entities. The memory links them by where they are in the map:
a new detection is a remembered person when it is within a gate of where they were, the gate growing with the time
since they were seen (people move) up to a limit; the pairs are chosen one to one, nearest first (scipy's
linear_sum_assignment). A face label (the name face recognition gave) decides when both have one: the same label is the
same person wherever, another label never. The memory keeps no image: only the latest entity, when it was seen and the
judgement.
"""

import numpy as np
from scipy.optimize import linear_sum_assignment

#: The cost of a pair that may not be made
_NO_PAIR = 1e6


class RememberedPerson(object):
    """A person seen during the search: their latest entity, when it was seen, and what was judged of them"""

    def __init__(self, entity, seen):
        """
        :param entity: ed Entity of the person, of the latest detection
        :param seen: seconds (ROS time) of that detection
        """
        self.entity = entity
        self.seen = seen
        #: attribute_sources.Judgement once judged; None until then
        self.judgement = None

    def __repr__(self):
        return "RememberedPerson({}, seen {:.1f}, {})".format(self.entity.uuid, self.seen, self.judgement)


def _face(entity):
    """The name face recognition gave the person, "" without one"""
    return getattr(getattr(entity, "person_properties", None), "name", "") or ""


class PeopleMemory(object):
    """
    The people of one search, each linked to their detections in later looks.

    Example: see([anna at (2, 0)], now=0) -> [A]; A.judgement = ...; see([someone at (2.3, 0)], now=5) -> [A] (the same
        person, with the new entity and the judgement kept)
    """

    def __init__(self, gate=0.6, gate_growth=0.1, max_gate=0.8):
        """
        :param gate: metres between a detection and where a person was seen, at most, to be that person (two people
            are rarely closer; depth noise and the keypoint used as the person's centre stay under it)
        :param gate_growth: metres per second the gate grows with the time since the person was seen (people move)
        :param max_gate: metres the gate grows to at most, so that someone new where a person was long ago is someone
            new (37x: about 0.5-0.8 m)

        The gate is the largest distance on the map at which a detection can still be a remembered person: a radius
        around where the person was last seen. Example: anna seen at (2, 0) 3 s ago -> the gate is 0.6 + 3 x 0.1 =
        0.9, at most 0.8 m; a detection at (2.5, 0) (0.5 m away) is anna, one at (3, 0) (1 m away) is someone new.
        """
        self._gate = gate
        self._gate_growth = gate_growth
        self._max_gate = max_gate
        #: list of RememberedPerson, in the order first seen
        self.people = []

    def see(self, entities, now):
        """
        The remembered person of each detected person: matched ones get the new entity and keep their judgement,
        the others are remembered as new people (no judgement).

        :param entities: ed Entities of the people of one detection
        :param now: seconds (ROS time) of the detection
        :return: list of RememberedPerson, one per entity, in the order of entities
        """
        seen = [None] * len(entities)
        if entities and self.people:
            cost = np.array([[self._cost(entity, person, now) for person in self.people] for entity in entities])
            for row, column in zip(*linear_sum_assignment(cost)):
                if cost[row, column] < _NO_PAIR:
                    seen[row] = self.people[column]
        for i, entity in enumerate(entities):
            if seen[i] is None:
                seen[i] = RememberedPerson(entity, now)
                self.people.append(seen[i])
            else:
                seen[i].entity, seen[i].seen = entity, now
        return seen

    def _cost(self, entity, person, now):
        """The distance in the map between a detection and a remembered person; _NO_PAIR when they cannot be one"""
        face, remembered_face = _face(entity), _face(person.entity)
        if face and remembered_face:
            return 0.0 if face == remembered_face else _NO_PAIR
        # on the floor: a centre's height varies with posture
        distance = entity.distance_to_2d(person.entity.pose.frame.p)
        gate = min(self._gate + self._gate_growth * (now - person.seen), self._max_gate)
        return distance if distance <= gate else _NO_PAIR

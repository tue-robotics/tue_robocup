"""
Whether an arm holds an object, as its sensors tell, without moving anything.

Every robot senses this differently: AMIGO has a distance sensor in its gripper, HERO feels it through the finger
opening and the wrist force, another robot may have tactile fingers. Each arm answers the same question
(`Arm.sensed_holding`) with the states of `GripperMeasurement` (HOLDING, EMPTY, UNKNOWN), so that skills and the action
server need not know which sensors a robot has. This module holds the robot-independent rules; the robot's values come
from its parameters.
"""
from robot_skills.arm.grasp_sensor import GripperMeasurement


def holding_from_opening_and_weight(opening, weight_newton, calibration):
    """
    Whether a two-finger gripper holds an object, from how far its fingers are open and the weight the grasp added at
    the wrist. Nothing moves for this.

    | fingers                                   | weight added      | result   |
    | at or below the closed value (+ margin)   | any               | EMPTY    |
    | stopped part-way                          | at least the min  | HOLDING  |
    | stopped part-way                          | less, or unknown  | UNKNOWN  |  (very light, or caught on something)
    | no reading, or no calibration             |                   | UNKNOWN  |

    Example, with HERO's simulator calibration {"closed_empty_position": -0.08, "min_opening_above_closed": 0.05,
    "min_load_newton": 0.5}: opening 0.005 and 1.85 N -> HOLDING (an apple); opening -0.08 -> EMPTY.

    :param opening: the gripper's opening as its position sensor reads it (HERO: hand_motor_joint), or None
    :param weight_newton: the weight the last grasp added at the wrist (Gripper.grasp_load_newton), or None
    :param calibration: dict with closed_empty_position, min_opening_above_closed and min_load_newton, the robot's
        parameters `skills/<arm>/grasp_check`; empty when the robot has none
    :return: GripperMeasurement.HOLDING, EMPTY or UNKNOWN
    """
    if opening is None or "closed_empty_position" not in calibration:
        return GripperMeasurement.UNKNOWN
    if opening <= calibration["closed_empty_position"] + calibration.get("min_opening_above_closed", 0.05):
        return GripperMeasurement.EMPTY
    if weight_newton is not None and weight_newton >= calibration.get("min_load_newton", 0.5):
        return GripperMeasurement.HOLDING
    return GripperMeasurement.UNKNOWN

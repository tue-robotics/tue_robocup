"""
The moment by which something must end, in robot time (LLM_PLANNING_DISCUSSION.md 37y).

The action server gives every step of a task a Deadline (its time limit from when it starts). Each part of the step that
can block asks it how much time is left: a person search ends before it, a model request gets the time left as its
timeout, the find action keeps time aside to ask people. One clock for all of them, robot_time: ROS time (simulated time
in simulation), so a slow simulator does not cut steps short.
"""

import time

import rospy


def robot_time():
    """
    The time steps are measured in, in seconds: ROS time when this runs in a ROS node (simulated time in simulation,
    so a step gets as much robot time when the simulator runs slower than real time), else a monotonic wall clock.
    """
    if rospy.core.is_initialized():
        return rospy.get_time()
    return time.monotonic()


#: Seconds a blocking call gets at least (Deadline.timeout)
MIN_TIMEOUT = 1.0


class Deadline(object):
    """
    A moment (robot_time, seconds) by which something must end; Deadline.never() has no limit.

    Example: step = Deadline.in_seconds(120); 30 s later step.left() -> 90.0; step.earlier(40).left() -> 50.0;
        step.or_sooner(Deadline.in_seconds(60)).left() -> 60.0
    """

    def __init__(self, at):
        """
        :param at: robot_time() by which it must end; float("inf") for never
        """
        self.at = float(at)

    @classmethod
    def in_seconds(cls, seconds):
        """The deadline `seconds` from now"""
        return cls(robot_time() + seconds)

    @classmethod
    def never(cls):
        """No limit: left() is infinite"""
        return cls(float("inf"))

    def left(self):
        """Seconds until the deadline; negative when it has passed; inf for never"""
        return self.at - robot_time()

    def passed(self):
        """Whether the deadline has come"""
        return self.left() <= 0

    def timeout(self):
        """
        The time left as the timeout of a blocking call (a model request): None for never; at least MIN_TIMEOUT, also
        when the deadline has passed (a request needs some time, and 0 is no timeout to a client; the step's stop grace
        period covers the little more).
        """
        return None if self.at == float("inf") else max(self.left(), MIN_TIMEOUT)

    def earlier(self, seconds):
        """The deadline `seconds` before this one, e.g. to keep time for what comes after"""
        return Deadline(self.at - seconds)

    def or_sooner(self, other):
        """The sooner of this deadline and other (None: this one)"""
        return self if other is None or self.at <= other.at else other

    def __eq__(self, other):
        return isinstance(other, Deadline) and self.at == other.at

    def __repr__(self):
        return (
            "Deadline(never)"
            if self.at == float("inf")
            else "Deadline({:.1f}, {:.1f} s left)".format(self.at, self.left())
        )

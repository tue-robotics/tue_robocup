"""
llm_client's log records in a ROS node: the planner (action_server) and the VLM part (robot.vlm) both use it.
"""

import logging

import rospy

#: The logger llm_client writes to
LLM_CLIENT_LOGGER = "llm_client"


class RospyHandler(logging.Handler):
    """Gives the records of a Python logger to rospy, so they reach the screen and /rosout"""

    def emit(self, record):
        message = self.format(record)
        if record.levelno >= logging.ERROR:
            rospy.logerr(message)
        elif record.levelno >= logging.WARNING:
            rospy.logwarn(message)
        elif record.levelno >= logging.INFO:
            rospy.loginfo(message)
        else:
            rospy.logdebug(message)


def forward_llm_client_logs():
    """
    llm_client logs with the standard logging module (it has no ROS); in a node those records would only reach the
    node's log file. This sends them to rospy: a fallback from the cloud, and every request (with its tokens per
    second) when the configuration has logging: true. Only in a node: a script without one (llm_replan_test.py) keeps
    Python's own warnings on stderr, which its quieting of the rosout logger does not hide. Calling it again changes
    nothing.
    """
    if not rospy.core.is_initialized():
        return
    logger = logging.getLogger(LLM_CLIENT_LOGGER)
    if not any(isinstance(handler, RospyHandler) for handler in logger.handlers):
        logger.addHandler(RospyHandler())
        logger.setLevel(logging.INFO)
        logger.propagate = False

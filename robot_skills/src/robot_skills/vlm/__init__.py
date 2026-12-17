"""
Questions about camera images for the robot's perception, answered by a vision-language model (VLM) through
llm_client's "vlm" job (LLM_PLANNING_DISCUSSION.md 5f, GLOSSARY.md Describe and Check).

- describe_tool: the attributes of one person or object, each a value of its list, OTHER (with a few words) or UNKNOWN;
- check_tool: the answer to one yes-or-no question, YES, NO or UNKNOWN, with what the model saw;
- views: which picture of the camera image the model is shown (the subject cut out, with its surroundings, marked in
  the whole image, or the whole image);
- config: the prompts and picture settings, from the robot's bringup (parameters/llm/vlm*.md, vlm.yaml), and the
  questions about a person's attributes (vlm_person_questions.md);
- projection: where an entity's 3D box is in the image.

No ROS node here: the lists of attributes come from the caller (robot_smach_states for people, the environment's object
list for objects), the image from the robot part or a file.
"""

from .answers import NO, OTHER, UNKNOWN, YES, VlmAnswerError, truth
from .check_tool import CheckResult, check
from .config import VlmConfig, fill_person_question, load_person_questions, load_vlm_config
from .describe_tool import AttributeAnswer, DescribeResult, describe
from .views import CONTEXT, CROP, MARKED, VIEWS, WHOLE, make_picture, region

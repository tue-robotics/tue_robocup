"""
A mock of the robot's VLM configuration (robot_skills.vlm.load_vlm_config), for tests without a bringup: dummy
instructions, the questions and sentences of HERO's prompt files, and HERO's picture settings (hero_bringup
parameters/llm/vlm*). The robot never uses it; tests of describe, check and robot.vlm in any package do.
"""

from robot_skills.vlm.config import Prompt, VlmConfig

DESCRIBE_INSTRUCTIONS = "Describe the subject."
CHECK_INSTRUCTIONS = "Answer the question."


def mock_vlm_config(**changes):
    """
    A mock VLM configuration for a test, with the given fields changed.

    Example: mock_vlm_config(min_long_side=0) -> VlmConfig(describe=Prompt('Describe the subject.', ...), ...,
        min_long_side=0, jpeg_quality=90)

    :param changes: VlmConfig fields to change
    :return: VlmConfig
    """
    config = VlmConfig(
        describe=Prompt(DESCRIBE_INSTRUCTIONS, "{{where}}\n\nAttributes:\n{{attributes}}"),
        check=Prompt(CHECK_INSTRUCTIONS, "{{where}}\n\nQuestion: {{question}}"),
        where={
            "crop": "The picture shows {{subject}}.",
            "context": "{{Subject}} is in the middle of the picture.",
            "marked": "{{Subject}} is inside the {{mark_name}} box.",
        },
        crop_margin=0.1,
        crop_margin_pixels=8,
        context_scale=2.0,
        mark_colour=(255, 255, 0),
        mark_name="cyan",
        min_subject_side=16,
        min_long_side=448,
        jpeg_quality=90,
        min_visible_part=0.5,
        tf_timeout=0.5,
        subjects={"person": "the person", "object": "the object"},
        max_picture_age={"person": 5.0, "object": 300.0},
    )
    return config._replace(**changes)

# robot_skills

`robot_skills` provide interfaces to all parts of a robot: its base, arms, head, perception, worldmodel, speech system, etc.

A robot is represented via a robot-object which can be used by the [robot_smach_states](https://github.com/tue-robotics/tue_robocup/tree/master/robot_smach_states)

This package contains a [`mockbot`](src/robot_skills/mockbot.py), which expose all the needed interfaces.

## Robot registration

To implement your own robot, create a robot specific skills package. To register your robot add the following to the `package.xml` of your package:
```xml
<export>
  <robot_skills robot="foo_skills.foo.Foo"/>
</export>
```
The value of the robot attribute has to be of the format: `<package_name>.<sub_module>.<class_name>`.

[`Unittests`](src/robot_skills/test_tools/test_robot.py) are included in this package. Implement this in your robot specific
skills package. In case this test succeeds, the robot could be used by (most) smach states from the [`robot_smach_states`](../robot_smach_states) package.  

## Questions about camera images (`robot_skills.vlm`)

[`vlm`](src/robot_skills/vlm) asks a vision-language model (llm_client's `vlm` job, see the `llm_client` and
`llama_server_ros` packages) about a camera image, without ROS:

- `describe(job, config, image, attributes, subject, subject_region, view)`: the attributes of one person or object,
  each a value of its list, `other` (with a few words) or `unknown`. The lists come from the caller:
  `person_attributes_to_describe()` and `object_attributes_to_describe(knowledge)` of
  `robot_smach_states.util.entity_descriptions`.
- `check(job, config, image, question, subject, subject_region, view)`: the answer to one closed (yes or no) question,
  `yes`, `no` or `unknown`, with what the model saw.
- `config`: the prompts and picture settings, the robot's own (`load_vlm_config()` reads its bringup's
  `parameters/llm/vlm*.md` and `vlm.yaml`).
- `subject_region`: where the subject is in the image, a `sensor_msgs/RegionOfInterest` (`vlm.region(x_min, y_min,
  x_max, y_max)`).
- `view`: what the model is shown: `crop` (the subject with a margin), `context` (the subject with its surroundings),
  `marked` (the whole image with the subject's box drawn) or `whole` (the whole image, no subject).

```python
from llm_client import for_job
from robot_skills import vlm

answer = vlm.check(for_job("vlm"), vlm.load_vlm_config(), bgr_image, "is the cabinet open?", "the cabinet",
                   vlm.region(100, 20, 400, 470), vlm.CONTEXT)
answer.answer, answer.seen  # ("no", "Both doors of the cabinet are closed.")
```

How well each model answers is measured on photos with `action_server/scripts/vlm_photo_eval.py`.

On the robot, `robot.vlm` (`vlm_part.Vlm`) finds the picture and asks:

- `robot.vlm.describe(entity, attributes, meanings)`: from ED's recent picture of the entity (people included: ED's
  people plugin keeps the box of each person's keypoints), else from the current camera image with the entity's shape
  projected into it.
- `robot.vlm.check(question, entity=None, subject=None)`: in the current camera image, with the entity's shape
  projected into it (shown with its surroundings), or about the whole image when no entity is given. The caller names
  the entity (`subject`, e.g. "the " + `spoken_name(entity, knowledge)` of robot_smach_states): the part does not name
  things, and a question about an entity without its name is a wrong call. An entity it cannot show (out of
  view, no shape) gives `unknown`; looking at it first is the caller's step.

It never raises into a skill: when it cannot ask (no picture, no camera image, no model server) or read the answer,
every answer is `unknown` and `failure` says why. Mockbot's `robot.vlm` answers `unknown` unless a test sets
`robot.vlm.descriptions[uuid] = {"garment": "jacket"}` or `robot.vlm.checks["is the door open?"] = "yes"`. Which person
attributes the VLM judges is the robot's configuration (`skills.yaml`, `person_attribute_sources`, see
`robot_smach_states.util.attribute_sources`).

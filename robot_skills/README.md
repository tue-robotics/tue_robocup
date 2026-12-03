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

- `describe(job, image, attributes, subject, box, view)`: the attributes of one person or object, each a value of its
  list, `other` (with a few words) or `unknown`. The lists come from the caller: `person_attributes_to_describe()` and
  `object_attributes_to_describe(knowledge)` of `robot_smach_states.util.entity_descriptions`.
- `check(job, image, statement, subject, box, view)`: whether one statement holds, `yes`, `no` or `unknown`, with what
  the model saw.
- `view`: what the model is shown: `crop` (the subject's box), `context` (twice the box), `marked` (the whole image with
  the box drawn) or `whole` (the whole image, no subject).

```python
from llm_client import for_job
from robot_skills import vlm

answer = vlm.check(for_job("vlm"), bgr_image, "the cabinet is open", "the cabinet", vlm.Box(100, 20, 400, 470))
answer.answer, answer.seen  # ("no", "Both doors of the cabinet are closed.")
```

How well each model answers is measured on photos with `action_server/scripts/vlm_photo_test.py`.

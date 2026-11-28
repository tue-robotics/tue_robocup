# The action server judges a step against the effects its action declares

Status: accepted, built in increment 3c (2026-11-28).

A plan is only as good as what HERO learns from running it: the planner replans a failed step (LLM_PLANNING_DISCUSSION.md 5d), and later checks sub-goals and plans Pick and Place from the state of the world. Until now each skill decided on its own whether it succeeded, and several said "succeeded" when they had not: a stopped drive said it arrived, place succeeded when it failed, a grasp that closed on nothing counted as picking up.

Decision: the action server, not the skill, decides a step's outcome.

- Every action declares its **effects**: the facts that must hold after it succeeded, as PDDL predicates with the arm and entities it used: pick-up `(holding ?arm ?entity)`, place and hand-over `(hand-empty ?arm)`, navigate-to `(robot-at ?place)`, find `(at ?entity ?place)`; say and ask declare none.
- After a step that says it succeeded, the action server checks each effect against the robot and the world model (`action_server/facts.py`): the grasp by the finger opening and the weight it added at the wrist, the arm's record, the world model. A fact found **false** makes the step fail with the action's reason (grasp failed, place failed, ...); a fact the robot cannot tell about is **unknown** and leaves the step's result standing; every checked fact goes into the step's outcome.
- The skill's own result and the server's time limit (increment 3b) are the other two inputs: a step succeeds only when the skill says so, its time did not run out, and no effect is false.
- The facts are written as in PDDL (`(holding arm_center apple-3)`) and their message has the shape of ROSPlan's `KnowledgeItem`, so that sub-goals (item 6) and a PDDL planner for Pick and Place (item 7) use the same facts, and a VLM (P4) can be one more source for facts geometry cannot measure, such as `(open dishwasher)`.

## Considered options

- **Each skill judges itself** (before). No new code, but every skill has to be made honest one by one, and a skill lent from a challenge (adr/0002) brings its own idea of success.
- **The language model judges**, from the observations after each step (Inner Monologue style). Slow, needs the network, and models lean towards "success" when unsure (vlm-or-llm.md, FailBench).
- **A separate monitor node** watching the world model. Decoupled, but it does not know which step runs or what that step promised, and it is one more process to keep in sync.

## Consequences

- A new action or skill adds its effects next to its own code, and a check for any new predicate to `facts.py`.
- The checks are robot-independent: what a robot can sense is asked from its robot_skills parts (a grasp from `Arm.sensed_holding()`), and a robot that cannot tell gives unknown. Another robot (a humanoid hand, a suction gripper) implements that method; the action server does not change.
- A fact found false also corrects what the robot recorded (a grasp found empty clears the arm's record): what was sensed wins over what was assumed.
- Checks do not move the robot. An earlier check that squeezed the gripper was dropped: it loosened the grip, and in simulation it called a held apple "empty".
- Facts that need perception (`(on ?entity ?place)`, `(in ?entity ?container)`) come with the perception items (P2, P3); until then place and hand-over are checked by the arm's record only.
- An unknown never fails a step; looking again from another view is the way to resolve it, not a guess.

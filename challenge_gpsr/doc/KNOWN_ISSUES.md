# Known issues of GPSR with the LLM task planner

Found while building and sim testing the `feature/llm` branches. Each entry says whether it is a bug (the code does
something wrong) or a limitation (the design cannot do it yet), and where it is planned.

| # | Issue | Kind | Planned in |
|---|---|---|---|
| 1 | A coke can is not recognised as a drink | Limitation (detector) | 5b: a model that names the competition objects |
| 2 | HERO starts fetching while its gripper is full | Bug | Item 3, increment 3d (LLM_PLANNING_DISCUSSION.md 5d) |
| 3 | A new command does not know the previous one | Limitation (planning) | Item 3, increments 3e and 3f |
| 4 | After an explicit navigate-to step HERO forgets what it holds | Bug | Item 3, increment 3d |
| 5 | Messages say "a food" instead of the object found | Bug (cosmetic) | Fixed in the people part |
| 6 | Localization drifts in simulation | Limitation (known) | Not planned; sim tests judge what they validated |
| 7 | Some tests fail without roscore, `openai`, `telegram_ros`, or are broken | Test setup | Not planned |
| 8 | Finding a person crashed on HERO (`rightArm`) | Bug | Fixed in the people part |
| 9 | Navigation says "arrived" when it gave up or was stopped | Bug | Fixed in 3b |
| 10 | Place, hand-over, guide, follow and inspect report success when they failed | Bug | Fixed in 3a (each action); 3c adds the checks |
| 11 | Five actions cannot be stopped; navigation and follow have no time limit | Bug | Fixed in 3b (time limits per step, a real cancel) |
| 12 | The action client's result numbers differ from the message | Bug | Fixed in 3a |
| 13 | In simulation, the drive after a grasp does not move | Limitation (sim, cause unknown) | Not planned yet; ends as `timeout` since 3b |
| 14 | The grasp check is not calibrated on the real HERO | To do on the robot | Before relying on 3c on HERO |

## 1. A coke can is not recognised as a drink

COCO, the classes of our YOLO model, has no "can": there is no such label in `coco.names` or `coco.yaml`, the label map
or the object list. In the simulation the coke can was measured as `cup` (confidence 0.41). `cup` is an object of the
impuls list (category container), so the entity becomes a cup, not a drink, and "bring me a drink" cannot find it.
Mapping `cup` to drink would make every real cup a drink, so this is not fixed by an alias. It needs a detector that
knows the object: YOLOE with the prompt "coke can" as an alias of coke, or a model fine-tuned on the competition
objects (LLM_PLANNING_DISCUSSION.md section 5b).

## 2. HERO starts fetching while its gripper is full

When HERO still holds an object from an earlier command and is asked to pick up another one, it drives to the source
and inspects it, and only then fails to grab. Pick-up asks for a free arm (`UnoccupiedArmDesignator`) when it is set
up, but nothing checks that one exists (`action_server/.../actions/pick_up.py`, configure), so the failure only comes
when Grab runs, after the find. Wanted: check when the task is set up and either say "my gripper is full" or first put
the held object down or hand it over.

## 3. A new command does not know the previous one

Example: "bring me an apple from the dining table" fails (no apple found); then "a banana then?" is planned on its own,
so the planner asks what to do with the banana; after "yes, bring it to me" it plans "bring a banana" from the usual
place of food (the closet), not from the dinner table of the first command. Each command is planned without the earlier
ones, and a failed step is not reported to the planner. Wanted: give the planner the recent dialogue and the outcome of
the last task (feedback), so that "a banana then?" means "the same, with a banana".

## 4. After an explicit navigate-to step HERO forgets what it holds

"Pick up the coke; go to the cabinet; place it there" asks "What would you like me to pick up?": a step only inherits
the context of the step before it, and navigate-to does not pass on the arm and the object. Pinned as an expected
failure in `action_server/test/test_recipe_configuration.py` (`test_an_explicit_drive_keeps_the_held_object`). The
planner instructions tell it not to add such drives, so plans rarely hit it.

## 5. Messages say "a food" instead of the object found (fixed)

"I found a food", "I brought a food from dinner_table to operator", while HERO picked up the apple. Find and hand-over
named the object by the description. Fixed in the people part: they name the entity they found or hold ("I found a
apple"), and fall back to the description when there is none.

## 6. Localization drifts in simulation

The localization can drift in the simulation, so navigation never arrives and a test does not finish. Known limitation;
sim tests are judged on what they validated, and the whole sim is restarted before the next run. Seen on 2026-11-26:
a few minutes after start the `map` frame disappears entirely (`tf_echo map hero/base_link`: "map does not exist")
and navigation only reports "Received an empty transformed plan". Running a test right after starting, and keeping
the part under test free of driving where possible, works around it. Since increment 3b such a drive no longer hangs:
it ends as `timeout` after the step's time limit (seen on 2026-11-28).

## 7. Some tests fail without roscore or `openai`

- `robot_smach_states`: `test_answer_questions`, `test_human_interaction` and one doctest of `HearOptionsExtra` call the
  NER parser of hmi, which reads a ROS parameter and needs a roscore.
- `action_server/test/test_llm_planner.py`: 6 tests need the `openai` package.
- `challenge_serving_drinks/test`: construction fails, `robot_smach_states.Initialize` no longer exists.
- `challenge_final/test`: needs `telegram_ros`, which is not installed here.
- `action_server/test`: run together with `test_grammar_test.py`, 5 tests of `test_recipe_configuration.py` fail (hand-over
  and navigate-to a person crash with `TypeError: NoneType + str`); run on its own the file passes. Something
  `test_grammar_test.py` sets up leaks into the later tests. Found on 2026-11-28, present before increment 3a.
- `robot_skills` and `robot_smach_states` `test/.../test_doctest.py` under pytest: pytest also collects the imported
  base class `_TestDocTests` and fails on it (`rospkg ResourceNotFound: test_doctests`). The doctests themselves run
  in the package's own class (catkin/nose); in `robot_smach_states` one of them is the `HearOptionsExtra` doctest
  above. Found on 2026-11-28, not caused by the LLM work.

## 8. Finding a person crashed on HERO (fixed)

Find pointed at a found person with `robot.rightArm`, which only AMIGO has, so every successful person search through
the action server ended with an AttributeError on HERO. It was hidden because for an unnamed person Find never
resolved the person it found. Found in simulation; HERO now turns to the person and says so.

## 9. Navigation says "arrived" when it gave up or was stopped

`robot_skills/base.py` sets the local planner's status to "arrived" however the drive ended (`__doneCallback`), so a
local planner that gives up looks like an arrival. In `robot_smach_states/navigation/navigation.py`, `NavigateTo` sends
a stopped drive to `STOP_ANALYSIS_SUCCEED` and returns "arrived". Pick-up, place and inspect then carry on as if HERO
were there. The blocked loop (blocked, plan again, drive) has no limit, `blocked_timeout` is stored but not used, and
the `get_plan` call has no timeout: this is where navigation hangs that never return come from.

Fixed in increment 3b: the local planner is "arrived" only when its goal succeeded (`local_planner_status_after` in
`base.py`), a stopped drive ends `unreachable`, a path that stays blocked gives up after 5 new plans, and the
`get_plan` call waits at most 10 s. The local planner of cb_base_navigation never aborts a goal (it succeeds or is
preempted); the real lie was the stopped drive and the endless blocked loop.

## 10. Actions report success when they failed

In the action server, place reported success also when placing failed; hand-over reported success when nobody took
the object; guide and inspect always reported success; pick-up reported success when there was nothing to grab. The
planner and the user were told a task succeeded that did not. Fixed in increment 3a: each of them now fails with a
reason. Follow already failed when it lost the person, without a reason; it now says `person lost`.

## 11. Steps that cannot be stopped

The cancel of find, hand-over, say, count-and-tell and inspect does nothing (inspect only partly), and follow may start
a drive that cannot be stopped. Navigation and follow have no overall time limit; arm, speech and perception waits are
bounded (about 10 to 30 s). The action server never reports a task as cancelled: after a cancel, whatever the
interrupted step returns becomes the result.

Fixed in increment 3b: the action server keeps a time limit per step (`action_server/step_limits.py`) and stops
the step itself, and every action's cancel stops its state machines or loops. Also found: every cancel tested
`is_running` of smach without calling it (a method, so always true).

## 12. The action client's result numbers differ from the message

`action_server/client.py` (`TaskOutcome`) uses other numbers than `Task.action` (MISSING_INFORMATION 0,
CONFIGURATION_FAILED 1, EXECUTION_FAILED 2, SUCCEEDED 3, UNKNOWN 4) and has no CONFIGURATION_FAILED, so a task that
cannot be set up arrives as "unknown".

## 13. In simulation, the drive after a grasp does not move

Seen on 2026-11-25 ("found and grabbed the apple, then the drive to the salon table hung") and on 2026-11-28 in two
runs of "bring me an apple from the dinner table": find and pick-up succeed, then the drive back to the operator gets
a plan and the local planner keeps its goal ACTIVE (driving, not blocked) for the whole time, but the robot does not
move. Before increment 3b the task hung there; since 3b it ends as `timeout` after the step's 120 s, and the report
says HERO still holds the apple. The changes of 3b do not touch this path (a goal that stays active). Not yet known
why: the arm or the held object touching the table, or a grasp made from a wrong pose estimate (localization drift,
#6), are candidates. To investigate: watch the base velocity commands and the costmap during such a drive.

## 14. The grasp check is not calibrated on the real HERO

Increment 3c checks `(holding ?arm ?entity)` after a pick-up by the finger opening and the weight the grasp added
(HERO's way, robot_skills `Arm.sensed_holding` and `robot_skills/arm/holding.py`). The calibration is per robot: HERO's in `hero_description/custom/skills.yaml`
(`skills/arm_center/grasp_check`), the simulator's in `hero_bringup/parameters/simulator/grasp_check.yaml`, loaded only
when `ROBOT_REAL` is false (checked with `roslaunch --dump-params` on 2026-11-28: real -0.82, simulator -0.08).

HERO's `closed_empty_position: -0.82` is a stand-in, taken from the `minimum_position` of the old active grasp detector,
not measured. Until it is measured, the check may call a real grasp empty (step fails with grasp failed) or an empty
gripper holding. On the robot:

1. `rosparam get /hero/skills/arm_center/grasp_check`: expect -0.82 (the real file, not the simulator's -0.08).
2. Close the empty gripper and read `hand_motor_joint` (`rostopic echo -n1 /hero/joint_states`); put that value in
   `closed_empty_position`.
3. Grasp a few objects of the object list (an apple, a cup, a light snack, a thin one such as a napkin) through the
   action server, and read the log line `Grasp check of arm_center: finger opening ..., weight added ... N`: the
   opening must be above `closed_empty_position + min_opening_above_closed` (0.05), the weight above `min_load_newton`
   (0.5 N) for all but the lightest. Adjust the two margins if needed.
4. Close the gripper on nothing after a pick-up attempt: the check must say false and the report "not holding".
5. Measure the noise of the wrist force sensor: with the empty gripper, read `measure_force_in(base_link)` a few times
   in the carrying pose and in the prepare-grasp pose; `min_load_newton` must stay above the largest difference
   (in Gazebo about 1 N, so the simulator uses 1.5 N).

How the weight is measured (Grab): the wrist force is read before the hand moves in to grasp (touching nothing) and
after lifting the object, both turned into the robot's base frame, so that the hand's own weight points the same way.
Reading it at the grasp pose itself gave 7 to 13 N with an empty gripper in simulation, because the fingers touched the
table; in the sensor's own frame a change of hand orientation alone changed it by up to 18 N.

In simulation the margin is small (an apple reads 0.005 against an empty limit of -0.030) because the simulated gripper
closes only to -0.08 and Gazebo attaches grasped objects with a plugin (`hsrb_grasp_hack`).

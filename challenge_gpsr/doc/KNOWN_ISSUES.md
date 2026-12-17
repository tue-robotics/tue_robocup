# Known issues of GPSR with the LLM task planner

Found while building and sim testing the `feature/llm` branches. Each entry says whether it is a bug (the code does
something wrong) or a limitation (the design cannot do it yet), and where it is planned.

| # | Issue | Kind | Planned in |
|---|---|---|---|
| 1 | A coke can is not recognised as a drink | Limitation (detector) | 5b: a model that names the competition objects |
| 2 | HERO starts fetching while its gripper is full | Bug | Fixed in 3d: refused at set-up as gripper full |
| 3 | A new command does not know the previous one | Limitation (planning) | 3e: a failed task is reported to the planner and replanned; 3f: memory across commands |
| 4 | After an explicit navigate-to step HERO forgets what it holds | Bug | Fixed in 3d |
| 5 | Messages say "a food" instead of the object found | Bug (cosmetic) | Fixed in the people part |
| 6 | Localization drifts in simulation | Limitation (known) | Not planned; sim tests judge what they validated |
| 7 | Some tests fail without roscore, `openai`, `telegram_ros`, or are broken | Test setup | Not planned |
| 8 | Finding a person crashed on HERO (`rightArm`) | Bug | Fixed in the people part |
| 9 | Navigation says "arrived" when it gave up or was stopped | Bug | Fixed in 3b |
| 10 | Place, hand-over, guide, follow and inspect report success when they failed | Bug | Fixed in 3a (each action); 3c adds the checks |
| 11 | Five actions cannot be stopped; navigation and follow have no time limit | Bug | Fixed in 3b (time limits per step, a real cancel) |
| 12 | The action client's result numbers differ from the message | Bug | Fixed in 3a |
| 13 | In simulation, the drive after a grasp does not move | Limitation (sim) | Logged, not planned: not seen on the real robot |
| 14 | The grasp check is not calibrated on the real HERO | To do on the robot | Before relying on 3c on HERO |
| 15 | Set-up trusts the arms' records of what they hold | To test on the robot | Since 3d |
| 16 | In simulation the grasp check cannot tell a held apple from an empty gripper | Limitation (sim) | Option A applied (simulator calibration, line at -0.01), measured; margins thin |
| 17 | Placing and grasping disturb other objects, and a placed object can roll off | Limitation (no check yet) | With perception: an `on` fact checked after place |
| 18 | action_server's tests fail when the whole folder runs: one test file leaves state behind, and the OpenAI backend tests need the `openai` package | Bug (tests) | Fixed in the closing step of item 3 |
| 19 | GPSR resets the world model and opens the gripper before every command | Bug (GPSR) | Fixed in 3f (`Robot.reset` options) |
| 20 | When segmentation finds nothing, find takes the nearest entity of that type anywhere | Bug (robot_smach_states) | Fixed in 3f |
| 21 | In simulation the banana on the dinner table is not found | Limitation (sim perception) | Open: check with P1 |
| 22 | GPSR with `skip:=false` may wait for the next command inside the previous one's callback | Bug (GPSR) | Fixed in the closing step of item 3 |
| 23 | GPSR asks a question of the planner again and again until it is answered | Bug (GPSR) | Fixed in the closing step of item 3 |
| 24 | The action server lowercases the whole recipe, also sentences to say or to ask | Bug (cosmetic) | Open |
| 25 | Typed answers are parsed with the NER model by the hmi, though GPSR with the llm parser only uses the sentence | Limitation (hmi branch `feature/bert-gpsr`, not ours) | Open: when the hmi branch is decided |
| 26 | conversation_engine's CI fails: `ner_model` is not installable from GitHub | Bug (dependency; since 2026-11-13, not ours alone) | Open: the NER package on bert_ner's master, or a `feature/llm` branch there |
| 27 | Asking the VLM about every person makes a search slow | Limitation (latency) | Reduced in P4f 10b (parallel checks, one judgement per person); measure on HERO2 (4.5) |
| 28 | In simulation the person's look differs from what the dummy people recognition reports | Limitation (sim) | Fixed in P4f area 7 (one source: the model's entry in objects_sdf.yaml) |
| 29 | The optical-frame flip is written three times | Duplication | Parked by the user (no change of behaviour) |
| 30 | The keypoint threshold of a person's picture is not checked on people partly hidden | To test on the robot | Robot session (4.5) |
| 31 | get_rgb_depth_caminfo can return a frame from before the call | Bug (robot_skills) | Fixed in P4f area 11 (37za) |
| 32 | On the real robot, every new face may stay in the world model | To test on the robot | Robot session (4.5) |
| 33 | The serving drinks challenge cannot be built | Bug (challenge, before P4f) | Not planned (not part of GPSR) |
| 34 | In simulation a model request's timeout counts wall-clock seconds, the step's deadline simulated seconds | Limitation (sim) | Logged; item D bounds the waits by the deadline |
| 35 | In simulation the dinner table's apples are out of the arm's reach | Limitation (sim world) | Logged; the hand-over end to end on the robot (4.5) |
| 36 | GitHub's CI of ed_sensor_integration `feature/llm` failed, the local CI passes | CI (unexplained) | Open: read the GitHub log (needs a login) |
| 37 | Design review of P4: values still fixed in code, one dependency on a challenge | Design (later) | Logged (37ze); step limits with item D |
| 38 | A recipe with `{"special": "it"}` crashes the set-up (`world` is not defined) | Bug (action_server, before P4) | Open: the planner writes `{"type": "reference"}`; remove or fix the old form with item S |
| 39 | On the development laptop the face recognition node does not start in simulation ("CUDA is not available") | Limitation (dev machine) | Logged; a search by name cannot be judged there |
| 40 | An object dropped after its pick-up is "handed over" or "placed" anyway: no step checks the hand before letting go | Missing check (action_server, before P4) | Open: preconditions checked by the server, item S |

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

Cause measured on 2026-11-28 (pose of the robot three ways while it drove a 25 m route through five pieces of
furniture: Gazebo's truth `/hero/measurements_ground_truth`, the wheel odometry `/hero/base/measurements`, and the map
pose from ED's localization):

- **The simulated base slips.** Toyota's odometry is right for steady motion (a turn on the spot: 1.492 rad counted,
  1.479 rad true), but while the robot turns slowly back and forth the wheels turn and the base in Gazebo turns less
  (e.g. 0.47 rad/s counted, 0.19 rad/s true). Over the route the odometry ended 9.9 m and 2.4 rad (140 degrees) from
  the truth. The odometry reports the wheels honestly; it is the simulated wheel-floor contact (Toyota's Gazebo model,
  not in our repositories) that slips. The real floor should slip far less.
- **Our localization trusts the odometry.** ED's particle filter (`world_model_plugin_localization.yaml`, motion noise
  alpha 0.05 to 0.10) follows the slipped odometry until the laser pulls it back: the map pose was more than 0.2 m off
  24% of the time, at worst 0.53 m and 0.87 rad (50 degrees). That is the "drifted table" the arm aims at (#16).
- **Our local planner wiggles:** 53 rad of turning for 25 m of driving, around the goals, which multiplies the slip.
- **No path from where the robot stands:** after such errors the global planner reports "No connectivity to specified
  constraint" from the robot's own cell (probably laser obstacles entered at wrong places while the pose was off; to
  check in the costmap). This is likely also #13.
- The map frame did not disappear in these runs.

Experiment (reverted): more motion noise for turns (alpha1 0.4, alpha2 and alpha4 0.1) brought the position error down
(mean 0.13 to 0.05 m, max 0.53 to 0.18 m, never above 0.2 m) but not the heading error, and the run ended early with
three "no path" failures. Options: simulator-only localization settings tuned over a few runs; ground-truth odometry
as a simulator option; less wiggling in the local planner (affects the real robot too); the friction of Toyota's model.

**Simulator option, since 2026-11-28: `SIM_TRUE_POSE=true`** (off by default; ignored when `ROBOT_REAL` is true). Set
it for simulation tests that are not about localization:

    hero-start                              # as always
    SIM_TRUE_POSE=true hero-free-mode       # or export SIM_TRUE_POSE=true before the launch that starts the world model

The world model then runs without its localization plugin (`hero_bringup` `world_model_true_pose.yaml`) and
`robot_launch_files` `script/sim_true_pose_localization.py` publishes map -> odom from the simulator's true pose. On the
same 25 m route the map pose then matched the truth within 1.3 cm and 0.03 rad (95% of the samples), against 0.47 m and
0.43 rad with the localization. Tests of navigation or localization themselves run without the flag.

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

Likely cause found on 2026-11-28, also with the true pose (`SIM_TRUE_POSE`, #6), so not the localization: after
arriving at a piece of furniture (the kitchen cabinet, the dinner table for a grasp) the robot's own cell in the
**global costmap** costs 99 (lethal or inscribed), with most cells within 10 cm the same. The A* global planner does not
start from such a cell ("No connectivity to specified constraint found"), so every next drive is refused, or a
running one never gets moving. The navigation lets the robot drive closer to furniture than the global costmap allows
it to plan away from. Not seen on the real robot (2026-11-28): most likely a simulation effect (Toyota's simulated base and sensors), so it
stays logged and is not planned. Settings that may play a part, for whoever picks it up: the global costmap forbids
0.26 m around obstacles (`dilation_radius`) where the local costmap allows 0.20 m, and its laser layer marks obstacles
without clearing them (`clearing: false`); the footprint clearing layers are commented out. Standard fixes if it ever
shows on the robot: the global planner starts from the nearest free cell (as ROS's `global_planner` clears the robot's
cell), footprint clearing, matching margins, or a recovery (back up, clear, replan).

Seen on 2026-11-25 ("found and grabbed the apple, then the drive to the salon table hung") and on 2026-11-28 in two
runs of "bring me an apple from the dinner table": find and pick-up succeed, then the drive back to the operator gets
a plan and the local planner keeps its goal ACTIVE (driving, not blocked) for the whole time, but the robot does not
move. Before increment 3b the task hung there; since 3b it ends as `timeout` after the step's 120 s, and the report
says HERO still holds the apple. The changes of 3b do not touch this path (a goal that stays active). Not yet known
why: the arm or the held object touching the table, or a grasp made from a wrong pose estimate (localization drift,
#6), are candidates. To investigate: watch the base velocity commands and the costmap during such a drive.

Seen on 2026-11-29 also **before the robot moved**: right after start (true pose x -0.02, y 0.58; earlier that day the
start was x 0.20, y 0.50 and every drive worked), every drive, even to the dinner table, was refused at once with "No
connectivity to specified constraint found". So it is the robot's cell in the global costmap, wherever the robot stands,
not only next to furniture. A restart of the simulation cleared it.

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

## 15. Set-up trusts the arms' records of what they hold

Since increment 3d a task is set up from what the arms record they hold (`gripper.occupied_by`): a pick-up is refused
as "gripper full" when every arm records an object, and "put the apple on the table" uses the recorded apple. The
records are kept honest by the step checks of 3c, but not when a person takes an object out of the hand outside a task
(or a task is stopped while holding). Then the record still says "holding": the next pick-up is refused at once
(before 3d the same stale record made it fail after driving, at the grasp). Set-up deliberately does not sense the
gripper itself: on the real HERO that check is not calibrated yet (#14). To test on the robot: hold an object, take it
out of the gripper by hand, give a new pick-up command, and check what HERO says. If it matters, clear the record
when the gripper is opened by hand, or sense the grippers at set-up once #14 is done.

## 16. In simulation the grasp check cannot tell a held apple from an empty gripper

Found on 2026-11-28 by comparing the check with Gazebo's ground truth (the apple's pose against `hand_palm_link`). The
localization drift (#6) makes HERO aim at where it thinks the table is, so many grasps close on nothing while the arm
reports success. Measured in Gazebo:

| Situation (truth from Gazebo) | finger opening (`hand_motor_joint`) | weight added at the wrist |
|---|---|---|
| apple in the hand (three runs) | 0.005 to 0.04 | 1.9 N (with the zero taken before the hand moves in) |
| closed on nothing (four runs) | -0.17, -0.08, -0.074, **-0.026** | **4.9 N**, 7.4 N, 12.7 N (some with the old zero) |

The simulated gripper closes on nothing anywhere between -0.17 and -0.026, which overlaps the margin above the
calibrated -0.08, and the simulated wrist force changes by several newton without any load (the arm touching the table
while it misses, the grasp plugin). So in simulation both signals can say "holding" with an empty hand: one false
"holding" was seen (opening -0.026, 4.9 N, apple 1 m away). The real gripper closes to about -0.82 and has a real
force sensor, so the separation there is likely much larger, but that is not measured yet (#14). Sim results of
grasping are only valid when checked against Gazebo.

With the true pose (`SIM_TRUE_POSE`, #6) the arm aims at the real table: the first grasp then held the apple (Gazebo:
6 cm from the palm), and the check said holding (finger opening 0.058). The weight read 9.2 N for the apple, so the
simulated wrist force stays unreliable.

A false "holding" on 2026-11-29 (3e sim run, "bring me an apple from the cabinet"): at the closet shelf the second grasp
was checked as holding (finger opening -0.017, weight added 2.73 N; calibration: closed -0.08, opening above closed
0.05, weight 1.5 N), and the task ended "succeeded" after the hand-over. Gazebo: `shelf2-apple` had not moved
(2.00, -0.19, z 0.42, as at the start), nothing at the hand. With these simulator readings the check cannot be trusted
either way; the decision on the simulator's calibration (option A) is still open.

## 17. Placing and grasping disturb other objects, and a placed object can roll off

Seen in simulation on 2026-11-28 with the true pose (`SIM_TRUE_POSE`) and checked against Gazebo: placing apple-1 on
the dinner table knocked apple-2 off the table, and apple-1, placed at table height (Gazebo: z 0.78), lay on the floor a
little later; a missed grasp pushed an apple 18 cm. HERO's checks cannot see this yet: place is checked by the arm's
record only (`hand-empty`), and nothing looks at the other objects. Planned: the fact `(on ?entity ?place)` checked with
perception after a place (3c consequences, P2-P3); a look at the table after a step for objects that moved.

## 18. action_server's tests fail when the whole folder runs

Found on 2026-11-29 while testing 3e; the same on the committed code before 3e. `pytest test` in action_server gives 11
failures; every file alone passes except for the first point below.

- 6 tests of the OpenAI backend (`test_llm_planner.py` `TestBackend`, `TestSettings.test_the_provider_decides_the_backend`)
  fail with `ModuleNotFoundError: No module named 'openai'`: the package is not installed in the workspace's Python.
  Either install it as a dependency (package.xml) or skip those tests when it is missing.
- 5 tests of the recipe harness (described people, hand-over to a named person, guide, a grammar recipe without a source)
  fail only after `test_grammar_test.py` ran in the same process (crashes like `TypeError: unsupported operand type(s)
  for +: 'NoneType' and 'str'` at set-up, `ParseError: Word 'couch_long' ... failed to match`). That file leaves state
  behind (knowledge or environment loaded for another arena); the harness then configures against it. Fix: let it
  restore what it changes, or run it in its own process like the harness does.

Until then: run the test files one by one (`pytest test/test_recipe_configuration.py`, ...).

## 19. GPSR resets the world model and opens the gripper before every command

Found on 2026-11-29 (3f design). `gpsr.py` `_start_wait_for_command` calls `robot.reset()` before each command. That
resets every robot part: the world model part calls `/hero/ed/reset`, which removes every entity that is not in the
initial world (all objects HERO perceived), and the gripper's reset opens it. So in GPSR, every object HERO saw is gone
when the next command starts, and an object HERO still holds is dropped, while the arm's record (`occupied_by`) still
says it holds it (the reset does not clear the record; see #15). Memory across commands (3f) cannot refer to what HERO
saw, and set-up (3d) can believe HERO holds what it dropped. Free mode and the typed conversation engine do not reset.

## 20. When segmentation finds nothing, find takes the nearest entity of that type anywhere

Found on 2026-11-29 (3f design). robot_smach_states `navigation/find.py` `get_entities`: the entities are filtered to
the ids just segmented only when that list is not empty. When the look at the table segments nothing, every entity of
the type in the whole world model is a candidate, and the nearest wins: HERO can "find" an apple on the dinner table that
it saw earlier in the closet. Today GPSR's reset (#19) hides this between commands; within a command and in free mode it
can happen. Wanted: no segmented entity means not found.

## 21. In simulation the banana on the dinner table is not found

Seen on 2026-11-29 (3f-4, S1 and S5): "bring me / pick up the banana from the dinner table" found no banana at the dinner
table twice, while Gazebo has `banana-1` there (4.30, 1.35, z 0.75), between apples and cokes. The closet's banana was
found. Whether the detector misses it in this view or the selection drops it is not known yet; to check with the
perception evaluation (P1).

## 22. GPSR with skip:=false may wait for the next command inside the previous one's callback

Suspected from the code on 2026-11-29 (3f-4); not run. With `skip:=false` (competition mode), `gpsr.py` `task_finished`
(called from the task-done callback through `_on_task_successful` / `_on_task_outcome_failed`) drives to the meeting
point and calls `_start_wait_for_command`, which waits for and starts the next command, before the callback returns.
Only then does the engine's own `_start_new_conversation` run for the previous command: it would remember the new
command's record and reset its state while its task runs. With `skip:=true` (used for the 3f tests) the order is right.
To check in simulation with `_skip:=false _restart:=true` before GPSR runs that way; a fix would leave waiting for the
next command to `_start_new_conversation` only.

## 23. GPSR asks a question of the planner again and again until it is answered

Seen on 2026-11-30 (3g, simulation H2): after the planner asked "where can I find one?", GPSR's
`_on_request_missing_information` asked it again after every hmi timeout (10 s) for as long as nobody answered, without
a limit. The engine's own limit (`MAX_FOLLOW_UPS`) counts answers, not timeouts. Wanted: after a few unanswered
tries, end the command like a help request without an answer (`no answer`). To fix with #22 (both are GPSR's waiting
loops).

## 24. The action server lowercases the whole recipe, also sentences to say or to ask

`server.py` `_add_action_cb` reads `goal.recipe.lower()`, so a `say` or `ask-for-help` sentence is spoken and reported in
lowercase ('I asked "i cannot reach the cabinet. could you ..."'). Harmless for speech, odd in reports and logs. Fix:
lowercase the names the recipe matches on (actions, ids), not the sentences.

## 25. Typed answers are parsed with the NER model by the hmi

Found on 2026-11-30 (3g, simulation). The hmi branch `feature/bert-gpsr` (work in progress, not of this feature) parses
every sentence of the string topic answerer with the BERT NER model (`hmi/common.py` `parse_sentence`): about 3 s,
longer for the first sentence after a start. GPSR with the llm parser passes only the sentence on
(`gpsr.py`: `user_to_robot_text(sentence)`), so the language model plans it and the NER result is thrown away; but the
parse can make a typed answer miss the hmi's 10 s window. Speech on the real robot goes through dragonfly, which does
not use this. Options for whoever owns the hmi branch: parse with the grammar (CFG) again, or only when the caller
asks for semantics. The test tools give a typed command again at the next question (robot-sim profile).

Closing step of item 3 (2026-11-30):

- #18: `test_grammar_test.py` now restores `ROBOT_ENV` after itself, and the tests of the optional OpenAI backend are
  skipped with their reason when the `openai` package is not installed. `pytest test` in action_server: 192 passed,
  6 skipped (was 11 failed).
- #22 confirmed in simulation (GPSR `_skip:=false _restart:=true`, three commands): the second command was heard inside
  the first one's callback, while the engine still waited for the robot, answered "hold on" and dropped; then GPSR
  asked again. Fixed in `gpsr.py`: `task_finished` drives to the meeting point and reports, the engine's
  `_start_new_conversation` ends the command (memory) and then listens; after goodbye GPSR asks for no more commands.
  Run again: every command handled and remembered, one wait per command.
- #23 fixed in `gpsr.py`: a question not answered 3 times (3 x 20 s) ends the command ("I did not get an answer, so I
  stopped"; remembered as not done) and GPSR listens for the next command. Seen in the same simulation run.

Option A of #16, 2026-11-30 (decided by the user, measured): the simulator's `min_opening_above_closed` is 0.07, so the
line between empty and something between the fingers is at -0.01 (was -0.03). Measured with sim-validation
`gripper_opening_truth.py` (the gripper closed five times in the air, and five times with an apple held between the
fingers while closing; Gazebo as the truth): in the air -0.087 to -0.072 -> empty; apple not caught -0.090, -0.083 ->
empty; apple between the fingers +0.233 to +0.245 (Gazebo: 6 cm from the palm) -> above the line (unknown without a
weighed grasp, holding with one). The false holdings of 3f and 3g read -0.017 and -0.029: the fingers stopped part-way
on something while Gazebo showed nothing held; with the new line they are empty. Held apples in earlier grasps read
+0.005 to +0.06. The margins are thin (0.007 and 0.015), and repeated full pick-ups could not be measured because the
pick-up knocked the apples off the table (#17): grasp results in simulation are still compared with Gazebo. The real
robot keeps its own calibration (#14).

## 26. conversation_engine's CI fails: `ner_model` is not installable from GitHub

Found by running the CI locally (skill `tue-ci-local`, 2026-12-02); GitHub's CI of `conversation_engine` on
`feature/llm` has been red since 2026-11-13. `engine.py` imports `ner_model.parser` (the NER parser, also the fallback
of the llm parser), so the package and its three tests cannot even be imported without it. `package.xml` did not
declare it (added on 2026-12-02: `exec_depend ner_model`), but declaring it is not enough: the ROS package `ner_model`
only exists on the branch `feature/refined-ner-model` of `tue-robotics/bert_ner`; the master that the target
`ros-ner_model` installs has no package.xml ("Does not contain a valid ROS package.xml").

Ways out: merge the ROS package into bert_ner's master (the owners' decision), or push it on a `feature/llm` branch of
bert_ner (CI tries that branch first), or import the NER parser only when it is used, as the engine already does for
the llm planner, so the engine runs without it (NER is to be removed once the local LLM and VLM are validated, 36f).

## 27. Asking the VLM about every person makes a search slow

Decided 2026-12-03 (LLM_PLANNING_DISCUSSION.md 37r) as the first version: FindPeople describes every person it sees,
with every attribute whose source is the VLM, before it filters. With the local Qwen3.5-4B that is about 5-10 s per
person (development laptop; HERO2 to be measured), per look, so a room with several people takes long. It is on
purpose: the people pipeline's answers are the weak part (vlm-evaluation.md) and are not used to choose whom to ask.
Ways to make it faster, to measure first: ask only people nearer than the search's distance first and stop at the first
who fits when the nearest is wanted; keep one description per person across the looks of one search; describe the
people of one image in one request (the marked view).

Addressed in P4f area 10b (2026-12-11, decisions 37w-37y, research in people-search-research.md): yes-or-no checks
instead of describe, one per attribute, all of a look at once (model server `parallel: 4`); one judgement per person per
search (PeopleMemory); a search deadline before the step's, keeping time to ask. Batching people into one marked image
was not taken (open small models lose accuracy). Left: measure on HERO2 (time per look, the GPU total, tok/s) in area 11.

## 28. In simulation the person's look differs from what the dummy people recognition reports

Found in P4d (2026-12-03). The kitchen person of the impuls simulation is two things: the Gazebo model
`person_standing` (standing, arms down, white t-shirt, jeans) and an entry of `people.yaml` for the dummy people
recognition (left arm raised, red shirt, standing). HERO now judges every person attribute with the VLM
(skills.yaml, 37s), which sees the model. So in simulation "the waving person" or "the person in red" is no longer
found, where the dummy's tags alone would have found him. That is right for the VLM, but the scene
contradicts itself. Ways out, to decide: make `people.yaml` say what the model shows (and change the commands of the
earlier simulation tests), or put a model in Gazebo that does what `people.yaml` says (a waving person in red), or let
the simulation use the people pipeline as the source (skills.yaml per simulation).

Fixed in P4d (the user chose the first): `people.yaml` now says what the model shows (standing, LNotHolding and
RNotHolding, shirt white), and its header asks that every person there matches their Gazebo model, since the VLM judges
the model and the people pipeline the list. The people pipeline's source judges the new entry like the model looks
(standing and white fit; waving, raising the left arm and red do not). The scenario of `vlm_sim_test.py` now runs
these finds with both sources (`sources: {}` = the people pipeline only), so a future mismatch shows as a wrong find.
No recorded test command or script asked for this person by gesture or colour (docs, skills and test scripts
searched), so none needed changing.
Simulation commands for this person: "the person in a t-shirt", "the standing person in the kitchen", "the person in
white"; a waving person needs a Gazebo model that waves. The model is not static and was found 0.27 m from its place
after earlier runs.

Then made one source in P4f area 7 (2026-12-06): `people.yaml` is gone; the person model's entry in `objects_sdf.yaml`
says how the people pipeline sees them (`person: {...}`), and the dummy takes the model's pose from Gazebo, so the two
cannot differ and a pushed model is followed. The look is on the model's entry in `objects_sdf.yaml`, not in a file
next to the model, because `person_standing` is osrf's model, not ours.

## 29. The optical-frame flip is written three times

Found in the P4 review (2026-12-06). Turning a camera pose from the optical frame (z forward, y down) into geolib's
convention is one line, `R * geo::Matrix3(1, 0, 0, 0, -1, 0, 0, 0, -1)`, written inline twice in rgbd_image_buffer
(`image_buffer.cpp`) and once in ed_people_recognition's plugin, and not tested. It works; nothing behaves wrongly. The
fix is one helper in geolib2 that all three use, with a test, which touches geolib2 and rgbd. Parked by the user: only
the duplication, no change of behaviour.

## 30. The keypoint threshold of a person's picture is not checked on people partly hidden

Found in P4f (2026-12-06). People recognition passes on only the keypoints at or above its probability_threshold (0.2),
so that a guessed hidden limb does not stretch a person's picture in ED. On the four person photos (fully in view) every
keypoint was 0.66 or more, so the threshold removed nothing (vlm-evaluation.md "Which keypoints make a person's
picture"). Still to check, with photos or robot frames of people behind a table or partly out of view: whether hidden
limbs get probabilities below 0.2 (then they are dropped as intended) or between 0.2 and 0.5 (then the threshold is too
low for the picture). The check: the person boxes from all keypoints and from the kept ones against the expected boxes,
as in the table.

The same photos decide the smallest picture of a person (review C4b, 2026-12-10): one trusted keypoint gives a box of
16 x 16 pixels (the plugin's 8 px margin on every side), which vlm.yaml `min_subject_side: 16` still lets through. A
minimum number of keypoints or a larger minimum side is to set from these photos, not guessed.


## 31. get_rgb_depth_caminfo can return a frame from before the call (fixed)

Found in the P4 review (2026-12-06, finding A4). `robot.perception.get_rgb_depth_caminfo()` (robot_skills
perception.py) waits up to its timeout for a synchronised colour image, depth image and depth camera info. When none
arrives in time it returns the previous call's frame without saying so, and its synchroniser accepts images up to
10 s apart. A caller that just turned the head can then work on what the camera saw before the turn. It also needs the
depth topics, and gives the depth camera's info, not the colour camera's.

robot.vlm no longer uses it: P4f added `get_rgb_image_and_info()` (a rectified colour image taken after the call, with
its own camera info, nothing on a timeout). The function itself was left unchanged, because about 15 places use it:
FindPeople and FindPerson (`find_people_in_room.py`, `find_person_in_room.py`), `human_interaction.py`,
`entity_from_operator_pose.py`, `guidance.py`, ED's `detect_people` path (`world_model_ed.py`), the challenges final,
find_my_mates, hand_me_that and restaurant, and an example. Not seen to go wrong yet; a slow camera or a busy laptop
would show it as people detected in the previous view.

Seen in simulation (2026-12-12, P4f area 11): an image 11 s older than the request reached ED's people plugin, which
had no transform for it any more (the detection now fails and says so); and the simulated detector, falling back to the
latest transform, put a person's box where the image did not show them, so the VLM saw no person. Fixing it was then
worth it (below).

Fixed (area 11, the user: 2026-12-12). `get_rgb_depth_caminfo` now gives a colour image, depth image and depth camera
info stamped after the call, at most one camera frame (0.1 s) apart, or `None, None, None` when none came in time; it
shares one helper with `get_rgb_image_and_info` (perception.py `_messages_after_now`). The callers, checked one by one:
FindPeople and FindPerson tested the tuple itself (never empty), now each message, so no frame is a perception failure
("no camera image"); `ed.detect_people` and `hmi.show_image_from_msg` take a missing frame as "nobody" and "nothing
to show" (before: a misleading "service failed" log, and an exception for hand_me_that's operator view);
entity_from_operator_pose, restaurant and lightsaber already checked it; final and find_my_mates catch the exception
of `detect_person_3d`. Tests: robot_skills test_perception (`TestRgbDepthCaminfo`), test_world_model_ed, test_api;
robot_smach_states test_find_people_sources (no camera), each shown to fail on the old code.

## 32. On the real robot, every new face may stay in the world model

Found in the area 10 research (2026-12-11, people-search-research.md part 3). HERO's face recognition auto-enrols
every face it does not know under a new random label (`distance_threshold: 1.125` in hero_bringup
`parameters/world_modeling/face_recognition.yaml`; image_recognition `face_recognizer.py:162-168`). The label becomes
the person's name, and ED's people plugin uses a name as the entity's id (ed_people_recognition `people_in_world.cpp`
`addPerson`): such a person is not marked unknown, so `removeUnknownPeople` never removes them. Every new face seen
would then stay in ED for good, with the camera image of their measurement (about 2 MB), which brings back the growth
that the leak fix (commit a572b01) stopped for unknown people. In simulation people have no names, so this cannot show
there.

To check on the real robot (area 11): record a session where HERO detects several different people many times (a
GPSR find in a room with 3-4 people, repeated), and watch ED's person entities (`rosservice call /hero/ed/simple_query`
or the GUI) and ED's memory (`top -p <ed pid>`). If they grow with every new face: keep auto-enrolment out of the
people search (only faces learned by name get a name), or mark auto-enrolled people as unknown in ED.

For comparison, unknown people in simulation (P4f area 11, 2026-12-12): 61 person detections left ED with 1 person
entity and its memory at 533-537 MB, so the leak fix holds for people without a name.

## 33. The serving drinks challenge cannot be built

Found in area 11 (2026-12-12), while adding the `unreachable` outcome of FindPersonInRoom to its FIND_OPERATOR state.
Its construction test (challenge_serving_drinks `test_construction.py`) fails on the code before P4f too:
`states.Initialize` no longer exists in robot_smach_states, and `ServeOneDrink` gives `EdEntityDesignator` a
`type_designator` it no longer takes. The challenge is not part of GPSR and is left as it is; the new outcome goes to
SAY_NOT_FOUND, as a failed drive did before.

## 34. In simulation a model request's timeout counts wall-clock seconds, the step's deadline simulated seconds

Found in the area 11 review (2026-12-11, r1 F5). The step's `Deadline` uses ROS time, which in simulation is Gazebo's
clock; a request to the model server gets `deadline.timeout()` as an HTTP timeout, which counts real seconds. When the
simulation runs slower than real time, a request may wait longer in simulated time than the step has left; the
server's stop then ends the step (`timeout`). On the robot both clocks are the same. Item D (every wait bounded by
the deadline) keeps the stop as the last resort; not fixed on its own.

## 35. In simulation the dinner table's apples are out of the arm's reach

Seen in P4f area 11 round 3 (2026-12-13), three tries of "pick up an apple from the dinner table" (impuls, local
VLM): the find found the apple, then the grasp planning failed ("grasp precompute goal failed"). The apples lie
0.5-0.8 m from the table edge (apple-1 at 4.00, 1.20); the base stopped at the north edge (3.99, 1.99), 0.79 m from
the apple, 0.90 m beside the base when the arm planned. The reach knocked coke-4 off the table (#17). Placed
elsewhere, the robot was boxed in (robot-sim profile). Every report was honest ("I could not pick up the apple. I am
not holding anything."). So the hand-over to a described person was not run end to end in simulation; its parts were
(the find of the person and the drive to them, 37zc; the hand-over's own waits in 3d). On the robot: robot session
(LLM_PLANNING_DISCUSSION.md 4.5). A simulation test that needs a held object takes one near a table edge.

## 36. GitHub's CI of ed_sensor_integration `feature/llm` failed, the local CI passes

GitHub's CI run of the `feature/llm` push of 2026-11-26 failed after 5 minutes
(https://github.com/tue-robotics/ed_sensor_integration/actions/runs/45815309874); its log needs a GitHub login. The
local CI of the same package (skill `tue-ci-local`, 2026-12-13, with today's P4f changes) passes: build and 23 tests.
An earlier local failure was a full disk (TensorRT unpacks to 14 GB; the run needs 27 GB free). To do: read the
GitHub log before the PR, and push the branch again to see whether GitHub's CI passes now.

## 37. Design review of P4: values still fixed in code, one dependency on a challenge

Found by the design review of P4 (LLM_PLANNING_DISCUSSION.md 37ze, 2026-12-13); not fixed in P4 because each needs its
own design:

- **Step time limits are fixed numbers** (action_server `step_limits.py`, find 300 s from one simulated room of three
  places). A room with more places runs out of time though nothing is broken, which goes against 37z (limits catch
  malfunctions). Better: the limits in the robot's bringup, and find's from its plan (places x time per place + the
  time to ask). With item D (one step at a time).
- **An object's picture age is tied to that limit** (`vlm.yaml` `picture.max_age.object: 300`). Better: a picture
  counts when it was taken since the current look began, not by a fixed age.
- **Tuning values in generic code**: the people memory's gate (0.6 m, growing 0.1 m/s, at most 0.8 m), the most the
  colour and depth images may be apart (`get_rgb_depth_caminfo(max_skew=0.1)`, a camera property), the least time a
  blocking call gets (`deadline.MIN_TIMEOUT`, 1 s). To the robot's parameters with item R.
- **action_server depends on a challenge**: its open-door action imports `challenge_storing_groceries.open_door` (since
  before P4; P4 only declared it in package.xml). The door opening belongs in robot_smach_states.
- **ED's people plugin takes the image's frame and time for every person** (one transform per detection, 37za); the
  same today, since people_recognition_3d stamps each person with the image's header.
- **`Robot.get_joint_states` waits for a message without a timeout** (HERO's inspect pose reads the arm lift through
  it): a robot without joint states would hang there.

## 38. A recipe with `{"special": "it"}` crashes the set-up

Seen in the simulation of the design review (2026-12-13): a hand-written recipe with `"target-location": {"special":
"it"}` ended the task as `crashed` at once. action_server `actions/entity_description.py` `resolve_entity_description`
reads `world.last_entity`, and `world` is defined nowhere (since before P4). The LLM planner never writes this form: it
writes `{"type": "reference"}` for "it", which works (the same task then passed). `{"special": "operator"}` resolves to
the waypoint `gpsr_starting_pose`, also an old form. To do with item S (the action registry): remove the `special`
forms, or make "it" the previous step's entity as `reference` does; a test for each.

## 39. On the development laptop the face recognition node does not start in simulation

Seen 2026-12-13 in free mode (impuls): `face_recognition_node` raises `ValueError: CUDA is not available` in
image_recognition `face_recognizer.py` and exits; the rest of the people pipeline runs. So in simulation on this laptop
nobody gets a face label, and a search by name (FindPerson, "find anna") cannot be judged there. Not a P4 change: the
search by description does not use faces. Check whether the node sees the GPU (torch's CUDA build in the venv) before a
test of named people; on HERO2 the robot session covers it (#32).

## 40. An object dropped after its pick-up is handed over or placed anyway

Found in the final review of P4 (the user, 2026-12-17). The pick-up is checked: after its step the server checks the
effect `(holding arm apple)` with the arm's sensors (`facts.check_holding`, `Arm.sensed_holding`), and a false one fails
the step (`grasp_failed`) before the hand-over or place runs. Nothing checks the hand again after that. When the apple
drops while HERO drives to the person, the hand-over still holds out an empty gripper and reports "I brought an apple
to you": its effect `(hand-empty arm)` reads only the robot's records. `place` has the same gap. The fix is general, not
in each action: a step declares preconditions as facts (`(holding arm apple)` for hand-over and place), and the server
checks them with `check_fact` before it starts the step, as it checks effects after it. A false one fails the step
honestly ("I no longer hold the apple"), corrects the records, and the planner replans. To build in item S, where every
action's preconditions and effects are declared (the user, 2026-12-17).

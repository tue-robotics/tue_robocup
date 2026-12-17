# LLM task planning for GPSR: knowledge, perception and plan representation

Running record of the design discussion about the LLM task planner (`action_server.llm`) for GPSR: what the robot
knows, where that knowledge comes from, what limits the tasks it can do, and the plan to improve it. Newest progress is
at the bottom, in [Progress log](#7-progress-log).

Last updated: 2026-11-24

## 1. Current setup

| Repository | Branch | Note |
|---|---|---|
| action_server | `feature/llm` | Planner in `action_server/src/action_server/llm/`; its model through `llm_client` (the bringup's `parameters/llm/llm_client.yaml`, keys in `llm_client/.env/llm.env`, not committed). |
| conversation_engine | `feature/llm` | `parser: llm` uses the planner, `llm_fallback_to_ner` falls back to the NER model. |
| tue_robocup | `feature/llm` | Includes `fix/gpsr-python-interpreter` (`SegmentObjects` uses the YOLO labels instead of ED's removed `classify` service). `robocup_knowledge`: detector label map (section 5). `Find`: category matching. |
| hero_bringup | `feature/llm` | `parameters/interaction/conversation_engine.yaml` (parser), `parameters/llm/task_planner.md` (instructions for the model), rgbd plugin: label map and threshold. |
| ed_sensor_integration | `feature/llm` (from `master`) | Detector labels into the object list, vote per entity. |
| ed_python | `feature/llm` (from `master`) | `Entity.existence_probability`. |
| yolo_onnx_ros | `feature/llm` (from `ros1`; `master` is ROS 2) | Configurable confidence threshold. |
| robot_launch_files | `feature/llm` (from `ros1`; `master` is ROS 2) | Writes the detector label map before ED is configured. |

To switch all of them, from the `tue_robocup` repository:

```bash
challenge_gpsr/scripts/checkout_llm_branches.sh --check   # only report
challenge_gpsr/scripts/checkout_llm_branches.sh           # check, then check out feature/llm; then tue-make
```

It checks every repository first and checks out nothing when one has uncommitted changes, commits that are not on
GitHub (except on `feature/llm` itself), a detached HEAD, or no `feature/llm` branch.

For development the planner runs on the Claude Code CLI with its own login (`LLM_PROVIDER=claude_code`, `LLM_MODEL=sonnet`,
`LLM_TIMEOUT=60`, `LLM_EFFORT=low`). A command takes about 3 to 4 s and 5,200 tokens.

Running GPSR in simulation:

1. `hero-start`
2. `hero-free-mode`. This also starts the action server (node `/state_machine`, log in `~/.ros/log/latest/state_machine-*.log`).
   Do not start a second action server: both would serve `/hero/action_server/task`.
3. `hero-rviz`
4. `rosrun challenge_gpsr gpsr.py _robot_name:=hero _test_mode:=true _skip:=true _number_of_tasks:=3 _time_limit:=5 _llm_fallback_to_ner:=false` (the parser is `llm` by default, 37zf)
5. Give a command: `hero-hear could you get me a pepsi`

In simulation the HMI also runs `random_answerer` (`hmi/tools/random_answerer`, started when `ROBOT_REAL` is not set),
which answers GPSR's questions with random grammar sentences and races typed commands. Stop it after free mode is up:
`rosnode kill /hero/hmi/random_answerer`.

Decisions so far:

- **No waypoints in the planner's vocabulary.** GPSR commands name rooms, furniture, people and objects. Returning to
  the instruction point is the challenge's job, and "come back to me" is `navigate-to operator`. A tried change that
  exposed ED's waypoints was reverted. Named doors (the rulebook's Entrance and Exit) belong in the static place list
  instead.
- **Step 1 is connecting the detector to the object list** (section 5).

## 2. Where GPSR's knowledge comes from

1. **`robocup_knowledge/environments/<ROBOT_ENV>/common.py`**, written by hand per arena: names, rooms, furniture
   (room, category, manipulable), objects (name, category, colour, size, weight), the usual location per object category
   and inspect areas. The GPSR grammar, the NER entity linker and the LLM planner are all generated from it.
2. **`challenge_gpsr.py`** in the same folder: the grammar, and the waypoints the challenge itself drives to
   (`initial_pose`, `gpsr_meeting_point`, `gpsr_exit_door_2`).
3. **ED at runtime**: geometry, areas, and what is seen. Actions resolve names to ED entities. Objects get their type
   from the YOLO label (`ed_sensor_integration` kinect plugin: `req.setType(id, cluster.label)`).

For `impuls`, ED and `robocup_knowledge` agree: every room and piece of furniture of the knowledge exists in ED.

## 3. Findings

### 3.1 Our YOLO model has 80 classes (COCO)

Evidence, all from `build/yolo_onnx_ros/resources/yolo26m/`:

- The model's metadata: "Ultralytics YOLO26m model trained on .../coco.yaml" and the class list
  `{0: 'person', ..., 79: 'toothbrush'}`.
- The weights: the last layer of the class branch at each of the three scales (`model.23.one2one_cv3.{0,1,2}.2.weight`)
  has shape `[80, 256, 1, 1]`. The network outputs exactly 80 class scores.
- Inference with onnxruntime: output `[1, 300, 6]`; over 7 inputs (3 noise images, 4 real images) of 300 detections
  each, the highest class id was 79.
- The names file is optional because the end-to-end output gives a class *number*. Without `coco.names` the label is
  empty (`sam_seg_module.cpp` only looks a name up when it exists), and ED gives the object no type at all.

Where larger numbers come from: YOLO26 *classification* models have 1,000 ImageNet classes, but they give one label per
image or crop, without boxes or masks. YOLOv8 has Open Images V7 detectors (601 classes); I found no YOLO26 version.
YOLOE-26 (open vocabulary) detects the names it is given as text, or a built-in list of 4,585 names in prompt-free mode.

### 3.2 The object list and the detector do not match

| Object list | Objects | Also a COCO class |
|---|---|---|
| `impuls` (`robocup_knowledge`) | 36 | 8: apple, banana, bowl, cup, fork, knife, orange, spoon |
| RoboCup 2026 Incheon (official) | 34 | 6: apple, cup, spoon, knife, fork, bowl |

The planner can plan "bring me a coke", but `Find` matches the requested type against the YOLO label, which for a coke
is at best "bottle". Commands about objects outside COCO cannot succeed, however good the planner is.

The fix is to change the detector to the object list, not the list to COCO. The 2027 rulebook (§3.2.5) defines the
objects: at least 30, each with "a picture, an official name, and an Object Category", from YCB, four worldwide objects
(Red Bull can, red Pringles container, solved Rubik's cube, Colgate toothpaste box) and "Local household items bought
during the competition", published on the first setup day. "Similar Objects" also count, and objects can be requested by
category and by colour, relative size, relative weight, relative position and description.

The 2024 winner (NimbRo) fine-tuned YOLO / MaskDINO per task on "63,516 object instances from 104 classes", labelled
interactively with SAM, and switched to open-vocabulary detection (mmGrounding-DINO) where that was enough.

### 3.3 What a plan step can express

A step is now an action and five roles (`object`, `person`, `source`, `destination`, `sentence`), and an entity is
`EntityDescription(id, type, location, area, category)`. The current official GPSR generator (23 command types) also
needs:

| Command types | Needs | Status |
|---|---|---|
| goToLoc, takeObjFromPlcmt, bringMeObjFromPlcmt, findObjInRoom, place | navigate, find, pick, place, hand-over | Supported |
| findPrsInRoom, followPrsAtLoc, guidePrsFromBeacToBeac with a gesture or pose | find a person by attribute | Perception has it (`Person3D`: `posture`, `tags` such as LWaving/RWaving, `shirt_colors`, `pointing_pose`; `FindPeople(properties=...)` filters on them). Action server and planner have no field for it. |
| greetClothDscInRm, countClothPrsInRoom | clothing colour and garment | Colour yes, garment no |
| countPrsInRoom | count people matching a filter | Missing (`count-and-tell` counts objects) |
| tellObjPropOnPlcmt, tellCatPropOnPlcmt | compare objects (biggest, heaviest, thinnest, ...) | Missing |
| tellPrsInfoInLoc, tellPrsInfoAtLocToPrsAtLoc | pass the result of one step to a later one | Missing |
| answerToGestPrsInRoom | answer a quiz question | `answer-question` needs SPR knowledge; the LLM can answer itself |

Descriptor lists of the generator: gestures (waving; raising left/right arm; pointing left/right), poses (sitting,
standing, lying), clothes (7 colours × 6 garments), person info (name, pose, gesture), object comparisons (biggest,
largest, smallest, heaviest, lightest, thinnest). The 2027 rulebook adds: commands are rephrased by an LLM up to 3 times,
and there is a bonus for interleaving 3 commands that are given at once.

Ways to represent plans in the literature:

1. **Fixed frames / slot filling** (what we have). Checkable, but limited to the slots. SocRob (2nd in GPSR 2024) used a
   fine-tuned Phi-3.
2. **Typed function calls over a skill API.** ProgPrompt (Python-style header of actions and objects), the 2024 GPSR
   paper with exception handling (arXiv 2405.15646), NimbRo's function calling ("about 3 to 15 functions", executed "one
   function after another" with "appropriate textual feedback").
3. **Code as Policies**: the LLM writes Python with loops and conditionals. Most expressive, hardest to check before it
   moves a robot.
4. **LLM+P**: the LLM writes a PDDL goal and a classical planner plans. Good for interleaving, but needs a hand-written
   domain and handles perception-driven tasks poorly.
5. **Behaviour trees** (BTGenBot, BTGenBot-2, LLM-as-BT-Planner): reactive, with fallbacks; fits ROS.

Proposal: a restricted, typed plan language between 1 and 2.

- Entities are descriptions, not only names, with attribute values from the rulebook's lists, e.g.
  `{kind: person, location, attributes: {gesture: raising_left_arm, pose, clothing: {color, garment}}}` and
  `{kind: object, category, attributes: {color, rank: biggest, relative_position}}`. The schema still rejects anything
  unknown.
- Steps can store results that later steps use: `p1 = find(person{gesture: waving}, in: living_room)`,
  `n = ask(p1, info: name)`, `say(to: p2, text: n)`.
- Classify the command type first, then plan with that type's schema (LLM chaining, arXiv 2609.29043: 28 task types,
  about 45% shorter prompts, better consistency; only the abstract was read).
- Validate with the action server's `configure` step and send errors back to the model.

### 3.4 Static and dynamic knowledge

Three different needs:

1. **Resolve at execution time.** "The biggest drink on the dinner table" becomes
   `object{category: drink, rank: biggest}`, and `find` picks the object from what it sees. Most GPSR commands are like
   this; this needs the descriptors of 3.3, not world access during planning.
2. **World state during planning**, when the answer depends on the current state ("is there a coke in the kitchen?",
   "bring me something to drink", interleaving three commands, what HERO is holding). Either a snapshot of ED in the
   prompt (simple, grows and goes stale; SayPlan's semantic search cut the scene given to the LLM by up to 82.1%) or tools
   the LLM calls (`find_seen_objects`, `where_was`, `robot_state`), ReAct-style. The `claude_code` backend runs the CLI
   without tools, so tools need the Messages API backend or an MCP server for ED.
3. **Feedback during execution.** Each action's result goes back to the LLM, which re-plans or asks
   (Inner Monologue: "significantly improves high-level instruction completion"; SayPlan's replanning: "near-perfect
   executability"). Today a failed step ends the task.

The structure for this is a layered world model: static rooms and places, dynamic objects and agents (Hydra's 3D scene
graph; SayPlan, ConceptGraphs and DovSG plan with such graphs). It matches the rulebook: room names, predefined
locations, location classes, object names and categories, and person names are announced on the setup days; where
objects and people are changes during a test.

- *Static, per arena:* rooms; furniture (room, class, manipulable, areas); the Entrance and Exit doors; the object list
  (name, category, prompt or picture, properties such as fragile or pourable); category to predefined location; person
  names. `robocup_knowledge/<env>/common.py` is roughly this already.
- *Dynamic, ED at runtime:* object instances (type, on which furniture, colour, size, last seen), people (name if known,
  posture, gesture, clothes, position) and the robot's state.

The object *names* stay static: the robot must be able to plan "bring me a Red Bull from the kitchen" before it has seen
one. Only which objects exist where comes from perception.

### 3.5 Actions offered to the LLM

The action server has 20 actions; the planner offers 11. Offer every task-level skill, with a typed signature, its
preconditions (e.g. holding an object) and its effects:

- Leave out the internal ones: `arm-goal`, `gripper-goal`, `reset-wm`, `demo-presentation`, `send-picture`.
- Fix, then offer: `look-at`, `point-target`, `turn-toward-sound`, `answer-question` (answer with the LLM),
  `open-door` (commented out today).
- Add what the generator needs: count people with a filter, report a person's name/pose/gesture, compare objects,
  greet or introduce to a described person, relay information between people.

## 4. Order of work

One list, worked one item at a time: every item starts with a design session (grill with docs), is built in small
increments that are each checked before the next, and is finished before the next item starts. P items are perception
(research note [vlm-or-llm.md](vlm-or-llm.md)), L items the local model. An item comes after the items it needs.

| # | Item | Needs | State |
|---|---|---|---|
| 1 | Connect the detector to the object list (section 5). | | Done |
| 2 | Descriptions for entities (schema, action server `EntityDescription`, `find`), starting with people (5c). | 1 | Done |
| 3 | Execute one step at a time with feedback: outcomes and reasons, honest navigation, time limits and stop, checks after a step, the held object, replanning, memory, asking for help (5d). | 2 | Done in simulation (3a-3g and the closing step); the robot session follows |
| L1 | A local multimodal model server (Qwen3.5-4B or -9B; HERO's GPU has 16 GB). Moved before S on 2026-11-30: it has no prerequisites and unblocks P4, L2 and A1. | | Done 2026-12-02 (5e): `llama_server_ros` and `llm_client`, the planner on `for_job`, measured on the development machine, reviewed, CI passing locally. On HERO2: measure the candidates with perception running (`llm_measure.py`), which decides L2. |
| P4 | VLM tools: `describe` (people: garment, guest description), `check` (one closed question), fallback for rejected crops (that part comes with P2). Moved before S on 2026-11-30, for the 2027 paper. Includes a simulation test of the VLM against Gazebo's ground truth (user, 2026-12-02), counting only what is visible (occlusion), with a HERO2 candidate model. And a test set of real robot images from the user (also the paper's figures), with the expected answers, run like the replan test set. | L1 | Designed 2026-12-03 (5f, 37a-37p); P4a-P4d built 2026-12-03; P4f (the review's fixes, areas 0-11) built 2026-12-06 to 2026-12-13 and validated in simulation with Claude and the local model (results in vlm-evaluation.md, decisions 37q-37zc); robot tests in 4.5. P4e (the user's review of area 11 and its fix rounds) closes P4. |
| S | Action registry: one descriptor per action (name, description, typed parameters, preconditions and effects as facts (the server checks the preconditions before a step as it checks the effects after it: hand-over and place check the hand, KNOWN_ISSUES #40), the reasons it can give) from which the plan schema, the prompt, `compile_plan`, the describe text of a replan and the fact checks are made (4.4). First it makes today's shared frame; a schema with one shape per action replaces the frame only after a local model was measured on it with the replan set (L2). | 3 | |
| D | Every time-bounded action uses its step's Deadline (robot_skills util/deadline.py, 37y), as the find does: an action that waits for a person or decides (navigate-to, ask-for-help, hand-over, guide, follow) ends with an honest outcome before the server stops it (`unreachable`, `no_answer`, the object put down) instead of `timeout`, and every blocking call inside a step (head, arm, a model request, robot.vlm's camera wait, tf and ED calls, AskYesNo's listening) is bounded by `deadline.timeout()`, so that no call runs past the stop grace. The states with fixed timeouts take `min(own, deadline)` (`or_sooner`). Impact list and regression tests first (shared states). Raised by the user 2026-12-11, after P4f area 10; not to build before area 11 is done. | 3, P4 | |
| P1 | Evaluation set for perception: the official pictures of a past competition and photos of our own objects; measures accuracy, how often "unknown" is right, and latency on HERO's GPU. | | |
| P2 | A classifier that matches object crops against the official pictures, behind `ed.classify` (vlm-or-llm 4.3, stage 2). | P1 | |
| P3 | YOLOE-26 prompted from the object list (5b; vlm-or-llm 4.3, stage 1). | P1 | |
| P6 | Look at a place in parts (the user, 2026-12-13): one generic state in robot_smach_states that inspects an entity part by part (its inspect areas from the knowledge, e.g. the closet's shelf1-shelf5; else its volumes), each part with `move_to_inspect_pose` and `look_at_segmentation_area`, used by Inspect, storing groceries (`InspectAreas`), cleanup (`CleanInspect`) and the find, which now each loop over the areas themselves. A check about a tall entity (`check_by_vlm`) then looks at it in parts and asks the VLM once with a picture of each part (llm_client already sends several images). Today such a check is `unknown` when the entity does not fit one picture. | P4 | To design, after the PR of feature/llm (the user, 2026-12-13) |
| 4 | Values between steps, bounded "for each", and the missing actions (count, compare, greet a described person, relay). | 3, S; P2-P3 to test object commands beyond the 14 objects COCO names | |
| 5 | A world-state query for planning; plan the three commands together for the interleaving bonus. | 4, P2-P3 | |
| L2 | Measure local planners on the command table on HERO, with perception running (Q23). Then the replan test set (5d, 33k) becomes a CI test with the local model: the planner's output only, no robot, no simulation. | L1, 5 | |
| 6 | Sub-goals after an inspection (Q16, increment 4). | 5, P2-P3 | |
| 7 | Pick and Place: goal facts and a greedy scheduler (vlm-or-llm 5.2); PDDL when the Finals need it. | 6, P4 | |
| P5 | Fine-tune a detector on labels made by P2. | P2 | |
| A1 | Speech to text with Whisper (local, on HERO's GPU) as an hmi server: free speech becomes text that the language model plans, and `robot.hmi.query` works unchanged for GPSR and the challenges (a grammar caller gets the sentence matched to its grammar). Today HERO hears only through dragonfly (a Windows PC, grammar-only; whether it runs on the robot is to check in the robot session) and picovoice (speech-to-intent for a few fixed contexts, not used by the hmi). Added 2026-11-30; may move earlier if missing speech blocks testing on the robot. GPU memory shared with L1 and perception: measure together (L2). | L1 | |
| R | Robot independence: make GPSR, the LLM planner, the action server and the skills they use run on any robot (HERO, and COSMO: a Booster humanoid with two hands and its own navigation), fixing the open points logged in 4.3. | all items above | Last |

Open question for the design session of item S, 6 or 7: once actions have PDDL preconditions and effects, also use them to
check a plan the LLM wrote before the robot moves (a plan validator such as VAL: every step's preconditions hold in
turn, e.g. no place before a pick-up), replacing the hand-written set-up rules of `actions/util/carrying.py`. Not
decided; raised on 2026-11-28 while building 3c.

For item S, when an action can promise `(open ?x)` (an open action, or ask-for-help opening a door): the robot names an
entity in a fact's question only by a name the environment knows (robot_smach_states `entity_descriptions`, P4f area
5), so the doors (`entry_door`, `exit_door_*`, typed `waypoint` in ED) and the appliances that open must be in the
environment's object list (robocup_knowledge), or `(open ...)` about them stays unknown. Raised by the user on
2026-12-06.

## 4.1. First list of bottlenecks toward "GPSR runs every challenge"

1. The plan runs open-loop. The planner makes the whole plan up front and a failed step ends the task. There is no feedback, no replanning and no asking.
2. The planner picks objects it hasn't seen. That's the fruit→apple problem: it has no world state while planning.
3. No descriptions. A step can only name an object or a person, not "the waving person" or "the red cup".
4. No step results. "Ask her name and tell it to me" can't be expressed.
5. Missing actions: counting people, comparing objects, greeting a described person, passing information between people, opening doors, answering questions.
6. Detector vocabulary. COCO names 14 of our 42 impuls objects, so 28 can't be detected.
7. Execution reliability. Navigation hangs that never return (what we saw) and pick-up failures. Steps need timeouts and clear failure reports.
8. Continuous behaviours such as following, waiting for a door, or "all objects" loops don't fit a fixed list of steps.
9. Where the LLM runs at the competition. claude_code is for development, a plan takes about 5 s, and venue internet is uncertain. < it should run locally. A smaller LLM. Would this be a problem or there are capable models for this (so they can plan and interact on closed-loop setting)? We have a good GPU: an RTX 4090 Laptop GPU with 16 GB.>

## 4.2. Working rules for this feature

- **Design first.** Every item starts with a design session (grill with docs). Decisions go into a table in this file
  (5, 5c, 5d), terms into GLOSSARY.md, hard-to-reverse decisions into `adr/`.
- **Small increments.** Each increment is tested (unit tests and the mock robot harness; sim runs by hand, not in CI)
  and reviewed before the next.
- **Standard shapes.** A closed list or structure (reasons, states, facts, actions, message fields) follows what robotics
  standardised or the state of the art uses, and says which: e.g. outcomes follow actionlib's status plus result codes
  (move_base_flex, MoveIt), facts follow PDDL predicates. Where no standard exists, say so and stay mappable to the
  nearest one.
- **Readable code.** Every function has a short docstring; parsing functions and output structures get an example.
  Names say what they hold in the words of the glossary (`person_took_it`, `unconfigured_action`), not `res`.
- **Branches and commits.** Branches are `feature/llm` and are listed in `challenge_gpsr/scripts/checkout_llm_branches.sh`.
  Commit messages start with the item of section 4: `[LLM-3a]`, `[LLM-4]`, `[LLM-P2]`, `[LLM-L1]`.
- **Build** with `tue-make <package> --no-deps`.
- **Any robot.** This code is a general robotics library: it must also run on other robots (a humanoid is coming).
  Prefer a hardware-independent solution; what depends on hardware (sensors, gripper type, navigation stack, joint,
  topic and frame names) sits behind an interface of the robot's own part in robot_skills, with the robot's values in
  its own parameters, and every caller copes with a robot that lacks the part (unknown, not a crash or a wrong failure).
- **No hardcoded fixes.** Never make a test or a sim run pass with a special case (one object, place, world, or "in
  simulation"). Fix the general cause, so that the result holds on the real robot and in every arena; when only a
  narrow fix is possible, say so.

- **Time limits catch malfunctions** (the user, 2026-12-11): a step's limit is well above the time it takes in normal operation, measured in simulation and on the robot with a margin; reaching it means something is wrong (37z). When a step needs more time, its limit is raised; limits never make the robot hurry.

## 4.3. Robot independence: open points

The log for item R, the last item: every robot-specific dependency found while building the other items goes into the
table below, and item R fixes them together. New work avoids adding any (rule of 4.2). First audit of the `feature/llm`
work on 2026-11-28 (rule of 4.2: the code must also run on other robots, a humanoid is
coming). Already generic: outcomes, reasons, time limits, stop and busy; facts and effects (any number of arms; a robot
that cannot sense gives unknown); grasp sensing behind robot_skills `Arm.sensed_holding()`; calibration per robot in its
parameters; the LLM backends and planner; the detector label map; the parser choice per robot. To do before another
robot can run this, most important first:

| What | Where | Why it blocks or degrades | Seam |
|---|---|---|---|
| Navigation status protocol | robot_smach_states `navigation.py`, `guidance.py` read `base.local_planner.getStatus()` (cb_base_navigation's states, deepened in 3b) | a robot with another navigation stack (walking) has to imitate that protocol | a `Base` interface (navigate to a constraint, report arrived / blocked / aborted / stopped) each robot implements |
| Hand-over crashes without a hand-over detector | action_server `hand_over.py` (`arm.handover_to_human`, joint goal `handover_to_human`) | another robot's arm without that part makes the step crash | the arm's hand-over as a robot_skills part that degrades (no detection: let go after a wait). Fixed early, in increment 3d |
| Segmentation needs the YOLO-in-ED pipeline | robot_smach_states `world_model.py` `SegmentObjects` (no `ed.classify` any more) | a robot whose ED has no rgbd detector module gets untyped objects | the choice in the robot's ED configuration, or classify as a fallback |
| Planner offers every action to every robot | action_server `llm/schema.py` `ACTIONS` | a robot without arms or people recognition is still offered pick-up or attributes | filter the actions by the robot's parts (the action factory's required skills) |
| Planner instructions describe HERO's body | hero_bringup `parameters/llm/task_planner.md` ("one arm with a gripper", "HERO") | each robot copies about 110 lines of generic rules that then drift | a generic template in action_server with the robot's name and body filled in from its bringup |
| One object per step, no "which hand" | action_server `llm/schema.py` | a two-handed robot cannot be asked to carry two things | an optional hand role, or "it" resolved per arm |
| Arm trajectory and goal names, AMIGO's pointing arm | action_server `pick_up.py`, `place.py`, `find.py`, `actions/util/carrying.py` (asks for `prepare_place`, `carrying_pose`, `handover_to_human` when available) | another robot must define `prepare_grasp`, `prepare_place`, `carrying_pose` or lose the step | keep the names as the contract in each robot's skills.yaml; point via a robot_skills gesture |
| Detector words in the arena knowledge, attribute tags of one perception stack | robocup_knowledge `impuls/common.py`; robot_smach_states `entity_descriptions.py` | another detector or people perception needs other words | per-detector aliases with the model; a people-perception adapter |
| Spoken sentences say "gripper" | action_server `outcomes.py`, `facts.py` | wrong words for a hand | say "hand", or take the wording from the robot's bringup |

## 4.4. The plan schema: what it covers and where it stops

Reviewed on 2026-11-29, during increment 3e. Four layers carry a plan and what came of it; only the facts are PDDL.

| Layer | Direction | Form | Where |
|---|---|---|---|
| Plan | model → robot | Per plan: `understanding`, `assessment`, `substitutions`, `status`, `steps`, `reply`. Per step one shared frame: `action` and the roles `object`, `person`, `source`, `destination`, `sentence`, `person_attributes`, every name an enum of the environment. 11 actions. | action_server `llm/schema.py` |
| Outcome | robot → planner | Per step: the action, its recipe step, succeeded, a reason from a closed list of 11 (as actionlib and move_base_flex result codes), the entities, a message, the effects; per task what each arm holds | action_server_msgs `StepOutcome`, `TaskResult` |
| Facts | inside an outcome | PDDL predicates, true / false / unknown, in the shape of ROSPlan's `KnowledgeItem`; each action declares its effects (post-conditions) and the server checks them (adr/0004) | action_server `facts.py` |
| Describe text | robot → model, for a replan | Each step as a call with the roles the model wrote, numbered, its outcome and checked facts, the steps that did not run, then what holds now as facts | action_server `llm/planner.py` |

**Compared with PDDL**: predicates and effects yes; typed parameters per action no (one shared frame); preconditions no;
an initial state and a goal no (the command is given in words); one domain file partly (the definition of an action is
spread over `ActionSpec`, the action class, `facts.py` and the robot's instructions). This follows LLM-Modulo: the model
proposes, symbolic checks verify (`compile_plan` before, the effect checks after). LLM+P (the model writes a PDDL
problem for a classical planner) needs a complete domain and goal, which open commands do not have; it stays for Pick and
Place (item 7).

**Compared with other systems**: skills as functions with their own typed parameters (Gemini Robotics-ER, NASA JPL's
ROSA, ProgPrompt); pre-, hold- and post-conditions on a world model (SkiROS2, PlanSys2); the state told to the model as
predicates (Embodied Agent Interface) and kept as an explicit world state (Statler); explain a failure before replanning
(REFLECT). We have post-conditions and facts; the shared frame instead of per-skill signatures, and no preconditions.

**Enough for task 3**: the shared frame covers the GPSR command grammar and is the easiest form for a small local model.
**Where it stops**: each new action with a new kind of argument (pour from / into, open a container, follow for two
minutes) either adds a role that every step carries, or stretches an existing one (hand-over's `destination` already
means "where that person is"). Item S replaces this with an action registry (one descriptor per action); preconditions come with it.

What a plan cannot say yet, and the item that closes it:

| Gap | Example | Item |
|---|---|---|
| A particular object the robot saw | "bring me the apple you saw" | 3f (ids from memory, #3) |
| Object descriptions | "the red cup", "the biggest object", "the leftmost" | 4, P2-P3 |
| Containers and states | "put it in the dishwasher", "open the door" | S, P2-P3 (`in`), P4 (`open`) |
| Quantities | "bring me two apples" | S, 4 |
| Preconditions told before a step fails | the gripper is full before a pick-up | S (until then 3d refuses at set-up and 3e replans) |
| Values between steps | "ask her name and tell it to me" | 4 |

## 4.5. The robot session: every test that needs the real robot

Run in one go when HERO is available (the user, 2026-12-11), on the feature/llm branches (`checkout_llm_branches.sh`),
with free mode and GPSR as in simulation. Each test says where its result is written. Added to as items finish.

| From | Test on HERO | Result goes to |
|---|---|---|
| 3 (3c) | Calibrate the grasp check: what the gripper reads empty and with objects of several sizes (KNOWN_ISSUES #14) | KNOWN_ISSUES #14, skills.yaml |
| 3 (3d) | The arms' records of what they hold after a set-up, a pick-up, a hand-over (#15) | KNOWN_ISSUES #15 |
| 3 | A short session of 3a-3g: a typed command with a failing step and its replan, a time limit, an effect check, ask for help (dragonfly with its 30 s listening) | 5d |
| L1 | Install on HERO2 (`tue-get install hero2`, CUDA 12.8); measure the four model candidates with perception running and choose the default per job (L1d, L2) | 5e, vlm-or-llm.md |
| P4 | The rectified image and its camera info for the VLM's pictures; latency of describe and check on HERO2 with perception running | vlm-evaluation.md |
| P4 | Partly hidden people: the keypoint threshold of a person's picture (#30); stale frames of get_rgb_depth_caminfo (#31) | KNOWN_ISSUES #30, #31 |
| P4f 10 | Faces kept in ED by face auto-enrolment, the possible leak (#32): a find in a room with 3-4 people, repeated, watching ED's person entities and memory | KNOWN_ISSUES #32 |
| P4f 10 | The GPU total of HERO2 with the model server at `parallel: 4`, `context: 65536` and perception running; the time per look of a person search (37w) | 37w, KNOWN_ISSUES #27 |
| P4f 10 | The time to ask a person (drive, the sentence, listening; `seconds_to_ask_a_person`, 45 s from simulation) and whether the find step's 300 s holds (37y, 37z) | 37y, skills.yaml |
| P4f 37ze | The design review's new behaviour: how close HERO stops at a person (`approach_distance` 0.7 m, to talk and hand over) and at an object it is sent to after a find (`NavigateToObserve`, before the object's 'near' area); the arm lift's limit now from skills.yaml (0.67 m, was 0.69 m in code) for a high look and a high pregrasp; one pose per inspected area (no RISE) | 37ze, skills.yaml |
| P4f 10 | The gate of PeopleMemory (0.6 m + 0.1 m/s, at most 0.8 m) on real detections of people seen in two looks (37x) | 37x The gate is capped at `max_gate` 0.8 m (review r2 F1), so a person seen long ago is not matched from far away. |
| P4f 11 | A hand-over to a described person end to end: "bring me an apple from the dinner table" to the person in a given garment (pick-up, the person found by the VLM, the drive to them, the hand-over: who takes it, or "nobody took it"); in simulation the pick-up failed every time (KNOWN_ISSUES #35) | 37zc, KNOWN_ISSUES #35 |
| P4f 11 | The colour extractor's `failed_properties` through people_recognizer_3d on real frames (in simulation only the dummy carries it), and a segmentation model that throws (PERCEPTION_FAILED; no unit test, it needs a failing model) | 37t |
| P4f 11 | HERO's inspect pose (37za): a check and a segmentation of the closet's top shelf with the arm lift raised and the base turned; a low look after it lowers the arm (no arm in the picture) | 37za |

## 5. Detector labels and the object list (implemented)

Decided on 2026-11-25 (design session Q1 to Q27), implemented on the `feature/llm` branches.

**Principle.** The object list (`robocup_knowledge/environments/<ROBOT_ENV>/common.py`) is the truth. Every label of the
detector is translated once, where it enters ED, into an object of the list, a category of the list, *drop*, or no type.
ED then only holds names of the object list, so `Find`, the challenges and the planner speak one vocabulary. The same
design takes a model with more classes, a fine-tuned model (labels equal the names) or an open-vocabulary model (labels
generated from the names): only its files and its configuration change.

```
 launch: common.py (ROBOT_ENV) ──► detector_label_map ──► ~/.ros/detector_label_map.yaml ──► ED rgbd plugin
 run:    camera ─► YOLO "bottle" ─► map: drink ─► vote per entity ─► ED type "drink"
         GPSR / action_server / Find read common.py directly and compare with the ED types
```

| Part | Repository | What |
|---|---|---|
| Object list | tue_robocup `robocup_knowledge` | Optional fields in `common.py`: `aliases` on objects ("cola" for "coke"), `aliases` on locations (furniture labels, dropped), `category_aliases` (`drink: ["bottle", "wine glass"]`), `detector_ignore` (`["person"]`). Set for `impuls`. |
| Label map | tue_robocup `robocup_knowledge` | `detector_labels.py` and `rosrun robocup_knowledge detector_label_map`: builds the map (normalised: lower case, spaces, `-` and `_` alike); a label with two different meanings is an error, furniture sharing a label is not; an object named like its category wins. `--labels <model>/coco.names` prints what a model matches and which objects it cannot name; `--out <file> -- <command>` writes the map and runs the command. |
| Launch | robot_launch_files | `world_model.launch`: `ed_configure` runs through `detector_label_map`, so the map is current before ED is configured. If the map cannot be made, ED is configured anyway and uses the model's labels. |
| ED plugin | ed_sensor_integration | `labels.h/.cpp`: the map, and a vote per entity (confidence-weighted, totals fade by 0.9 per detection, a tie goes to the latest; a type that loses is removed from the entity). `sam_seg_module.cpp` translates labels after YOLO and drops boxes before SAM. `surface_label_map` removed (the drop list replaces it). |
| Threshold | yolo_onnx_ros, hero_bringup | `yolo_confidence_threshold` (0.4) in `world_model_plugin_rgbd.yaml`, used by both backends. |
| Probability | ed_python | `Entity.existence_probability` (merged `feature/entity-existence-probability-update`). |
| Find | tue_robocup `robot_smach_states` | `navigation/find.py`: an entity matches a category when it is an object of it, or when its type is the category itself. A named object stays strict: "the coke" never accepts a `drink`. |

Check what a model can tell during the setup days:

```bash
rosrun robocup_knowledge detector_label_map --labels $TUE_ENV_WS_DIR/build/yolo_onnx_ros/resources/yolo26m/coco.names
```

For COCO and `impuls`: 14 of the 80 labels match (8 objects: apple, banana, orange, bowl, cup, fork, knife, spoon;
`bottle` and `wine glass` → drink; `person`, `dining table`, `couch`, `refrigerator` dropped). 28 objects cannot be
named by this model.

Tests:

- `robocup_knowledge/test/test_detector_labels.py` (13): normalisation, objects, categories, drops, ambiguity, and the
  map of every environment.
- `ed_sensor_integration/test/test_labels.cpp` (7): normalisation, loading the map, and the vote (10× drink + 1× dog
  stays drink; a tie goes to the latest; a cup replaced by a bowl becomes a bowl after at most 6 detections).
- `robot_smach_states/test/navigation/test_find.py` (3): category matching and strict named objects.

Results in simulation (`impuls`): see the progress log.

Known limits:

- COCO is coarse: in simulation it sees the coke can as `cup` (0.41) and only weakly as `bottle` (0.05), and no banana
  at all from the inspection view. "Bring me the coke" cannot work with this model; that needs one of the models below.
- The existence probability is the winner's share of the vote: an entity seen with one type only gets 1.0, however low
  the detection confidence was. The threshold filters weak detections.
- The planner only uses categories in `find`; "bring me something to drink" makes it choose one drink by name.

## 5b. Next: a model that names the competition objects

The design above takes these as configuration:

- **Open vocabulary (YOLOE-26).** `ultralytics` 8.4.14 (installed) has a detection-only config `yoloe-26.yaml`;
  `set_classes(prompts)` and the exporter bake the prompts into an ordinary detector with one `[1, 300, 6]` output, which
  our C++ already reads. Prompts come from the object names, or from aliases (a descriptive prompt such as "red bull
  energy drink can" as alias of `red_bull`), so the labels map back through the label map. Check per object with the
  check command. Brand items may be weak; every official object comes with a picture for visual prompts.
- **Fine-tuned on the announced objects.** The labels are the object names; the label map matches them by name.

## 5c. Descriptions for entities (implemented)

Decided on 2026-11-26 (design session Q1 to Q25), implemented and pushed on the `feature/llm` branches (action_server,
tue_robocup, hero_bringup, people_recognition). Terms: GLOSSARY.md (Description, Attribute, Skill, Sub-goal); decisions
that are hard to reverse: adr/0001 and adr/0002; what is still wrong: KNOWN_ISSUES.md.

**Principle.** A step describes the object or person it needs ("a drink", "the waving person in the kitchen"); HERO
picks the entity that fits when it sees what is there. The planner never names an object it has not seen (adr/0001).

| # | Decision |
|---|---|
| Q1 | The category fix (category in pick-up, hand-over, place) is the object half of this feature, done first. |
| Q2 | The planner passes descriptions on; it never picks a concrete object itself. |
| Q3 | Terms: **Description** (what a step says about the entity it needs) and **Attribute** (one property of it, from a fixed list). Not "descriptor" or "filter". Examples in the glossary and in the code. |
| Q4 | Attributes are closed lists from the rulebook: gesture, pose, clothing colour, garment. Free text may come later as one more attribute. |
| Q5 | The plan keeps its frame (action + roles); the object and person roles become descriptions. Check the regression of every producer and challenge first. |
| Q6 | For now GPSR handles commands and the challenges keep their state machines (A); later their parts become skills (B), see Q17. |
| Q7 | Docs first local, then into a shared repo (now `challenge_gpsr/doc`). |
| Q8 | The next feature is honest outcomes and feedback (order of work item 3). |
| Q9 | An `attributes` dict is added inside the existing entity description; no key is renamed, older producers keep working. |
| Q10 | Attribute values perception cannot check (garment) stay in the schema; HERO matches on what it can check and says what it could not. |
| Q11 | Cheap perception gaps closed in people_recognition: standing, pointing left/right, raising left/right arm. |
| Q12 | Objects get only the category now; colour and comparisons (biggest, heaviest) come with step results (item 4). |
| Q13 | Every action that takes a person finds a described person the same way; the find and follow bugs that defeated this were fixed. |
| Q14 | One matching rule (`robot_smach_states/util/entity_descriptions.py`), case- and order-insensitive, with unit tests. |
| Q15 | The dummy people recognition in simulation reports fixed people from a parameter, so sim tests repeat. |
| Q16 | Long-term architecture: (f) hybrid (research note [hierarchical-task-planning.md](hierarchical-task-planning.md)), in increments: 1. honest outcomes, 2. replan a failed step, 3. values between steps and bounded "for each", 4. sub-goals after an inspection. |
| Q17 | Pilot for long-horizon planning: the 2027 Pick and Place Challenge, with parts of existing challenges as skills (A+B hybrid). |
| Q18 | No offline fallback for long tasks now; developers use Claude, the real robot will need a local LLM (evaluate in Q23). The NER model stays the GPSR fallback (adr/0003). |
| Q19 | A regression harness first: recipes configured on the mock robot, no roscore, with a time limit, run in CI. Sim tests stay out of CI. |
| Q20 | Fixed in this feature: the configure loop limit (hang), `None == None` matches, place with a category, arrival checks by id. |
| Q21 | "Already holding it" compares descriptions while configuring (`description_satisfies`); the entity rule decides at runtime. |
| Q22 | `FindPeople` itself uses the new rule, with tests for the filters of receptionist, stickler_for_rules and restaurant. |
| Q23 | Local models are chosen by measuring them on our commands (validity, correctness, latency with perception running), on the robot's GPU, not on a laptop. Not started. |
| Q24 | Terms: **Action** (what a step does), **Skill** (an action that runs a tested state machine inside), **Sub-goal**. |
| Q25 | The two ADRs written; rule: every new branch is `feature/llm` and goes into `checkout_llm_branches.sh`. |

## 5d. Execute one step at a time with feedback (designing)

Decided on 2026-11-28 (design session, four rounds), order of work item 3. Terms: GLOSSARY.md (Outcome, Reason, Replan,
Memory, Fact, Effect); what it fixes: KNOWN_ISSUES.md #2, #3, #4, #9 to #12.

**Principle.** HERO plans the whole command, runs it step by step, and judges every step itself: the action declares
the facts that must hold afterwards (its effects), and the action server checks them, together with the skill's own
result and a time limit. A failed step stops the plan with a reason, and the planner plans the rest of the command
again from the outcomes and what HERO holds. The language model is called at the start and after a failure, never
after a step that succeeded.

```
plan the whole command (LLM, one call; memory of the last commands as facts)
  └─ step → outcome = skill result + effect facts checked + time limit
       ├─ succeeded → next step → ... → report "Done: ..."
       └─ failed + reason → replan the rest (LLM) or ask the user → ... → report what was done, what failed, what HERO holds
```

| # | Decision |
|---|---|
| 1 | Scope: honest outcomes, time limits and a reliable stop, checks after a step, the held object (#2, #4), replanning, memory (#3), an honest final report, asking for help. Out: values between steps and "for each" (item 4), a world-state query and interleaving (item 5), a local model (L1, L2). |
| 2 | Plan the whole command, run it, and on a failure replan the rest (option A); not step by step with the LLM. A better hierarchical approach (sub-goals, checks only where needed) is item 6. |
| 3 | What HERO holds comes from the robot's arms when a task is set up, not from the step before. |
| 4 | Every step gets an **outcome** with a **reason** from a closed list (glossary), and what it found or holds. |
| 5 | Memory: the last 5 commands (command, outcomes, reply, held at the end), given to the planner as compact facts. |
| 6 | Extras in this item: an honest final report, an "ask for help" action, a reliable stop (the same mechanism as the time limits). |
| 7 | One order of work for planning, perception and the local model (section 4), one item at a time. |
| 8 | Checks after a step are part of the outcome and do not change the loop of 2: a check that disagrees turns "succeeded" into a failure with a reason. Gripper and world model now, the VLM later (P4), never as the only judge. |
| 9 | A replan covers the rest of the current sub-goal; until item 6 a command is one sub-goal. Which checks run is set per action: none after say, ask, answer or inspect. |
| 10 | Outcomes and memory go to the planner as compact facts, about one line per step, so that a small local model can use them later. |
| 11 | Time limits per action from a fixed table in the action server (navigate 120 s, find 120 s, pick-up 180 s, place 120 s, hand-over 90 s (60 s was less than its three waits of 10 s and three arm motions), say 20 s, answer/ask 60 s, inspect 90 s, count/tell 90 s, guide 180 s, follow 300 s; tuned from logs). The server keeps the time and records `timeout` itself; a plan cannot set limits. |
| 12 | Navigation made honest in two central places, `robot_skills` `base.py` (how a drive ended) and `NavigateTo` (a stop is not "arrived"; the blocked loop and `get_plan` get limits), with the same outcome names, so no challenge needs rewiring. The server records why it stopped a step. |
| 13 | Every action's cancel asks its state machine to preempt; after a grace of 15 s the server reports `timeout` and is **busy** (refuses new tasks with a reason) until the step ends. The "sudo kill" fallback stays as the last resort. |
| 14 | `Task.action`: the result gets typed `StepOutcome[] outcomes` (action, succeeded, reason, entity ids found or held, message) and `held` (per arm); the feedback gets the last outcome. `client.py` result numbers fixed (CONFIGURATION_FAILED was UNKNOWN). |
| 15 | Replan on not found, unreachable, grasp failed, place failed, gripper full, person lost, no answer, timeout; never on cancelled or crashed. The counter resets when the new plan gets past the failed step (one step succeeds); at most 5 replans per command. |
| 16 | The plan-run-replan loop lives in conversation_engine (GPSR subclasses it). With the NER parser there is no replan, but the honest report and the held object apply. GPSR's default parser becomes `llm`, NER stays the fallback. |
| 17 | The planner may put an entity id from memory or from an outcome into a description; HERO uses that entity if the world model still has it, otherwise the rest of the description (adr/0001). |
| 18 | `ask_for_help {sentence}`: HERO asks and waits for "done"/"yes" or a refusal; no answer in time is `no answer`. Usable in a first plan and in a replan. |
| 19 | Reasons per action: navigate: unreachable; find: not found; pick-up: gripper full, not found, grasp failed; place: unreachable, place failed; hand-over: not found (when nobody took the object but the gripper is empty, it succeeds and says so: nobody pulls at it in simulation); guide: unreachable, person lost; follow: person lost; answer, ask, tell name: not found, no answer; count and tell: not found (a count of 0 succeeds); inspect: unreachable (an empty table succeeds); ask for help: no answer; every action: timeout, cancelled, crashed. A step that cannot be set up (unknown place or action) is `not possible`. Where a skill cannot tell reasons apart yet, it gives the general one. |
| 20 | Built in increments, each reviewed and tested before the next (table below). |
| 21 | Perception P1 to P3 come after this item and before item 4. |
| 22 | The final report is built from the outcomes by templates (not by the LLM). After a failure: what the step before did, what failed and why, what HERO holds. After a success: the steps' own messages, as before. Details go to the log and the UI. |
| 23 | Memory is a list in conversation_engine (the last 5 entries), written to the log for debugging, not read from a file. Cleared on restart, by "forget that" (the last entry) or "forget everything" (matched by the engine), and when the next command comes more than 15 minutes after the last. Not cleared between the commands of a GPSR run. |
| 24 | Tests of replanning use a scripted planner (given plans for given inputs) with the mock robot; runs with a real LLM stay manual. A local LLM may take this role later. |
| 25 | A step's outcome is judged by the action server against the **effects** each action declares as **facts** (`holding`, `at`, `exists` first; `on`, `in` with perception; `open` with the VLM), with the skill's result and the timer as further inputs. The fact checker is a parser-neutral module, reused later for sub-goals (item 6), Pick and Place goal facts (item 7) and VLM facts (P4). ADR 0004, written with increment 3c. |
| 26 | A replan may ask the user a question instead of returning a plan; questions do not count as replans. |
| 27 | (3c) Facts are PDDL predicates written as in PDDL, `(holding arm_center apple-3)`, in a small `Fact` class of our own; their message has the shape of ROSPlan's `KnowledgeItem` (predicate, arguments) with a state true / false / unknown. No PDDL library until a planner is needed (item 7; `unified-planning` is the first candidate, check Python 3.8 then). |
| 28 | (3c) Effects per action: pick-up `(holding ?arm ?entity)`, place and hand-over `(hand-empty ?arm)`, navigate-to `(robot-at ?place)`, find `(at ?entity ?place)`; say, ask, answer, tell and inspect none. Each action declares them next to its own code. |
| 29 | (3c) Evidence: holding by the arm's record and two physical signals that do not move anything: the finger opening (fully closed = nothing between the fingers) and the weight the grasp added at the wrist (Grab reads the wrist force before closing and after lifting). Fully closed → false; part-open with weight → true; otherwise unknown. The closed value and thresholds are calibration per robot (hero_description skills.yaml; the simulator's in hero_bringup). The active grasp detector was dropped: in Gazebo it said "empty" with the apple held, and it loosens the grip. A camera check only if these two turn out not good enough. hand-empty by the arm's record (a physical check comes as `(on ...)` with perception); robot-at by the honest arrival of 3b; at by the world model. |
| 29a | (3c) How an arm senses a grasp is the robot's business: robot_skills `Arm.sensed_holding()` answers HOLDING / EMPTY / UNKNOWN (robot_skills' `GripperMeasurement`) from whatever sensors the arm has: HERO the finger opening and the grasp weight, AMIGO its grasp sensor, another robot by overriding the method. The action server has no robot-specific code; an arm without grasp sensing gives unknown. |
| 29b | (3c) When an effect is found false, what was sensed corrects the robot's records (a false holding clears the arm's record); an unknown changes nothing. |
| 30 | (3c) A check that cannot tell gives unknown; an unknown never fails a step. |
| 31 | (3c) A false effect fails the step with the action's reason: holding → grasp failed, hand-empty after place → place failed, after hand-over → not possible, robot-at → unreachable, at → not found. |
| 32a | (3d) Set-up tracks what the arms hold (context `held`, apart from "the object of the previous step"): it starts from the robot's arms, pick-up adds, place and hand-over remove (each action's `held_after_setup`), other steps pass it on. In planning terms: state progression, with the same holding / hand-empty facts as 3c. |
| 32b | (3d) When every grasping arm holds something (now or after earlier steps), a pick-up is refused at set-up, reason `gripper_full`, naming what is held; nothing is put down automatically (the planner or the user decides). Set-up failures carry a reason. |
| 32c | (3d) A step about an object already held uses it (place, hand-over: also "it"; pick-up: an explicit description only, since its "it" is the object found before). Any number of arms: free arms are counted with robot_skills `get_arm`. |
| 32d | (3d) Hand-over on any arm: no `handover_to_human` pose → hand over where the arm is; no hand-over detector → hold the object out 5 s, then let go ("nobody took it"). |
| 33a | (3e) A replan asks the planner with the command, the questions and answers, and what happened, as compact facts: the plan, one line per step (succeeded or failed with its reason, what it found, the checked effects), what the robot holds now, and "Plan what is left of the command". Same plan format and checks (ADR 0003); the robot's instructions explain the form. |
| 33b | (3e) The planner's answer to a replan: `ok` is sent; `needs_clarification` asks the user and is not counted; `unsupported` ends the command with the planner's reason. |
| 33c | (3e) Replan on the reasons of decision 15, including gripper full refused at set-up; not on cancelled, crashed or not possible (tell the user, wait for the next command); missing information stays a question. |
| 33d | (3e) At every failure the user hears the honest report, then the new plan's reply; at the end the last task's report. |
| 33e | (3e) At most 2 replans in a row without progress (reset when a step of the new plan succeeds), at most 5 per command, and none when a new plan fails at the same step for the same reason as the one before. Changed by 35i: the third identical failure in a row ends the command. |
| 33f | (3e) GPSR's parser is chosen by each robot's bringup (HERO: `parameters/interaction/conversation_engine.yaml`, `parser: llm`); `gpsr.py`'s code default stays, so no robot gets the LLM without choosing it. Decision 16 is met by HERO's configuration. _Replaced by 37zf: the code default is `llm` now._ |
| 33g | (3e) Tests: the engine with a scripted planner and a recording action client; one sim run with the real LLM and `SIM_TRUE_POSE`, checked against the ground truth. |
| 33h | (3e) The outcomes of a command's tasks are kept in the engine per command and dropped when the next command starts (3f turns them into memory). Slim log lines in the style of the engine's (`Task sent: ...`), shown in the GPSR terminal. |
| 33i | (3e, 2026-11-29) What happened is told as calls with every role the model wrote, numbered by plan step: `2. pick-up(object=apple, source=dinner_table): failed, grasp_failed; ...`, a step that did not run as `3. hand-over(object=apple, person=operator): not run`, an action the robot added at set-up (a drive before a hand-over) inside its step, then `Now:` and what holds as facts with what each held entity is (`(holding arm_center coke-1) true; coke-1 is a coke`), or `nothing held` (the outcome lists only the arms that hold something). Each outcome carries the number of its recipe step (`StepOutcome.step`), so the text does not guess which outcome belongs to which step. Nothing is lost (the sentence of `say`, the person of a hand-over, person attributes), and the state is in the facts that 3f's memory keeps (4.4). The text is the plan schema itself, not the recipe (the model reads what it writes; the recipe stays the action server's format, adr/0003): `describe_step` writes every key of the step and lists no roles, and a unit test fills every property of the plan schema and checks that each one is told, so a new role needs no change there. |
| 33j | (3e) The plan gets an `assessment` before its status: empty for a first plan, one sentence for a replan on what went wrong and what is tried now (explain, then replan, as REFLECT). It is logged with the replan. The effort of the model stays low. |
| 33k | (3e) A replan test set: scripted failure histories (not found, grasp failed, gripper full, unreachable, a failed hand-over, a failed tell-name, person lost, a failure that should end as unsupported) sent to the real planner and checked for what a sensible plan must contain. Run by hand like the smoke test (`action_server/scripts/llm_replan_eval.py`, `--repeat N`); the set stays for 3f, item S and the local model (L2). First result (Sonnet, effort low): 18 of 18 sensible over two runs of 9 cases, after two checks were corrected (a hand-over with a source fetches the object itself). Decided 2026-11-29: the script stays a manual tool and is not part of the test suite (it needs the real model: credentials, cost, answers that vary); its cases are not run in CI without the model either. With a local model (L2) it becomes a CI test of the planner's output only, never of the robot's actions; simulation never runs in CI. |
| 33m | (3e) The instructions said both "try once more" and "a way that already failed for the same reason is not planned again"; the model then retried an unreachable place with an assessment that contradicted itself. Now as the engine's guard (33e): a way is tried at most twice, and `unreachable` gets "try once more, then another place or ask". |
| 33l | (3e) The shared role frame stays for 3e-3g; the action registry is item S (4.4). Gaps of the schema are listed in 4.4 with the item that closes each. |
| 34a | (3f, 2026-11-29) A memory entry per finished command: the command with its questions and answers, the last try in the form of 3e (calls per plan step, outcomes, facts), one result line, what was held at the end; earlier tries of that command are left out. The text is made in one function (the planner's), so the form can be replaced as a whole when a model needs another. |
| 34b | (3f) Memory goes into the request as its own block before the command, oldest first, apart from the command's own "What happened". |
| 34c | (3f) Objects HERO handled get an **anchor** (type and a number, `apple-1`), kept with the world-model id in memory. The plan schema's object list takes the anchors in memory (built per request), `compile_plan` turns an anchor into a description with the world-model id and the type, and the replan text uses anchors instead of world-model ids. |
| 34d | (3f) "Forget that" and "forget everything" are recognised by the engine by text, like "stop", not by the model; HERO confirms. For now; whether GPSR's grammar gets the phrases is decided with 34c's GPSR questions. |
| 34e | (3f) Tests: the engine with a scripted planner (entries, limit, clearing, forgetting), the memory text in unit tests, memory cases in `llm_replan_eval.py` (one manual script; a case can carry earlier commands), one sim run of #3's example checked in Gazebo. |
| 34f | (3f) The instructions get one rule, no trigger words or examples: earlier commands are context, used only when the new command refers back to them. Test cases in both directions (#3's "a banana then?" uses memory, "go to the kitchen" after a fetch ignores it); examples only if a case fails. Measured 2026-11-29 (5 memory cases, twice): the model used memory for what to do but took the usual place instead of the earlier command's ("a banana then?" from the closet). Two causes, both fixed in the instructions: the rule "no place given: the usual place" did not count an earlier command (a rule conflict, as in 33m), and one example was needed ("a fanta then?" after a coke from the cabinet: other objects and places than the test cases). Then 10 of 10 sensible; "go to the kitchen" still ignores memory. |
| 34u | (3f-2, built) Memory in the engine: a command is remembered where every conversation ends (`_start_new_conversation`), from its record: the steps of its last plan, its last task (a question of the action server is not a task), the last thing HERO said when it gave up. Result: `succeeded`, `failed (<reason>)`, `failed (<reason>); then: "<reply>"` (a replan gave up), `not done: "<reply>"`. The text: `describe_remembered_command` (34a) and `describe_unplanned_command` (34g), one function each, put together by `describe_memory` before `New command:`. Logged as `Memory: '<command>' <result> (<n> remembered)`. |
| 34v | (3f-3, built) Anchors in action_server `llm/anchors.py` (`Anchors`): one name per world-model id, where each object was last (a checked `at`, a place's destination, held by an arm, given to a person), and outcomes turned into what the model sees (`for_model`). The engine updates them after every task, tells replans and memory by anchors, and keeps only the anchors memory mentions. The schema's object list gets the anchors per request; `compile_plan` makes an anchor `{id, type}`, adds the last place as the source of a fetch, and sends back an anchor given away or used for a kind (count). In robot_smach_states, a description with an id is fitted only by that object (`description_satisfies`) and find puts that object first when the look saw it (`entities_from_description`); action_server find says "the apple I saw before" or "another apple", and a held object carries its id. The instructions explain anchors in one paragraph. Test set with the real model (2026-11-29, Sonnet, effort low, twice each): 35 of 36 sensible: replan 18 of 18, anchors 8 of 8 ("put it back" names apple-1 with the closet as source; "an apple from the closet" uses the kind; a handed-over apple is not fetched, the model asks), memory 9 of 10 ("an apple too" took the usual place once: a looser reference than "then?"; not tuned further). |
| 34w | (3f-4, simulation 2026-11-29, GPSR through `gpsr.py` with typed commands, `SIM_TRUE_POSE`) What 3f decides worked in every run: S1 "an apple too" was planned from the dinner table of the earlier command; S3 "bring it to me" became `hand-over` of the anchored apple (`{id: 4c8c…, type: apple}`) and find said "I found the apple I saw before" (the world model kept the id); in S5 a replan named the found banana by its anchor ("try grasping it again there"); S6 "go to the kitchen" was only a drive (memory ignored); S7 after "forget everything" GPSR listened again and "bring it to me" was asked about. The robot's physical results were limited by the simulator: #13 (every drive refused, three of five runs; restarts), the grasp check's false holding (#16: S3 "succeeded" while Gazebo shows no apple moved), the dinner table's banana not detected (#21), finds and drives that timed out. Not run: S2 ("put it back") and S4 (the anchored apple moved away), which need a real grasp and several drives; S8 (#20) did not reach the cabinet. #19 and #20 are covered by their unit tests. Found while testing and fixed: after "forget ..." an engine that listens for commands (GPSR) listens again. |
| 34g | (3f) Commands without a plan are remembered too, in a function of their own: a command the model answered without steps (unsupported, or a question left unanswered) with its reply as the result; a command the NER parser handled with its outcomes per action. |
| 34h | (3f) GPSR's reset before each command keeps the head and arm poses but no longer resets the world model and no longer opens a gripper that holds something (#19). Built (3f-1) as two options of robot_skills `Robot.reset(keep_world_model, keep_held)`, off by default so every other challenge resets as before; an arm that holds something is left as it is, also its pose (it is in its carrying pose; moving it with an object risks losing it). |
| 34i | (3f) A look that segments nothing is not found: find no longer takes the nearest entity of the type elsewhere (#20). With regression tests for this and for 34h. Built (3f-1) in robot_smach_states `entities_from_description`: a list of ids (also empty) restricts, None searches the whole world model. |
| 34j | (3f) Anchors for objects only; people keep their names and descriptions (they move, and their entities in the world model are short-lived). |
| 34k | (3f) "Forget that" / "forget everything" are not added to the GPSR grammar: typed and in free mode only; in GPSR memory clears by the 15-minute gap and a restart (decision 23). |
| 34l | (3f) Find with an anchor: look where the object was last seen; it is that object only when the world model's own association kept its id in this look (ed_sensor_integration `association.cpp`: within 0.2 m), otherwise the step falls back to the rest of the description (decision 17); the outcome says which. GPSR and the action server do no matching of their own. Two objects closer than 0.2 m can swap ids (perception's limit, noted for the P items). |
| 34m | (3f) An anchor stays the same while memory lasts: one anchor per world-model id, numbers per type counting up, not reused until memory is cleared; an anchor leaves with the last remembered command that mentions it. |
| 34n | (3f) An anchor works in every step that takes an object (find, pick-up, place, hand-over); set-up adds the find with the anchor as it adds a find for a type, and a held object is matched by its world-model id. |
| 34o | (3f) Memory keeps one "last seen at" per anchor: a find's checked `at` fact; after a place its destination (by the arm's record until perception gives `on`); after a hand-over "given to" the person, not fetchable. |
| 34p | (3f) Regression for 34h and 34i: robot_smach_states `test_find.py` (an empty look is not found; no list still searches everything), the action_server tests per file (#18), a unit test of GPSR's reset with the mock robot; in simulation a set of memory scenarios (below), each checked against the ground truth. |
| 34q | (3f) Simulation scenarios, each checked against the ground truth (GPSR ones through `gpsr.py` with typed commands; failures repeated before concluding): S1 "bring me a banana from the dinner table" → "an apple too" (#3, the place from memory); S2 "take an apple from the dinner table to the closet" → "put it back" (anchor, last seen after a place; the same apple back); S3 "find an apple on the dinner table" → "bring it to me" (find with an anchor); S4 as S3 with that apple moved away in Gazebo between the commands (the fallback); S5 "pick up the banana from the dinner table" → "give it to me" (the reset keeps it held); S6 after S1 "go to the kitchen" (memory ignored); S7 typed "forget everything" → "bring it to me" (HERO asks what); S8 after apples were seen on the dinner table, "find an apple on the cabinet" (#20: not found). The memory limit is checked in unit tests. |
| 34r | (3f) Built in four parts, each tested before the next, one review at the end with the simulation results: 3f-1 #19 and #20 with their regression tests; 3f-2 memory in the engine, its text (34a, 34g), the instructions rule, scripted-planner tests and test-set cases; 3f-3 anchors (schema per request, `compile_plan`, find with an anchor, held matched by id); 3f-4 the scenarios of 34q. |
| 34s | (3f) adr/0001 is amended for anchors instead of a new ADR. |
| 34t | (3f) The simulated world added before 3e (shelf objects, simulated people and the dummy people recognition) is reviewed with 3f and committed as its own `[LLM-3f]` commit in each repository. |
| 35a | (3g, 2026-11-30) Two kinds of asking, apart in the glossary: a **question** (what the person wants; part of planning, the answer changes the plan) and a **help request** (a person does something in the world that HERO cannot; a step of the plan with an outcome). `say` stays a step that expects no answer. |
| 35b | (3g) The action `ask-for-help` with one role, `sentence`: what HERO asks, written by the model in plain words. No new role (33l). |
| 35c | (3g) `ask-for-help` declares no effects (like `say`): its outcome only says what the person answered (done, refused, no answer). Whether the help happened is checked by the next step's own effects (the drive through the door: `robot-at`; picking the object up from where the person put it: `holding`). Facts such as `(open dishwasher)` come with P4. |
| 35d | (3g) A plan with `ask-for-help` counts in the replan budget like any other (33e); a help request that succeeds is progress. |
| 35e | (3g) A help request only asks a person to change something in the world that HERO then uses with its own steps: open or close a door or container, move an object to where HERO can reach it, move an obstacle; never to put something into HERO's gripper or take it out (the gripper would close on cue). Example: grasp failed twice on the top shelf -> `ask-for-help("Could you put the cereal from the top shelf on the dinner table?")`, then `hand-over(object=cereal, source=dinner_table, person=operator)`. Asked only for what no action of HERO can do, or after HERO's own way failed twice for the same reason; never instead of an action HERO has. Receiving an object from a person (robot_smach_states `HandoverFromHuman`) is a possible later action (item S). |
| 35f | (3g) The answer is heard with a phrase grammar and matched on the sentence, without a model call (the model is called at the start and after a failure only, decision 2; speech recognition only hears grammar sentences anyway). Done: "done", "yes", "okay", "ready", "finished", "I did it", "it is done", "go ahead", "you can continue" -> succeeded. Refused: "no", "I can not", "I cannot do that", "sorry no", "not now" -> failed `not_possible`: no replan, HERO reports and stops. Anything else (typed) -> HERO asks again. The lists are in one place, the action. An open answer read by a local model with free speech recognition: later (L1). |
| 35g | (3g) Listening: HERO says the request and "Please tell me when it is done", listens 30 s in one query (no gaps), says "I am still waiting. Please tell me when it is done", listens 30 s more, then `no answer` (a replan reason). Step time limit 90 s. To check on the robot: dragonfly with a 30 s query. |
| 35h | (3g) Tests: the action with a fake hmi (done, refused, silence, an unknown answer), the recipe harness, test-set cases (help after a repeated failure, help in a first plan, no help when HERO has its own way), and simulation scenarios through GPSR with `hmi_type.py` as the person: H1 grasp failed twice, help "put it on the dinner table", the object moved in Gazebo, "I did it"; H2 "done" without moving it; H3 refused; H4 no answer; H5 help in the first plan; H6 no help when HERO can; H7 answer phrases and an unknown one. Each checked against the ground truth. |
| 35i | (3g, 2026-11-30, found in simulation H6) After the same step failed for the same reason twice in a row, the engine asks the planner once more instead of ending the command (33e ended it): the instructions forbid that way a third time (33m), so the planner plans another way, a help request (35e) or `unsupported`. A third identical failure in a row ends the command (`MAX_SAME_FAILURES = 3`); the limits of 2 replans without progress and 5 per command stay. Without this a help request after a repeated failure could never be planned. |
| 35j | (3g, built and tested 2026-11-30) Test set with the real model: 42 of 42 sensible over two runs (the help cases: after two failed grasps "Could you put the cereal ... on the dinner table?" then a hand-over from there; "open the door" asks in the first plan; "bring me the apple" asks nothing). Simulation through GPSR: H5 help in the first plan, "I did it" -> succeeded; H3 "I can not" -> `not_possible`, no replan, honest report; H4 silence -> two windows of 30 s, `no answer`, one more request, then it stops; H7 "maybe" -> asked again, "it is done" -> succeeded; H6 no help when HERO can; H1 and H2 the help after a repeated failure (35i) with "I did it" / "done": planned and answered as designed, the following fetch was unreachable (#13), so whether HERO finds the object where the person put it (H1) or honestly does not find it (H2) was not shown in simulation. |
| 32 | (3c) The checks live in `action_server/facts.py`; the server checks the effects after a step that says it succeeded and lists them in the outcome. adr/0004. |

| Inc. | What | Test | State |
|---|---|---|---|
| 3a | Outcomes and reasons per action, the typed message, the `client.py` fix, the final report | mock robot harness | Done |
| 3b | Honest navigation, time limits, a real cancel, busy (reliable stop) | unit tests, one sim run of an existing challenge | Done (sim: navigation, cancel and timeout through the action server; bring an apple; RIPS challenge passed) |
| 3c | Effect facts and the fact checker (gripper, world model); ADR 0004 | mock robot | Done |
| 3d | The held object from the robot when a task is set up; gripper full (#2, #4); hand-over on any arm | harness (#4's expected failure passes) | Done |
| 3e | The replan loop in conversation_engine, its budget, GPSR default `llm`; what happened as calls per plan step, the assessment (33i-33l) | scripted planner, the replan test set, one sim run with the LLM | Done (first sim run: "find an apple on the kitchen cabinet" failed there, replanned to the closet, found the shelf apple; checked in Gazebo); second sim run 2026-11-29, "bring me an apple from the cabinet": not found on the cabinet, replanned to the closet (assessment "food is usually kept" there), grasp failed, retried, "succeeded"; Gazebo: the apple never left the shelf, a false holding of the simulated grasp check, #16) |
| 3f | Memory across commands, anchors (#3); GPSR's reset (#19) and find's empty look (#20) first (34a-34t) | regression tests, scripted planner, test-set cases, simulation scenarios S1-S8 | Done (34u-34w; S2, S4, S8 not run in simulation, covered by unit tests) |
| 3g | Ask for help (35a-35j) | fake hmi, harness, test set, simulation H1-H7 | Done (H1 and H2 limited by #13) |
| close | #22 (GPSR with `skip:=false`), #23, #18 (the tests as one folder), the decision on #16 (with S2 and S4 of 34q) | simulation, unit tests | Done: #18, #22, #23 fixed; #16 option A applied and measured (KNOWN_ISSUES.md); S2, S4 not run (#13, #17) |
| robot | On HERO: #14 (grasp check calibration), #15 (the arms' records), a short session of 3a-3f | real robot | Later, when the robot is available; until then item 3 is done in simulation |

## 5e. L1: the model server (implemented)

Design session started 2026-12-02. Order: L1 (serving the local model) -> P4 (the VLM tools) -> S (action registry) ->
connect them (P4's tools offered to the planner through S). Strategy: one local multimodal model for planning and
VLM perception on the robot; Claude for development and testing and as a cloud option.

| # | Decision |
|---|---|
| 36a | One local model serves both jobs by default, loaded once on the GPU; the configuration names server and model per **job** (planner, VLM), so a separate or larger planner model is a configuration change. The two jobs are separate by function even when one model serves both. |
| 36b | Three layers: the **model server** (a process with a standard protocol: OpenAI-compatible chat completions with images and JSON schema); the **model client** (one adapter per protocol or service, used by the planner and the VLM tools alike); the task interfaces (`plan`, and P4's `describe` / `check`). L1 delivers the first two. |
| 36c | The model client is a new package in its own repository, as the workspace's shared libraries are (`ed_python`, `conversation_engine`): plain Python, robot-independent, installed by a tue-env target `ros-<name>`. All model backends move there, local and cloud (OpenAI-compatible, Anthropic, Claude Code); action_server's `llm` keeps the planner (prompt, schema, compile, replan text) and perception (P4) uses the same package. |
| 36d | L1 delivers: the model server on the development machine and on HERO (install, start and stop with the bringup, model download once with a checksum, health check), the shared client with the planner's backends moved onto it, configuration per robot, a measurement tool (latency and GPU memory with perception running, both jobs, together), docs and a skill. Not in L1: the VLM tools (P4), and making the local model the robot's planner (L2). |
| 36e | The planner on the local model is connected and measured for information in L1 (the replan test set run against it); the default planner stays Claude until L2. |
| 36f | Backend choice per job is configuration (a "cloud" or "local" profile). With the cloud chosen, a call the cloud cannot answer (network, service down) falls back to the local server, logged; with local chosen there is no fallback to the cloud. The NER fallback is not extended (NER stays until the local LLM and VLM are validated, then it is removed). |
| 36g | The model server is llama.cpp's `llama-server` (C++; OpenAI-compatible API with images, JSON-schema constrained output, parallel slots, exactly the GPU memory it is given); vLLM is the documented fallback (same protocol, the clients do not change). Not Ollama (one request at a time for Qwen3.5), not an in-process library (no Qwen3.5 / Gemma 4 support; batching, caching and constrained output would be rebuilt). Research 2026-12-02 with sources: vlm-or-llm.md section 6 (to be added with the build). |
| 36h | llama.cpp comes to the robot as a catkin vendor package that builds a pinned release with CUDA for the machine's GPU, with a tue-env target, as `onnxruntime_ros` and `tensorrt_ros` do (the official binaries need Ubuntu 24.04; no Docker dependency on the robot). A launch file in `robot_launch_files` starts the server with the robot's settings. |
| 36i | Models: GGUF Q4_K_M with the vision projector in F16, downloaded once with a pinned SHA256 into the package's build folder, as `yolo_onnx_ros` and `sam_onnx_ros` do; which models a machine downloads is selectable (a small one on the 4 GB development GPU, the candidates on HERO2's 16 GB). To measure on HERO2: Qwen3.5-4B, Qwen3.5-9B, Qwen3-VL-4B, Gemma 4 E4B; the numbers decide the default per job; the robot's bringup names the model per job. |
| 36j | The planner on a local model: JSON-schema constrained output (never native tool calls; Qwen3.5's tool parsing is unreliable in every engine), thinking off, the system prompt byte-identical between requests with the varying parts last. |
| 36k | The client speaks plain HTTP (`requests`, no SDK; recent `openai` releases do not support Python 3.8): OpenAI-compatible (local servers, OpenAI, Azure), Anthropic and Claude Code stay as backends; Claude remains an option for the robot when the network is good and it plans best. |
| 36l | Development here against a small stand-in model through the same server (this machine: 4 GB GPU); the real measurements on HERO2 (16 GB). Swapping to a bigger model is configuration only. |
| 36m | On the robot the model server starts with the bringup on HERO2 and keeps the model loaded; one server for both jobs, a health check before use; in simulation started on request, set next to the planner's local / cloud choice. |
| 36n | Falling back from cloud to local only when the cloud could not answer (no connection, timeout, HTTP 5xx, rate limit, the Claude Code CLI not starting), never for a bad plan (the existing correction) or an authentication error (a configuration mistake to report); every fallback logged with its reason. |
| 36o | Which models a machine downloads: a catalogue in the server package (every known model with its URL and SHA256) and a list of model names per machine (a CMake variable, default the small development model; HERO2's tue-env target sets the candidates). Only those are downloaded, once, into the package's `resources/` like YOLO and SAM; a file present with the right checksum is not downloaded again. At start the launch checks that the model the bringup asks for is there and otherwise says how to get it. |
| 36p | Schemas: the client accepts any JSON Schema in OpenAI's strict form (every property required, no additional properties, null for unused), which llama.cpp, vLLM, OpenAI, Azure and Anthropic accept. Each task owns its schema (the planner now; the VLM tools in P4; the registry in S), with a test that it meets those rules; no new format. |
| 36q | The profile per job (cloud or local) and each profile's settings are in the robot's bringup YAML; secrets stay in the untracked `llm.env`. The environment variable `LLM_PROFILE=cloud|local` overrides it for a test (read with `optenv` in the launch, like `SIM_TRUE_POSE`), for each job that has that profile; a job without it keeps its own and says so in the log (today only the planner has a cloud profile). Without the variable the YAML decides. Names: see 36r. |
| 36r | Two repositories, as the workspace keeps vendor packages apart from their users (`onnxruntime_ros` and `yolo_onnx_ros`): `llama_server_ros` (C++ vendor package: builds a pinned llama.cpp with CUDA, downloads the models, launches `llama-server`) and `llm_client` (plain Python: how the planner and the VLM tools reach a model, local or cloud). The planning stays in action_server's `llm`; `llm_client` knows nothing about planning. Both created under tue-robotics with the layout of `ed_python` / `conversation_engine`, a tue-env target each, a `feature/llm` branch in `checkout_llm_branches.sh`; the user's name as author and maintainer. |
| 36s | `llm_client`'s shape: `for_job("planner")` / `for_job("vlm")` returns an object with `complete(messages, schema, images=None, timeout)` -> the answer's text and latency, or one error type with the reason; the fallback (36n) inside. Configuration in the robot's bringup (`parameters/llm_client.yaml`: profiles, jobs, a `logging:` flag off by default for latency, model and tokens per request, as `world_model_plugin_rgbd.yaml` has) plus the secrets file. No ROS imports, standard `logging`. The planner's backends (OpenAI-compatible, Anthropic, Claude Code) move into it with their tests; action_server's `llm` uses `for_job("planner")`. |
| 36t | Tests: unit tests in CI with a fake HTTP server (requests, images, schema, errors, the cloud -> local fallback); by hand on this machine `llama_server_ros` with the small model and `llm_client` against it (a planner request, an image question); the replan test set once with the local small model (for information); the measurement tool on HERO2 later. |
| 36u | Afterwards two skills: a new ROS1 package in the tue-robotics style (layout, CI, lint, docs submodule, tue-env target, the feature branch and checkout script), and running the model server (build, download, profiles, measure). |

**L1a as built (2026-12-02).** `llm_client` holds every backend; action_server's `llm` keeps the planner only. Choices
made while building, within the decisions above:

- The configuration is `<robot>_bringup/parameters/llm/llm_client.yaml` (next to `task_planner.md`), found through
  `$ROBOT_BRINGUP_PATH` as the instructions are (`$LLM_CLIENT_CONFIG` names another file), so `llm_client` reads it
  without ROS. It has `backends` (named: provider, model, address, timeout, ...) and `jobs` (per job the profile in use
  and the backend of each profile it has); one backend can serve both jobs (36a). `logging:` as in 36s.
- `LLM_PROFILE` is read from the process environment (36q said `optenv` in a launch): the same for nodes and for the
  scripts (`llm_smoke_eval.py`, `llm_replan_eval.py`), as `ROBOT_BRINGUP_PATH` is.
- One interface for every way to a model, `Backend.generate(system_prompt, messages, schema, schema_name, images,
  timeout)` -> `Completion` (36s called it `complete(messages, schema, images, timeout)`): `generate` says what the model
  does for any model, and the system prompt comes first as in every backend. `OpenAIBackend`, `AnthropicBackend` (the
  Messages API with a key: the Claude API, Foundry), `ClaudeCodeBackend` (the CLI with a developer's login) and `Job`
  (the backend of a job, with the fallback) implement it, so the planner takes a job or a backend alike.
- A new provider `model_server` for llama-server / vLLM: it needs a `base_url` and is never sent a key, so a key in
  `llm.env` cannot reach a server on the robot's network.
- The YAML names everything but secrets; `llm.env` (now in `llm_client/.env/`, untracked) only gives keys and the
  addresses of one's own Azure / Foundry resource; a key in the YAML is refused. `action_server/.env/llm.env` is no
  longer read; `LLMPlanner.from_config()` replaces `from_settings()`; the shim modules in action_server are gone.
- The fallback (36n) is decided per request from the error: `BackendError.unavailable` (no connection, timeout, HTTP
  5xx, 408, 429, 529, the Claude Code CLI missing or too slow). Every request tries the cloud first; with the network
  down each request waits for the cloud's error first (fast for no connection, the timeout for a hanging service). A
  pause of the cloud after a failure is left until it is measured on the robot.
- `llm_client` logs with standard `logging`; the planner forwards the `llm_client` logger to rospy, so a fallback
  (always) and every request (with `logging: true`) reach the screen and `/rosout`.
- Images: encoded JPEG or PNG bytes, put before the text of the last user turn (OpenAI-compatible: `image_url` data URL;
  Anthropic: base64 image block). `claude_code` takes no images (an error, not a fallback).

**L1b as built (2026-12-02).** `llama_server_ros` (MIT, like the user's `tensorrt_ros`; version = the llama.cpp release):

- llama.cpp `v1.1.0`, its latest stable release (the `bNNNN` builds, several a day, are prereleases), its source
  archive checked by SHA256,
  built by ExternalProject as one static `llama-server`: CUDA for the building machine's GPU (`native`, a cache
  variable), no web page, no download support, and `GGML_OPENMP=OFF` (a static link loses libgomp; ggml's own thread
  pool instead, which matters little with every layer on the GPU). Without `nvcc` on the `PATH` it builds for the CPU
  and warns.
- Models (36i, 36o): `cmake/models.cmake` pins each model by Hugging Face revision and SHA256, Q4_K_M with an F16
  projector: unsloth's conversions of Qwen3.5 0.8B / 4B / 9B and Gemma 4 E4B, Qwen's own Qwen3-VL 4B (ggml-org's
  have Q4_0 / BF16 only and no 9B). Downloaded with `file(DOWNLOAD ... EXPECTED_HASH)`, which skips a file that is
  there with the right SHA256, into `build/llama_server_ros/resources/<name>/model.gguf` and `mmproj.gguf`.
- The model list per machine is the environment variable `LLAMA_SERVER_ROS_MODELS` (or `-D` of the same name),
  exported by the machine's tue-env target: `hero2/setup` lists the four candidates; default the 0.8B one.
  `ros-llama_server_ros` itself does not install CUDA (the old `cuda` target would purge CUDA 12); the machine's
  target does, as `hero2` does.
- The robot's settings are `<robot>_bringup/parameters/llm/llm_model_server.yaml` (model, alias `local`, host, port,
  context, parallel, GPU layers, reasoning off); `start_llama_server` turns them into the command line, checks the
  model is downloaded (else says which are and how to get it) and becomes `llama-server`; `LLAMA_SERVER_ROS_MODEL`
  picks another downloaded model (the 0.8B one on a development machine). `check_model_server` is the health check
  (`/health`, `/v1/models`, `/props`), with a wait while the model loads.
- Context 32768 tokens for 2 parallel requests (16384 each), not 8192: the planner's request alone is about 4200
  tokens with Qwen's tokenizer (measured), more with history and memory.
- `robot_launch_files/launch/llm/llm_model_server.launch`; `hero_bringup.launch` includes it on `hero2` when
  `ROBOT_REAL` (argument `llm_model_server`); in simulation it is started by hand. Host `127.0.0.1`: HERO2 is the laptop with the GPU, where
  the challenges (with the planner) and perception run; HERO1 is the robot's own computer (user, 2026-12-02). If a
  client ever runs elsewhere: host `0.0.0.0` and that client's `base_url` `http://hero2.local:9931/v1`.
- Port 9931 (llama-server's own default): 8080, chosen first, is taken by ED's web server and the mobile UI
  (found by the end-of-L1 regression run, 2026-12-02).
- CI as `yolo_onnx_ros`: the images `noetic` (CPU build) and `noetic-cu12.8.2-devel`. Decided by the user
  (2026-12-02): with `nvcc` but no GPU answering (that image on GitHub's runners, or a robot with a broken driver) the
  build compiles CUDA for our GPUs, 8.6 (RTX 3050 Laptop) and 8.9 (HERO2's RTX 4090 Laptop), not the CPU, so CI
  compiles the CUDA code. CI downloads no model (`CI=true`). Both CI images are run locally before a push (skill
  `tue-ci-local`).
- CUDA is found as `yolo_onnx_ros` and `sam_onnx_ros` find it (`find_package(CUDAToolkit QUIET)`, option
  `llama_server_ros_CUDA_ENABLED`, a status message without it), which also finds a toolkit in `/usr/local/cuda`
  that is not on the `PATH`; llama.cpp compiles its own kernels, so the package also chooses the GPU architectures.

**L1 complete (2026-12-02).** Built in four increments (L1a client, L1b server, L1c connected, L1d measured), then the
end-of-L1 review: three independent reviews of the whole diff found real bugs (Claude Code failures that did not fall
back, a key that could reach the log, the measurement tool asking the wrong job, a CPU build that stayed CPU, an
interrupted download kept), all fixed with tests; the regression run found the port clash with ED (now 9931). Tests:
llm_client 76, llama_server_ros 15, action_server 175, conversation_engine 37; the replan set with Claude 42 of 42 as
before; GPSR in simulation planned through the node and succeeded. CI run locally as GitHub does (skill `tue-ci-local`):
llama_server_ros (CPU and CUDA images), llm_client (with lint), action_server and robot_launch_files pass;
conversation_engine fails on `ner_model` (KNOWN_ISSUES #26, before L1; fixed when bert_ner's package is merged);
hero_bringup needs GitHub's deploy key (not run locally). Left for the robot: install on HERO2 (`tue-get install
hero2`, CUDA 12.8), measure the four candidates with perception running, and choose the default model per job (L2).

**L1c as connected (2026-12-02),** on this machine with the 0.8B stand-in (information only; the default planner stays
Claude until L2):

- The planner with `LLM_PROFILE=local`: every answer parsed and followed the schema; the replan test set gave 12 of 21
  answers sensible, about 2 s a case (41 s for the set). Claude (Sonnet, effort low) gave 42 of 42 over two runs
  of the same 21 cases (35j); the 0.8B model is too small to plan, as expected. The real candidates are measured on HERO2 (L1d).
- The server reuses the cache of the identical instructions: the second planner request evaluated 20 new tokens, not
  3886 (0.10 s instead of 0.63 s). Generation is the cost (about 7 ms a token here, 300 to 470 tokens a plan): shorter
  plans will matter more than a shorter prompt.
- The VLM on a simulated camera frame (sim-validation `vlm_camera_check.py`: HERO's head camera, truth from Gazebo's
  models projected into the camera): the chain works (ROS image -> JPEG -> `vlm` job -> answer, 0.66 s, 361 tokens),
  but the 0.8B model saw only "chair, table" in a frame with a TV, the dinner table with apples and cokes, a shelf and
  bins. Quality is judged in P4 with a candidate model; the truth then has to drop what is hidden (the helper does not
  handle occlusion yet: objects behind a shelf's side panel were listed as in view).

**L1d (2026-12-02).** `action_server/scripts/llm_measure.py` measures each job on its real work (alone, together, GPU
memory per process); `llm_client` reports cached tokens and the server's timings, and caps an answer with `max_tokens`
per backend (HERO's local server 1024; a model that repeats itself fails in seconds with a clear error instead of at the
timeout; the cloud keeps the service's default, since Claude's reasoning counts against it). The engine research and
the first measurements are in `vlm-or-llm.md` 6.1 and 6.2. Decided by the user: the LLM tools (smoke test, replan test
set, measurement) stay together in action_server's `scripts/`, although the measurement also covers the VLM job; a
tool moves only when where it lives would limit what it can do, not for naming or layering alone.

## 5f. P4: the VLM tools describe and check (P4a built)

Design session 2026-12-03 (grill-with-docs, with the user's photos in `~/data/vlm_eval`: a person sitting and
standing, a table with a Coke, Doritos, a bottle, a plush toy and pliers, a cabinet open and closed, two close-ups).
P4's tools are a perception service used by skills and fact checks; they are offered to the planner only after S
(33l). Terms: GLOSSARY.md **Describe**, **Check**.

| # | Decision |
|---|---|
| 37a | P4 is built around the tools: `describe` and `check` first as a library, which the real-image evaluation runs, so the paper reports the tool the robot uses. Increments: **P4a** the library, the evaluation, the comparison with the existing networks and the paper's figure (by 2026-12-05); **P4b** the robot part (crops from perception, attribute sources, garment in `find`); **P4c** the `open` fact; **P4d** the simulation test. |
| 37b | `describe(picture, attributes)`: the caller passes the attributes it wants as a dict `{attribute: [values]}`; every requested attribute is answered with a value of its list, `other` with a few words saying what it is (a value the list lacks), or `unknown` (the picture does not show it). Gesture may also be `none` (seen, no gesture), only in describe's answer: the planner's lists do not get it, so a plan can never ask for "a person without a gesture". |
| 37c | `check(picture, question)`: one **closed question** (yes or no), as a command asks it, answered yes, no or unknown with what the model saw. A fact maps to a question: `(open cabinet)` -> "is the cabinet open?". (P4f, the user's comment 8: it took a statement at first; a closed question is what the design and the paper say. A Question in the glossary is what HERO asks a person; the VLM's is always called a closed question.) |
| 37d | One source of truth per vocabulary, never in the VLM code: people `PERSON_ATTRIBUTES` (robot_smach_states), objects the environment's object list (robocup_knowledge; `name` and `category` always asked, `colour` when the caller wants it, since commands describe things by colour). One colour list `COLOURS` in `entity_descriptions.py`, used by clothing colour and object colour, extended with green, brown, purple and pink. Adding an attribute or value is a change at its source only. Doritos (snack) and the alias `cola` for coke are added to impuls (the lab's default list; every competition has its own). |
| 37e | Meanings: left and right are the person's own; one gesture value, the most specific (waving before a raised arm); garment is the outermost upper-body garment and clothing colour its main colour; no age or gender. |
| 37f | Where: a module `robot_skills/vlm`, one file per tool (`describe_tool.py`, `check_tool.py`) next to the shared answers, views, projection and configuration; no ROS calls. Its prompts and picture settings are the robot's configuration, in the bringup (`hero_bringup/parameters/llm/vlm_describe.md`, `vlm_check.md`, `vlm_views.md`, `vlm.yaml`), read by `load_vlm_config`, which checks every template at load (P4f: they were Python constants). A robot part `robot.vlm` takes the picture (where it comes from is the part's job) and calls the module through `llm_client.for_job("vlm")`. robot_skills gets the dependency on llm_client. The planner stays in action_server (it knows actions, schema and outcomes); the VLM tools are a robot capability any skill can use. `forward_llm_client_logs` moves to robot_skills, used by both, and the request log line gets tokens per second. |
| 37g | The part never raises into a skill: every failure is an `unknown` answer with `failure` saying why. A model that cannot be reached makes the part not operational until it answers again; a malformed answer is logged; a wrong call (an attribute list that is not words, a missing configuration file) is logged as an error, still without raising (P4f). Mockbot gets a `vlm` mock (unknown unless a test sets answers) and the `get_image` / `detect_person_3d` mocks it lacks. |
| 37h | Any VLM is a configuration change (the model in `llm_model_server.yaml` or `LLAMA_SERVER_ROS_MODEL`, the job's profile in `llm_client.yaml`); the same prompts for every model. Claude through the `claude_code` backend, which learns to send images (the CLI's streaming JSON input); an API key stays optional. At a competition local is the default for perception (no network needed, about 0.5 s); Claude is a switch when the network is good and its answers are clearly better (latency, the seat's usage limits and the plan's terms to weigh). |
| 37i | Pictures on the robot (P4f, replaces the first version): a person or an object by ED's picture of its last measurement (`get_entity_info`: the image, where the entity is in it, and when it was taken), used while it is recent (`vlm.yaml` `picture.max_age`) and cut with the evaluated views (37j); otherwise, and for furniture, the current rectified camera image with its own camera info and the entity's shape projected into it (`image_geometry.PinholeCameraModel`, tf). A question about an entity the part cannot show (out of view, behind the camera, no shape, no transform) is `unknown`: the first version asked about the whole frame instead, which could turn a guess into a failed step (review D1). A subject smaller than `min_subject_side` pixels is `unknown` without asking. Later option (P4f area 3): ED's own renderer (ed_sensor_integration kinect/renderer.cpp, geolib's DepthCamera, used for the segmentation) could give an entity's exact region with occlusion through a new ED service; the corner projection stays until a case needs that. A camera info that projects nowhere (uncalibrated, all zeros: the projection is not a number) shows no subject, so the question is unknown (the final check of P4 found the whole image used). |
| 37j | The view is a parameter of every call: `crop` (the box with a small margin), `context` (the box about twice as large) or `marked` (the whole frame with the subject's box drawn); scene questions use the whole frame without a subject (they can name what the detector missed, without a location). The evaluation measures every view; each use gets its default from the numbers. Research: crops help small subjects, causally ([MLLMs know where to look, ICLR 2025](https://arxiv.org/abs/2502.17422); [Vision-OPD](https://www.alphaxiv.org/abs/2605.18740)); crops lose the context relative attributes need ([Visual Funnel, CVPR 2026](https://arxiv.org/abs/2512.10362); [2505.13233](https://arxiv.org/abs/2505.13233)); a robot needs the answer bound to one entity, which industry does with points and boxes on the whole frame ([Gemini Robotics-ER](https://ai.google.dev/gemini-api/docs/robotics-spatial)). |
| 37k | `describe` answers every person attribute (gesture, pose, colour, garment), general-purpose even where it is not used yet. Who answers an attribute when HERO matches a person is a **source** per attribute: `people_recognition` or `vlm`, set per robot in its `skills.yaml`, first values from the evaluation. Each source is a class behind one abstract interface, registered by name; at start every configured attribute is checked (an unknown name, or a source that cannot judge its attribute, stops the server). (P4f, the user's Q1: `both`, two sources that must agree, was dropped as needless complexity.) First user: garment (unchecked before) in `find`. The sources are for people only: plans cannot describe an object by an attribute yet (no colour in the plan schema); when they can, the VLM source takes the object list's vocabulary (the class already does; the registry then gets a vocabulary per kind). Kept so on 2026-12-10 (the user; review B8.7). |
| 37l | The `open` fact gets its check in the fact checker (P4c): the robot looks at the entity, then asks robot.vlm "is the <name> open?", the name from `spoken_name` (the one naming function); an entity the world model lacks or cannot name, or one the part cannot show, is `unknown` (P4f). The look and the question share the `effect-check` time limit. Tested with the mock; the simulation test has a judged case, the impuls fridge (a closed box: false; right with Claude and with Qwen3.5-4B in P4f area 11), the closet's open shelves not judged. An action declares it only once S lets ask-for-help or an open action carry it. The receptionist's guest description comes later, as challenge work. Why a fact (the user's review U25): a fact is a post-condition checked after a step (did "please open the dishwasher" work?), judged by check; answering "is the door open?" would be an action that calls robot.vlm.check itself; the fact is one user of check. Whether the look arrived is not needed: the picture is taken after the look, with the transform at its own stamp, so a look that did not arrive shows the entity where it is, or it is out of view and unknown (a test pins it). The look aims above the entity's origin, not the middle of its hull (kept on purpose: moving it would change UpdateEntityPose and the segmentation looks, and ED's furniture origins are their middle). |
| 37m | The evaluation: photos stay out of git (the person's consent is for the paper); `expected_vlm_answers.yaml` next to them, only for scoring these photos (subjects' boxes, accepted values, closed questions with expected answers, yes and no balanced). Photos scaled to the robot's resolution (long side 640) before anything else, one full-size run as reference; pictures cut with the robot's own functions, prompts and settings (the bringup's, 37f), so what is evaluated is what the robot runs; two reports: robot-realistic (boxes from the robot's YOLO and pose network: what HERO would see and miss today) and the VLM alone (boxes from the expected answers). Scores: per attribute accuracy, balanced accuracy for check, `unknown` reported apart as declined; latency and tokens per request with `llm_measure.py`'s functions, for us only. Models: Qwen3.5 4B and 9B, Qwen3-VL 4B, Gemma 4 E4B, the 0.8B stand-in, Claude as reference; accuracy from this machine, latency from HERO2. A kept manual tool in action_server's `scripts/`, `vlm_photo_eval.py` (needs a model and the photos, not CI: the manual model tools end in `_eval.py`, P4f). |
| 37n | The comparison with the existing networks on the photos (colour extractor on the robot's shirt region, yolo26m through the detector label map, people_recognition's 3D tag rules applied to 2D keypoints as an approximation, no garment baseline): a benchmark in action_server's `scripts/` with the networks imported inside the script only (action_server does not depend on torch). The lasting comparison runs on the robot and in simulation: people_recognition and the VLM asked about the same frame. |
| 37o | Tests: CI tests of the module with a fake model, complete over every attribute, answer kind, view and failure path; the full suites of every package touched (regression); the simulation (P4d) on objects, furniture and the `human` model, scored against Gazebo's truth counting only what is visible. Every increment ends with an explicit check of the architecture (dependencies, one interface per swappable part, removable later, scalable to new attributes, models and robots) and of names and docstrings. |
| 37p | The paper (TDP 2027): the drawn "VLM" box becomes a strip of three real crops (person, an unknown object from the table, the cabinet) with the model's short answers and one line of accuracy per model; no latencies in the paper. |

### P4b decisions (2026-12-03, while building)

| # | Decision |
|---|---|
| 37q | **ED keeps each person's image** (replaces 37i's person crop). FindPeople gives the frame to ED (`ed.detect_people`), which kept only the 3D person, so no box reached the robot. The ED people plugin now adds a measurement to every person it inserts: the camera image, with a mask over the box of the person's pose keypoints, only those people_recognition trusts (its own probability threshold; P4f). `get_entity_info` then returns the person's picture and where the person is in it, exactly as for an object. The plugin replaces the unknown people at every detection (P4f: they piled up). In simulation the dummy people node gives each person the box around them, projected from the person model's pose (P4d, P4f). ED keeps the whole camera image (about 2 MB, shared by the people of one detection), not a crop: the context and marked views need what is around the person (kept so on 2026-12-10, the user; review C1). The robot's person crop is the evaluated one: ED's margin turns the keypoints' box into the person's box (IoU 0.90-0.95 with the expected boxes, vlm-evaluation.md), so the crop margin is added once, as in the photo evaluation. |
| 37r | **First version: ask about everyone.** FindPeople describes every person it sees with every attribute whose source is the VLM, before filtering. It does not use the networks' answers as a pre-filter: they are the weak part (vlm-evaluation.md), and the VLM should not depend on them. This is slow with a local model (about 5-10 s per person on Qwen3.5-4B, development laptop), so it is a known limitation to improve (KNOWN_ISSUES.md). The person *detector* and its keypoints are still the VLM's input: they decide who is seen and where the crop is. |
| 37s | **HERO starts with every person attribute from the VLM.** In skills.yaml: gesture, pose, clothing_color and garment all `vlm`. It is configuration only, so the sim test (P4d) and the robot session measure the VLM itself; an attribute goes back to `people_recognition` by changing one line (garment cannot: the pipeline does not see it). |
| 37t | **Not found vs could not look** (the user, 2026-12-11). Two failures were one `not_found`. (1) HERO looked and did not see it: it cannot tell "not there" from "the detector missed it"; what to do next depends on the command, so it is a planner rule: when the command names the place, look there once more, then tell the person and ask; when it does not, other places as before. (2) HERO could not look or could not judge what it saw: a new reason `perception_failed`, set only from a perception module that reports its own failure (no camera image, the people detector or the object segmentation failing, a VLM request that failed); never inferred, and an honest "cannot tell" of a working model is not one. The planner tries once more, then tells the person; it does not search elsewhere. Objects and people alike. Replaces the earlier choice of `not_possible` (2026-12-10), which means "a person said they cannot help: stop". As built (the user's review, 2026-12-11): ED's Update service tells the kind of its error with a code (`error_code`: `INVALID_REQUEST`, `PERCEPTION_FAILED`) next to its one text `error_msg`, the standard ROS way (as MoveIt's error codes); a module that fails for one person only (the people pipeline's colour extractor) marks what it did not measure (`Person3D.failed_properties`, kept in ED and ed_python's PersonProperties), so that the attribute is unchecked, not "does not fit": HERO asks that person (37v) and the step can end `perception_failed`. |
| 37u | **What came of each place** (the user, 2026-12-11). A find in a room looks at every piece of furniture there and stops at the first hit, so one step can have "no coke on the cabinet" and "could not look at the dinner table". The step keeps one reason, the one the planner acts on (`perception_failed` when any place could not be looked at: the thing may be there), and its outcome also lists each place searched with its own reason, which the planner sees on a replan, so it can retry only the place that failed. One step per place in the plan was rejected: a plan runs all its steps, also after the first hit. |
| 37v | **Ask before taking someone who might fit** (the user, 2026-12-11). The robot never takes a person on a guess. Someone who fits for sure is taken, as before. When nobody does, the find action asks the people who might fit, nearest first, "I am looking for the person wearing a jacket. Is that you?" (AskYesNo), also when nothing of them could be seen, at most 2 (in the bringup); yes is found, no or no answer the next one. People seen not to fit are never asked. Then `not_found`, saying what could not be seen. The person asked is the one in front of HERO, not the operator, who is usually elsewhere in GPSR. Only the find action asks; FindPeople reports who fits and who might. Replaces Q2's "take the nearest who might fit". |
| 37w | **Judging people fast** (the user, 2026-12-11; research in people-search-research.md parts 1-2). The VLM time is almost all generation, so the gain is in shorter answers and parallel requests, not in batching people into one image (open small models lose accuracy with numbered marks or several images per request) nor in cheap filters (CLIP and attribute classifiers do not fit our labels). FindPeople asks yes/no checks instead of describe (measured 2.2x faster and more accurate, 0.95 vs 0.83), one check per attribute so that what could not be seen stays per attribute, all of a look's checks in parallel: the model server gets `parallel: 4` and `context: 65536` (each slot keeps 16384 tokens for the planner; estimated +1.1 GB on the GPU, the robot's total measured on HERO2 in area 11). The instructions come first in each prompt so the server's prompt cache reuses them. Build first, measure in area 11 (the user: Q1). As built (10b): VlmSource asks robot.vlm.check one question per attribute, about ED's picture of the person (`recent_picture`), in threads; the people of a look are judged in threads too (judge_people). The questions are a prompt file, hero_bringup `vlm_person_questions.md` (one per attribute, `{{value}}` = entity_descriptions.spoken_value, which described_person uses too), read by robot.vlm.person_questions. Mockbot's vlm answers these questions from its `descriptions`. The photo evaluation with these questions ran in area 11 (vlm-evaluation.md); HERO2's GPU total is a robot test (4.5). |
| 37x | **Remembering the people of one search** (the user, 2026-12-11; research part 3). FindPeople keeps a memory of the people seen during one search: map position, time last seen, face label if any, and their judgement; no image (the leak fix, a572b01, stays). A new detection is matched to it by position (a gate of about 0.5-0.8 m that grows with the time since last seen; one-to-one assignment with scipy's `linear_sum_assignment`; a matching face label confirms, a different one vetoes): a matched person is not judged again, only new people are. At the end the choice is over the whole sweep: confirmed people first, then the nearest (Q2 as agreed). One helper in robot_smach_states, tested without a robot. One detection per look instead of two (the second removed the first's people). Future: a people tracker in ED (position and appearance re-identification, shared by every challenge) is the more complete place, with the ROS 2 migration; flagged, not now. Related: #32, faces kept in ED on the real robot, checked in area 11. As built (10b): robot_smach_states human_interaction/people_memory.py (PeopleMemory, gate 0.6 m + 0.1 m/s, to tune in simulation); FindPeople judges only new people and, when nobody is confirmed, looks again at the nearest who might fit over the whole sweep, then the next; robot_smach_states exec_depends on python3-scipy. |
| 37y | **The search's time budget** (the user, 2026-12-11; B4.3). A step now knows its deadline: the action server gives every action the absolute deadline of its step (one generic field), and the find passes it down. FindPeople checks it before each detection and each VLM request, judges new people nearest first, bounds each VLM request's timeout by the time left, and when time runs out writes its report from the memory and ends honestly (not found, or perception failed) before the server stops it; a stopped search writes its report too. Asking (37v) has a reserve: FindPeople's deadline is the step's minus `people_to_ask_at_most` x `seconds_to_ask_a_person` (the robot's skills.yaml, HERO 20 s, to measure), and the asking loop does not start a person it has no time for, then tells that it ran out of time (the user: Q6 a). As built (10b, after the user's review): one `Deadline` (robot_skills util/deadline.py: robot_time, in_seconds, left, passed, timeout, earlier, or_sooner), the one clock and the one place time left is computed. The server makes each step's Deadline and passes it (TaskManager, Action.start); the find passes `self._deadline.earlier(time to ask)` to the person search (FindPersonInRoom / FindFirstPerson / FindPeople `deadline_designator`); FindPeople ends at `Deadline.in_seconds(search_timeout).or_sooner(it)`, each model request gets `timeout(at_least=1)`; the effect check (facts.check_by_vlm) uses it too instead of its own monotonic clock; a stopped search reports. Asking a person was measured in simulation at 45-95 s with the drive (12-17 s without it: the sentence about 6.7 s, the answer 5 s or AskYesNo's 10 s; the drive of 3.3-3.6 m took 30-79 s, the local planner discarding every trajectory between the impuls couches several times), so HERO keeps driving to each person it asks (clear who is asked, the microphone near) with seconds_to_ask_a_person 45 and the find step's limit raised from 120 to 180 s, then to 300 s in area 11 (37z) (the user, 2026-12-11: correct behaviour first, optimise later; the real robot's times in area 11). A check's yes / no / unknown as a truth value is robot_skills `vlm.truth`, used by VlmSource, the effect check and the photo evaluation. |
| 37z | **Out of time, nowhere to look** (the user, 2026-12-11, after the area 11 review). A time limit catches a malfunction; it is never there to make the robot hurry: in normal operation no step reaches its limit, and a step that needs more time gets a longer limit (in a household it is fine to take some time). So a find that runs out of time is a malfunction and says so: reason `timeout`, "I ran out of time before I looked at the cabinet", and `searched` lists the places it did look at, so the planner tries only the rest. A room with no place the robot knows to search (no furniture with an inspect area): `not_found`, "I know no place in the kitchen to look for a coke", `searched` empty. HERO's own VLM files get no test in hero_bringup, which has no tests (Q3: add tests only where they exist). As built (area 11): PeopleSearchReport.out_of_time; the find's `timeout` with `searched` and what was not looked at; the find passes no search_timeout of its own; the server keeps `searched` of a step it stops. The find step's limit is 300 s (a room of 3 places took 159 s in simulation, plus 2 x 45 s to ask; the user: 2026-12-12). |
| 37za | **Fixes from the area 11 simulation** (the user, 2026-12-12, "yes to 1-4"; general fixes at the source, not patches). (1) #31: `get_rgb_depth_caminfo` gives a frame taken after the call or nothing; every caller checked (KNOWN_ISSUES #31). (2) FindPersonInRoom: a drive that fails is `unreachable`, not `not_found` (it did not look); the find tells "I could not get to the kitchen" with reason unreachable, and serving drinks keeps its old sentence. (3) Looking at a high area: `look_at_segmentation_area` first asks the robot's own inspect pose (`robot.move_to_inspect_pose`, the seam RiseForInspect, Inspect and storing groceries' shelves already use: HERO raises its arm lift and turns sideways above 0.9 m, AMIGO raises its spindle, other robots only look), at the same point it then looks at (`segmentation_area_point`, shared with RiseForInspect). AMIGO's spindle code moved from the by-name branch into `Amigo.move_to_inspect_pose`. So the fact check (P4c) and UpdateEntityPose see a high shelf as Inspect does. (4) The find's limit: 300 s (37z). Found while testing, fixed at the source: HERO's inspect pose lowers an arm still raised for a high area when it looks low (the raised arm filled the camera image), and no longer changes the arm's own `arm_out_of_way` pose; a check's subject is in view when `min_visible_part` of its box is in the image or it fills that part of the image (furniture larger than the view); spoken objects get "a" or "an" (`with_article`). |
| 37zb | **How long ED's picture counts, per kind** (the user, 2026-12-13). `vlm.yaml` `picture.max_age` has one age for a person and one for an object (`robot_skills.vlm.SUBJECT_KINDS`; furniture is an object): people move, objects seldom. HERO: person 5 s (one look), object 300 s (a picture from the same step: a look segments all objects of a place at once and describes them one by one, the third after 6 s with Claude, later with the local model, so 5 s sent describe to the camera image). `.inf` always uses ED's last picture: for a competition where nobody moves the objects, so the robot takes no new pictures. A missing kind, another kind or a negative age is refused when the file loads. |
| 37zc | **Going to a person who was found** (the local-VLM simulation, 2026-12-13). A person in ED has a position and no shape, so no area such as 'near': navigate-to drives to within the robot's approach distance of an entity from the step before, a person or an object, by its shape or, without one, its position (`NavigateToObserve`, 37ze; before, "find the person in a t-shirt, then go to them" was unreachable). The find keeps an unnamed person without an id (it wrote "someone", which made it say "I found someone in the kitchen" and skip "They told me they are ..."); the search still gets the label "someone". A described person found by the robot's checks alone is told as described ("I found the person wearing a t-shirt in the kitchen"), one who said yes as "a person" with what they told. Told by what was checked only (the final check of P4, 2026-12-13): the person found is described by the attributes the robot checked of them, never by one no source could judge or the search could not tell of them ("I found the person who is waving"; "a person" when nothing was checked), and the result adds "I could not check their garment". The hand-over tells what it brought, from where, to whom, as said: "I brought an apple from the dinner table to the person" ("to you" for the operator, a name, or the place; before: "a apple from dinner_table to None"); a described person is "the person", because the hand-over checks nothing of them and the find already told what it checked (37ze); places by `spoken_place` (robot_smach_states entity_descriptions, shared by find and hand-over). |
| 37zd | **A request cut by the search's deadline is out of time, not a perception failure** (the user, 2026-12-13, after the final check of P4). llm_client's `BackendError.timed_out` marks a request that ran out of the time it was given (HTTP read timeout, Claude Code's subprocess timeout). robot.vlm: a timed-out request whose timeout the caller gave is `out_of_time` on its result (`CheckResult`, `DescribeResult`) and leaves the part operational; without a caller's timeout a timed-out request is a model that does not answer (not operational, as before). VlmSource leaves an out-of-time attribute unchecked without raising PerceptionFailed, so the person might fit and the find asks them when time is left (37v, 37y), or ends with `timeout` (37z); a refused connection or a server error stays `perception_failed`. |
| 37ze | **The design review of P4** (the user, 2026-12-13: "general solutions, not hacks"; two independent reviewers, every finding checked against the code). **Out of time** (37zd made general): only a read timeout is `timed_out` (a connect timeout is a server that cannot be reached, `llm_client.backend.timed_out`); a request counts as cut by its caller only when the caller's timeout was shorter than the job's own (`Job.timeout`, the backend's setting), so a model that hangs under a deadline is still reported and makes robot.vlm not operational; the cloud-to-local fallback gets only what is left of the caller's time; VlmSource raises `OutOfTime` (verdicts kept), `Judgement.out_of_time` carries it, and the person search reports `out_of_time` also when its deadline cut the questions of a look. **Driving to an entity from the step before** is `NavigateToObserve` for every one, person or object, within the robot's `approach_distance` (skills.yaml, `robot.base.approach_distance`; also the find's drive to whom it asks): decided by the entity's shape, not by the type's name. **The posing** is done by the look (`look_at_segmentation_area`): `Inspect`, cleanup's and storing groceries' inspections lost their RISE state, `RiseForInspect` is gone (HERO turned twice). **The places of a find**: written after each place, so a stopped find reports them (the server forwards them); a place with areas left (a shelf, the room of a person search cut short) is not searched, so it is said as not looked at ("everywhere at the cabinet") and never reported `not_found`. **The search by name** (FindPerson) waits its own time for the person and also ends at the step's deadline, `out_of_time` when the deadline ended it, with the same search report. **Smaller**: `vlm.yaml` `subjects` checked per kind at load; describe's "too small" reason in `DescribeResult.too_small_to_see`; HERO reads its arm lift through its torso part (its limit from skills.yaml, 0.67 m) and no longer changes `prepare_grasp` in place; one nearest-first sort in FindPeople; `BoxVolume.center_point` reused; the shipped memory gate tested. Left for later: KNOWN_ISSUES #37. |
| 37zf | **The language model is the default parser** (the user, 2026-12-17, in the final review of P4: GPSR started with NER when gpsr.py ran without HERO's launch file, 2026-12-15). Replaces 33f. One default for the code, conversation_engine `DEFAULT_PARSER = PARSER_LLM`, used by the `ConversationEngine` classes, the `engine` node and gpsr.py (`~parser`); `llm_fallback_to_ner` stays true by default, so a robot without the language model's settings logs why and uses NER. A robot's bringup can still choose (`conversation_engine.yaml`; HERO: `llm`). |

### P4f as built (2026-12-06)

P4f fixed the user's 28 review comments and the findings of a full review by four independent reviewers, area by
area, each reviewed by the user. The decisions above (37c, 37f, 37g, 37i, 37k, 37l, 37m, 37q, 37s) say the design as
it is now; the sections below are what was built first.

- **Configuration in the bringup** (rule of the user): the VLM's prompts are .md files and its picture settings
  YAML in `hero_bringup/parameters/llm/` (`vlm_describe.md`, `vlm_check.md`, `vlm_views.md`, `vlm.yaml`). llm_client
  has the shared loading (`config.llm_config_file`, `prompt_loader`: `load_prompt`, `prompt_parts`, `render_prompt`);
  `robot_skills.vlm.load_vlm_config` checks every template when the robot loads it. The evaluation tools read the same
  files.
- **The library** (`robot_skills.vlm`): one module per tool (`describe_tool`, `check_tool`, with `DescribeResult`,
  `CheckResult` and `*_answer_schema`); check takes a closed question; a subject's place is a
  `sensor_msgs/RegionOfInterest`; the views are a table of cuts, padded past the image edge so the subject stays in
  the middle; a subject below `min_subject_side` is unknown without asking; projection is ROS's
  `image_geometry.PinholeCameraModel` (our own pinhole code removed); describe refuses value lists that are not words.
- **The part** (`robot.vlm`): describe cuts ED's recent picture of the entity (GetEntityInfo now also answers where
  the entity is in it and when it was taken, `WHOLE_IMAGE` asks for the whole picture), else the current rectified
  image with the projected shape (`perception.get_rgb_image_and_info`, a fresh frame with its own camera info); check
  uses the current image, and an entity it cannot show is unknown. It never raises.
- **Attribute sources and FindPeople:** `both` dropped; a registry of sources, checked at start; one list of what the
  people pipeline judges; FindPeople finds a confirmed fit first and otherwise reports who might fit, nearest first;
  the find asks them (37v) and never takes anyone on a guess; the room filter runs before asking.
  Every action that finds people words what it could not check the same way (`actions/util/unchecked.py`).
- **Facts:** `(open x)` asks "is the x open?"; one naming function `spoken_name` (robot_smach_states) for facts, find
  and hand-over: the type or id only when the environment knows the name, else unknown; the look reuses
  `look_at_segmentation_area`; effect checks within the `effect-check` time limit; action_server's doctests run in CI.
- **ED people plugin:** the unknown people of the previous detection are replaced at the next one (they piled up);
  only keypoints people_recognition trusts make a person's picture (evaluated on the four person photos); a warning
  when a person gets no picture; `boxMask` in `person_image` with gtests.
- **Simulated people:** one source of truth, the person model's entry in the world's `objects_sdf.yaml` (`person:`
  posture, tags, shirt colours); the dummy recognition takes the model's pose from Gazebo and the box around the
  person with ROS's camera model; `people.yaml` is gone.
- **Test tools:** the manual model tools end in `_eval.py`; the photo evaluation re-judges old runs without crashing
  and records any error per request; the simulation test judges every answer, has an exit code and a judged `open`
  case (the fridge).
- **Areas 9b-11 (2026-12-10 to 2026-12-13):** the audit's gaps; per-place results and `perception_failed` (37t-37v);
  judging people fast, remembering them over a search and the step's deadline (37w-37y); deep validation and its fix
  rounds (37z-37zc); the design review (37ze).
- **Validated in simulation** (impuls, judged on Gazebo's truth; VLM numbers in vlm-evaluation.md): ED right after it
  starts gives `perception_failed` ("the segmentation models are still loading"), then success 1.1 s later; with the
  model server down a find by garment asks who might fit and ends `perception_failed` (80.5 s); 61 person detections
  leave ED 1 person entity and its memory at 533-537 MB (the leak fix of C1); a colour extractor's failure travels
  through ED and is told; two people seen in several looks are judged once each (95 s); a search without a description
  finds the person (as the challenges search); a person find in a room without `<room>_waypoint` drives to the room;
  a typed command through the planner ("find the person wearing a white t-shirt in the kitchen") replanned after a
  not_found and found her; "find the person in a t-shirt, then go to them" with the local model (37zc).
- **Not validated in simulation:** a slow camera; an entity behind the camera (unit tests only); three runs per model
  (Claude ran three times, the local model once); a search that ends at its deadline with time left to ask (unit
  tests only); a step with the `open` effect (no action declares it before S); the hand-over end to end (the pick-up
  fails in simulation, KNOWN_ISSUES #35: robot session 4.5).

### What P4 makes possible

**New:**

- Find a person by garment: "find the person wearing a jacket in the living room" (no source could judge it before).
- Gesture, pose and clothing colour judged by the VLM instead of the keypoint rules ("guide the person raising their
  left arm from the kitchen to the exit", "follow the sitting person", "find the person in red"); the rules missed every
  waving photo in our set.
- Honest results: "I found a person, but I could not check their garment"; who might fit is asked, never guessed.
- Building blocks: describe of any entity, check of any yes/no question, `(open X)` checkable after a step.

**Not yet** (and the item that closes it):

- "Tell me every object on the table", "the red cup", "the biggest object", objects YOLO does not know (pliers,
  doritos): objects still come from the detector, nothing asks the VLM about objects yet (P2, P3; item 4 for
  comparisons).
- "How many people are waving in the kitchen?": no count action for people (item 4); the judging is ready.
- "Tell me the pose of the person in the kitchen": values between steps and an action that uses describe (item 4).
- "Is the dishwasher open?" / "open the dishwasher": the fact is checkable, no action uses it (S).
- A question about a tall piece of furniture seen close by: one picture cannot show it (P6, looking in parts).
- Describing a guest (receptionist): describe can, the challenge does not use it yet.

### P4d as built (2026-12-03)

_Changed in P4f (above): `people.yaml` is gone (the person model's entry in `objects_sdf.yaml`), the sim test judges every answer._

- **Simulated people have a picture.** The dummy people recognition (`people_recognition_3d`) gives each person the
  corners of the box around them, from the floor to the head (`sim_people.person_image_box`, tested), so
  the ED people plugin (37q) keeps their picture as on the robot. KNOWN_ISSUES.md #28 of P4b is closed by this.
- **The simulation test** is `vlm_sim_test.py` in the `sim-validation` skill, with the scenario per world in
  `vlm_sim_scenarios/` (impuls: the dinner table, the closet, the kitchen person; expected answers written from the
  saved camera frames).
  - It places the robot at each viewpoint through Gazebo (the navigation is not under test). It waits until the robot
    stands still, upright and with its map pose caught up, and stops with an error otherwise.
  - Then it runs the robot's code: SegmentObjects and robot.vlm.describe, robot.vlm.check, the fact checker, the
    people pipeline, and FindPeople with HERO's sources.
  - Truth: the models' types, and their colours as the simulator shows them (not the object list's).
  - Every answer is judged (P4f): a find is right only with every attribute checked, a find that should fail only
    when the person was detected and described there; a failed request is "failed", not "declined"; an object ED
    segmented that is not clearly one model is counted as unmatched. Exit code 1 when any judged answer is not
    correct. The scenario names its environment (the object list) and FindPeople's search settings. The judged `open`
    case is the impuls fridge (a closed box: `(open fridge)` must be false); the closet stays not judged.
- **Results** (Claude, vlm-evaluation.md):
  - objects 6 of 7 (the "beer" model read as pringles);
  - checks 8 of 8;
  - the person 4 of 4;
  - FindPeople 3 of 3: the VLM follows what is shown, not the dummy's claims.
- **Found:** the simulated person's look contradicted `people.yaml` (KNOWN_ISSUES.md #28). Fixed: `people.yaml` says
  what the model shows (the user's choice), and the scenario runs the person's finds with both sources.
  Placing the robot inside furniture tips it over, and its base slides after a jump (robot-sim skill, HERO profile).
- **Not run:** the local model next to the simulation (about 1 GB of memory free on the development laptop); the
  sim test with a closable piece of furniture (the impuls models have no doors, so `(open ...)` is reported, not
  judged).

### P4c as built (2026-12-03)

_Changed in P4f (above): the table is `VLM_QUESTIONS`, the fact asks a question, `spoken_name` names the entity, an entity that cannot be shown is unknown._

- **`(open ?entity)`** has its check in `action_server/facts.py`. The robot looks at the middle of the entity's
  shape, then asks robot.vlm "the <entity> is open" (the entity's box shown with its surroundings, or the whole image
  when ED lacks it).
  - yes is TRUE; no is FALSE (the step fails: "I see that it is not open."); unknown, or a robot without a VLM, is
    UNKNOWN (the step's own result stands).
  - The entity is named by its type, or by its id when the type is missing or generic (furniture: "the kitchen
    cabinet").
- **Generic:** the facts a VLM judges are a table, `VLM_STATEMENTS` (predicate -> statement). `(on ?x ?y)` or
  `(in ?x ?y)` would each be one line there, plus their sentence when false. A test keeps the table, `CHECKS` and
  `FALSE_EFFECT_SENTENCES` complete.
- **No action declares `open` yet** (37l): that comes once S lets ask-for-help or an open action carry it. Closing
  needs a negated effect (`(not (open ?x))`), which effects cannot express yet: to design with S.
- **Tested** with fakes and Mockbot's VLM: every answer, the order look-then-ask, an entity ED lacks, furniture naming,
  no VLM, and a step judged by the fact. The simulation test is part of P4d, with the furniture.

### P4b as built (2026-12-03)

_Changed in P4f (above): no `both` / `AgreeingSources`, no whole-image fallback, `DescribeResult`, `person_matches` removed, only trusted keypoints._

- **ED keeps each person's image (37q).** `ed_people_recognition`'s plugin adds a measurement to every person it
  inserts: the camera image, masked by the box of the person's keypoints (`personImageBox`: all keypoints, 10%
  margin, at least 8 px, inside the image; gtest). `get_entity_info`'s `measurement_image_unmasked` is then the
  person's picture, as for objects. `get_entity_info` sent `uuid=` where the service field is `id`; fixed, with a
  regression test.
- **`robot.vlm`** (`robot_skills.vlm_part.Vlm`) has one `describe(entity, attributes, meanings)` for any entity (from
  ED's picture) and one `check(statement, entity=None)`. `check` projects the entity's shape into the current camera
  image (`vlm.projection.project_box`, pure and doctested) and shows it with its surroundings. It falls back to the
  whole image when the box is behind the camera, mostly outside the image, or has no shape or transform.
  - It never raises: every answer is UNKNOWN with `failure` saying why (new `Description.unknown`,
    `CheckResult.unknown`).
  - HERO has the part; Mockbot's `robot.vlm` answers UNKNOWN unless a test sets `descriptions` / `checks`, and its
    perception got `get_image` and `detect_person_3d` (37g).
- **Attribute sources (37k, 37s)** are in `robot_smach_states.util.attribute_sources`:
  - one interface, `AttributeSource` (`can_judge`, `judge`), with `PeopleRecognitionSource`, `VlmSource` (one request
    per entity for all its attributes; it works for objects too, given their vocabulary) and `AgreeingSources` (both);
  - `judge_attributes` asks each part of the sources once per entity (`AttributeSource.parts`/`combine`): one VLM
    request per person, also when some attributes are `vlm` and others `both`;
  - configuring `vlm` on a robot without a vlm part is an error at start, like an unknown name;
  - `person_attribute_sources(robot)` reads the robot's configuration (`robot.perception.person_attribute_sources`,
    from skills.yaml) over the defaults. HERO has all four on `vlm`.
  - A wrong name stops the action server at start.
  - `UNCHECKABLE_PERSON_ATTRIBUTES` is gone: what a source cannot see is the source's own knowledge (`can_judge`).
    The people pipeline's rules are `people_recognition_verdict`, which `person_matches` keeps using.
- **FindPeople** judges everyone (37r, `judge_people`) and writes a `PeopleSearchReport` (`search_report_designator`,
  through FindFirstPerson and FindPersonInRoom; P4f area 10): the people found with the attributes it could not check
  of them, and what failed in the perception (37t). The find action asks those who might fit (37v). Before the search
  it says what no source of the robot can judge.
- **llm_client** logs tokens per second with every request (the server's own measure; none is made up for the cloud).
  The log forwarding moved to `robot_skills.util.llm_logs`, used by the planner and robot.vlm.
- **Not yet tested on a running robot or simulation:** the ED plugin's measurement and `robot.vlm` with a real ED and
  camera (P4d, after the dummy people node gives boxes, KNOWN_ISSUES.md #28). The slowness of asking everyone is
  KNOWN_ISSUES.md #27.

### P4a as built (2026-12-03)

_Changed in P4f (above): `prompts.py` and `tools.py` are gone (prompts in the bringup, one module per tool)._

- **Library:** `robot_skills.vlm`. `describe` and `check` take the model as a `job`. The module has the answers
  (`answers.py`: JSON schemas, lenient reading), the views (`views.py`: crop, context, marked, whole; small pictures
  enlarged to a 448 px long side, never shrunk) and the prompts (`prompts.py`: fixed instructions, so they stay
  cached).
- **Vocabularies** (37d) come from `entity_descriptions.py`:
  - `person_attributes_to_describe()` (with `none` for gesture);
  - `object_attributes_to_describe(knowledge, color)`;
  - `COLOURS`;
  - the meanings.
- **llm_client:** the `claude_code` backend sends images through the CLI's streaming JSON input, and the `vlm` job
  has `cloud: claude_code`.
- **llama_server_ros:** new `cache_ram` setting (default 1024 MiB). The server's default RAM prompt cache (8 GB)
  had the server killed for running out of memory on the 16 GB development laptop.
- **Tools** in action_server's `scripts/`:
  - `vlm_photo_eval.py` (37m), with `--report` judging stored runs against the current expected answers;
  - `vlm_compare_networks.py` (37n);
  - `llm_measure.py`, now measuring `check` and `describe` through the module.
- **Results:** [vlm-evaluation.md](vlm-evaluation.md). In short:
  - Qwen3.5-4B stays the model;
  - describe works best on the crop;
  - the detector, not the VLM, is the bottleneck;
  - the Qwen models confuse the person's left and right;
  - the full-size reference run (Claude) gains 3 points on describe over the robot's resolution.
- **Changes to the design:**
  - 37j: describe defaults to crop (measured best); check keeps context.
  - 37p: the strip shows Claude's answers, decided by the user on 2026-12-03 because the paper shows only the
    pictures. The caption names the model. The 4B answers differently on two panels: it calls the waving person
    raising_right_arm and declines the pliers. No accuracy line in the figure.
- **Reviewed by the user 2026-12-03:** the changes in llm_client, llama_server_ros, hero_bringup and action_server.
  **P4e** is added as P4's last step: the user reviews what is not yet reviewed, before P4 is closed, with the
  temporary review guide (per increment: what it does, decisions, files in review order, tests, open points; deleted
  when P4 closed, its lasting content moved here, to KNOWN_ISSUES and vlm-evaluation.md). That is so far
  every P4 change in tue_robocup:
  - `robot_skills/vlm` and its tests;
  - `entity_descriptions.py` and its tests;
  - impuls;
  - the docs;
  - all of P4b, in every repo: llm_client (tokens per second), action_server (find, server start check, tests),
    ed_people_recognition (the person image), hero_description (skills.yaml) and tue_robocup (robot.vlm, attribute
    sources, FindPeople, Mockbot, docs), committed 2026-12-03 without review on the user's request;
  - all of P4c: action_server `facts.py` (the `open` fact, `VLM_STATEMENTS`) and its tests, and these notes;
  - all of P4d: people_recognition (`sim_people.py`, the dummy node, tests), the sim test in the sim-validation skill
    (`vlm_sim_test.py`, `vlm_sim_scenarios/impuls.yaml`), and these notes, vlm-evaluation.md and KNOWN_ISSUES.md #28.
- **Still open from P4a:**
  - latency on HERO2 with perception running (robot session);
  - the two TODOs in the expected answers (the device, the lock).

## 6. Object lists

**2027:** not published yet. The rulebook (2027 Rev-1 draft, §3.2.5) says the TC publishes at least 30 objects on the
first setup day. The minimal set of known objects it requires:

- Tableware: dish, bowl, cup (or mug), napkin
- Cutlery: fork, knife, spoon
- Bags (lightweight, stiff vertical handles); trays or baskets for two-handed manipulation
- A pourable object (such as a cereal box); a heavy object (1.0 to 1.5 kg); a tiny object (5 cm or smaller); a fragile
  object; a deformable object (cloth); laundry (a T-shirt); a laundry basket
- Common objects, available worldwide: Red Bull can, red Pringles container, solved Rubik's cube, Colgate toothpaste box
- YCB objects, and local household items bought during the competition

**Most recent official list: RoboCup 2026 Incheon**
([objects.md](https://github.com/RoboCupAtHome/Incheon2026/blob/main/objects/objects.md), 34 objects):

| Category | Objects |
|---|---|
| fabrics (fabric) | white_shirt, grey_shirt, blue_shirt, black_shirt, hand_towel |
| toys (toy) | rubiks_cube |
| snacks (snack) | pringles, seaweed |
| fruits (fruit) | apple, peach, mangostane, lemon, yellow_bellpepper, red_bellpepper |
| food (food) | instant_noodles, cornflakes |
| drinks (drink) | coke, red_bull, milk, soju, pepsi |
| cleaning_supplies (cleaning_supply) | dishwasher_tab, sponge, toothpaste |
| dishes (dish) | cup, spoon, plate, knife, fork, bowl |

Other competition data in the same organization: [GermanOpen2026](https://github.com/RoboCupAtHome/GermanOpen2026),
[PortugalOpen2026](https://github.com/RoboCupAtHome/PortugalOpen2026), [Salvador2025](https://github.com/RoboCupAtHome/Salvador2025),
[Eindhoven2024](https://github.com/RoboCupAtHome/Eindhoven2024). The command generator reads a competition folder in the
[CompetitionTemplate](https://github.com/johaq/CompetitionTemplate) layout (`objects/objects.md`, names, maps).

## 7. Progress log

- 2026-11-24: Planner runs in simulation with the `claude_code` backend; GPSR plans and executes "grab the apple from
  the dining table" after merging the YOLO/SAM `SegmentObjects` fix. Waypoint vocabulary tried and reverted. Design
  discussion recorded (section 3). Plan for the detector written (section 5); nothing implemented yet.
- 2026-11-25: Design of the detector labels decided (Q1 to Q27) and implemented on the `feature/llm` branches of eight
  repositories (section 5). Unit tests: 13 Python (label map, every environment), 7 C++ (map and vote), 3 + 3 Python
  (`Find`, `SegmentObjects`). In simulation, the map is written at launch and loaded by ED (59 labels; 14 of the 80
  COCO labels match `impuls`). Recipes sent to the action server, same order as a baseline run before the change:

  | Recipe | Before | After |
  |---|---|---|
  | find apple on the dinner table | ✓ | ✓ |
  | find a drink on the dinner table | ✗ | ✗ (COCO sees the coke can as `cup`, 0.41) |
  | find the coke on the dinner table | ✗ | ✗ (expected: a named object is strict) |
  | pick up the apple, place it on the salon table | ✗ (arm) | ✓ |

  GPSR with the LLM (Claude Code): "is there some food on the dinner table" → `find {category: food}` → succeeded
  ("I found a food"). "put the apple from the dinner table on the salon table" → found and grabbed the apple, then the
  drive to the salon table hung; "grab the apple from the dining table" → the drive to the dinner table hung. Both hangs
  are the known navigation/localisation issue, not the labels.

## Sources

- RoboCup@Home: [Rulebook 2027 Rev-1 (draft)](https://robocupathome.github.io/RuleBook/rulebook/master.pdf),
  [official CommandGenerator](https://github.com/RoboCupAtHome/CommandGenerator),
  [gpsr_commands.py](https://github.com/johaq/CommandGenerator/blob/master/gpsr_commands.py),
  [Incheon 2026 objects](https://github.com/RoboCupAtHome/Incheon2026/blob/main/objects/objects.md)
- Ultralytics: [YOLO26](https://docs.ultralytics.com/models/yolo26/), [YOLOE](https://docs.ultralytics.com/models/yoloe),
  [Open Images V7](https://docs.ultralytics.com/datasets/detect/open-images-v7),
  [YOLOE paper](https://arxiv.org/abs/2503.07465)
- GPSR systems: [NimbRo@Home 2024](https://arxiv.org/abs/2412.14989),
  [GPSR planning with exception handling](https://arxiv.org/abs/2405.15646),
  [LLM chaining for GPSR](https://arxiv.org/abs/2609.29043),
  [Taming the LLM](https://link.springer.com/chapter/10.1007/978-3-032-09037-9_24),
  [SocRob GPSR](https://fenix.tecnico.ulisboa.pt/downloadFile/2533669927387761/extended_abstract.pdf)
- Planning: [Code as Policies](https://arxiv.org/abs/2209.07753), [ProgPrompt](https://progprompt.github.io),
  [LLM+P](https://arxiv.org/abs/2304.11477), [Inner Monologue](https://arxiv.org/abs/2207.05608),
  [SayCan](https://arxiv.org/abs/2204.01691), [ReAct](https://arxiv.org/abs/2210.03629),
  [BTGenBot](https://arxiv.org/abs/2403.12761), [BTGenBot-2](https://arxiv.org/abs/2602.01870),
  [LLM-as-BT-Planner](https://arxiv.org/abs/2409.10444)
- Plan schema review (4.4): [Gemini Robotics-ER task orchestration](https://ai.google.dev/gemini-api/docs/robotics-orchestration),
  [ROSA](https://arxiv.org/abs/2410.06472), [SkiROS2](https://arxiv.org/abs/2306.17030),
  [Model-based planning and execution systems for robotics](https://arxiv.org/abs/2505.04493),
  [PlanSys2 4.0](https://discourse.openrobotics.org/t/plansys2-4-0-0-released-robust-and-covering-pddl-from-1-2-to-pddl/59031),
  [REFLECT](https://arxiv.org/abs/2306.15724), [Statler](https://arxiv.org/abs/2306.17840),
  [Embodied Agent Interface](https://arxiv.org/abs/2410.07166), [LLM-Modulo](https://arxiv.org/abs/2402.01817),
  [CoPAL](https://arxiv.org/abs/2310.07263)
- World models: [SayPlan](https://arxiv.org/abs/2307.06135), [Hydra](https://arxiv.org/abs/2201.13360),
  [ConceptGraphs](https://arxiv.org/abs/2309.16650), [DovSG](https://arxiv.org/abs/2410.11989),
  [OK-Robot](https://arxiv.org/abs/2401.12202)

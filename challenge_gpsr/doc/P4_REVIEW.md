# P4 review guide (temporary)

The guide for P4e, the user's review of P4, the VLM tools describe and check. Delete this file when P4e is done.

Per increment it lists:

- what the increment does;
- the decisions it follows, from LLM_PLANNING_DISCUSSION.md 5f (37a-37s), and what changed while building;
- the files in the order to review them, with what to look at;
- the tests and how to run them;
- what is still open.

To read a commit: `git show <hash>` in the repo; one file: `git show <hash> -- <path>`. Every repo is on
`feature/llm`, and none is pushed.

| Increment | Repos and commits | Reviewed? |
|---|---|---|
| P4a | llm_client `9f8bbff`, llama_server_ros `42b75de`, hero_bringup `f305146`, action_server `e5b4118`, tue_robocup `7157dab24` | All but tue_robocup (2026-12-03) |
| P4b | llm_client `b383a0b`, ed_people_recognition `075ae15`, hero_description `141126f`, action_server `7cf022b`, tue_robocup `5e9572a61` | No |
| P4c | action_server `6690f55`, tue_robocup `1346b6641` | No |
| P4d | people_recognition `3a83c0e`, hero_bringup `3c087c6`, tue_robocup (docs, this commit: `git log --grep LLM-P4d`); the sim test lives in the sim-validation skill (not in a repo) | No |
| P4f | Fixes of the user's comments and the full review, areas 0-11 (section "P4f as built" below) | Areas 0-8 reviewed per area |

Terms: GLOSSARY.md **Describe**, **Check**, **Attribute source**.

The sections P4a-P4d name the files as they were committed then; P4f renamed some (`prompts.py` and `tools.py`
became `describe_tool.py` / `check_tool.py` with prompts in the bringup, `vlm_photo_test.py` became `vlm_photo_eval.py`).

---

## P4a: the VLM tools as a library, the photo evaluation, the paper figure

### What it does

- **`robot_skills.vlm`**, a library without ROS, has two tools:
  - `describe(job, image, attributes, subject, box, view)`: each asked attribute gets a value from its list,
    `other` with a few words (a value the list lacks), or `unknown`; gesture may also be `none`.
  - `check(job, image, statement, subject, box, view)`: whether a statement holds, `yes` / `no` / `unknown`, with
    what the model saw.

  The model is passed in as a `job` (llm_client), so any model, or a fake in tests, can be used.
- **Views:** what the model is shown.
  - `crop`: the box with a 10% margin;
  - `context`: twice the box;
  - `marked`: the whole image with a cyan box;
  - `whole`: the whole image, no subject.

  Small pictures are enlarged to a 448 px long side and never shrunk.
- **Vocabularies, one source of truth each:**
  - people: `PERSON_ATTRIBUTES` and their meanings in `entity_descriptions.py`;
  - objects: the environment's object list (`object_attributes_to_describe`);
  - colours: one `COLOURS` list for clothing and object colour.

  Doritos (snack) and the alias `cola` were added to impuls.
- **Claude through Claude Code with images** (the CLI's streaming JSON input): no API key is needed. The `vlm` job got
  `cloud: claude_code`; local stays the default.
- **`cache_ram`** for llama-server (default 1024 MiB). The server's default 8 GB RAM prompt cache got it killed for
  running out of memory on the 16 GB development laptop.
- **Evaluation tools** in action_server `scripts/`:
  - `vlm_photo_test.py`: the robot's code on the 18 private photos in `~/data/vlm_eval`, every view, with the
    expected boxes or with the robot's detectors. `--report` re-judges stored runs against the current expected
    answers, and prints describe and check as separate tables.
  - `vlm_compare_networks.py`: the VLM against today's networks (YOLO and the label map, the people pipeline, the
    colour extractor).
  - `llm_measure.py` now measures check and describe through the library.
- **Results** are in `vlm-evaluation.md`:
  - Qwen3.5-4B stays HERO's model (describe 0.83 on the crop, check 0.95); Claude Sonnet scores 0.97 / 0.99.
  - The detector is the bottleneck: with YOLO's boxes, describe falls to 0.39.
  - The Qwen models confuse the person's left and right.
  - Gemma 4 E4B times out.
- **The paper figure** is not committed: `tdp2027/vlm_figure/vlm_figure.png`, made by `make_vlm_scene.py`.

### Decisions (5f)

| # | In short |
|---|---|
| 37a | P4 is built around the tools: library first (P4a), then the robot part (P4b), the `open` fact (P4c), the sim test (P4d) |
| 37b | describe: value of the list / other + words / unknown; gesture `none` in describe's answer only |
| 37c | check takes a **statement**, not a question (a Question is asked of a person) |
| 37d | One source of truth per vocabulary; one COLOURS list (+ green, brown, purple, pink); doritos and `cola` in impuls |
| 37e | Meanings: left and right are the person's own; waving before a raised arm; garment = outermost upper-body garment |
| 37f | Library in robot_skills/vlm (no ROS); the robot part robot.vlm; the planner stays in action_server; log forwarding moves to robot_skills |
| 37g | The part never raises into a skill: unknown with the reason; Mockbot gets a vlm mock |
| 37h | Any VLM is configuration; Claude through claude_code; local is the default at a competition |
| 37i | Crops on the robot: person, object (ED's image), furniture (projected map box); for the person, replaced by 37q |
| 37j | The view is a parameter of every call; the evaluation measures each; defaults from the numbers |
| 37k | describe answers every person attribute; who judges each is a **source** per robot (people_recognition, vlm, both) behind one interface |
| 37l | The `open` fact gets its check (P4c); no action declares it until S |
| 37m | The photo evaluation: photos private, expected answers next to them, robot resolution, robot-realistic and VLM-alone reports |
| 37n | The comparison with today's networks is a benchmark script; the lasting comparison is on the robot and in simulation |
| 37o | Tests: complete over attributes, answers, views and failures; full suites (regression); an architecture check per increment |
| 37p | The paper's VLM box becomes real pictures with the model's answers; no latencies in the paper |

Changed while building:

- describe defaults to `crop`, which measured best; check keeps `context`.
- The figure shows Claude's answers (the user's choice); the 4B answers differently on two of the panels.

### Review order

tue_robocup (not yet reviewed):

1. `challenge_gpsr/doc/GLOSSARY.md`: Describe and Check.
2. `robot_smach_states/src/robot_smach_states/util/entity_descriptions.py`. Look at: `COLOURS`,
   `OBJECT_ATTRIBUTE_MEANINGS`, `object_attributes_to_describe`, `PERSON_ATTRIBUTE_MEANINGS`, `NO_GESTURE`,
   `person_attributes_to_describe`. These are the single sources of truth.
3. `robocup_knowledge/.../impuls/common.py`: doritos, coke's alias `cola`.
4. `robot_skills/src/robot_skills/vlm/`, in this order:
   1. `__init__.py`: the public names;
   2. `answers.py`: the answer types, the JSON schemas and the lenient reading (an unlisted value becomes other, a
      missing attribute unknown);
   3. `views.py`: how each view is cut, the margins and the enlarging;
   4. `prompts.py`: the fixed instructions (kept byte-identical for the server's cache) and the questions;
   5. `tools.py`: describe and check.
5. `robot_skills/test/nosetest/test_vlm.py`: a fake model over every view, answer kind and failure.
6. `robot_smach_states/test/util/test_entity_descriptions.py`: the vocabulary tests.
7. `robot_skills/README.md`, `robot_skills/package.xml` (python3-opencv).
8. `challenge_gpsr/doc/LLM_PLANNING_DISCUSSION.md` 5f (37a-37p, "P4a as built"), `vlm-evaluation.md` (results,
   decisions, limits, how to rerun), `vlm-or-llm.md` (summary point 7, 4.4, 6.3).

Already reviewed (for reference):

- llm_client: `claude_code_backend.py` (images), `anthropic_backend.py` (`image_block` public), `test_backends.py`.
- llama_server_ros: `launcher.py` (`cache_ram`).
- hero_bringup: `llm_client.yaml`, `llm_model_server.yaml`.
- action_server: `vlm_photo_test.py`, `vlm_compare_networks.py`, `llm_measure.py`, `test_llm_tools.py`.

### Tests

```bash
cd tue_robocup/robot_skills && python3 -m nose test/nosetest            # test_vlm.py: 20 tests
cd tue_robocup/robot_smach_states && python3 -m nose test/util           # entity_descriptions
cd action_server/action_server && python3 -m pytest -q test               # test_llm_tools.py
cd llm_client && python3 -m pytest -q test; cd llama_server_ros && python3 -m pytest -q test
```

robot_smach_states has 3 failures that were there before P4: `test_teams_name`, `test_hear_options_success`, and the
doctest of `HearOptionsExtra` (the NER parser).

### Open

- HERO2's latency with perception running (robot session).
- Two expected answers only the user can give (`expected_vlm_answers.yaml`): what the device in the cabinet is, and
  whether the lock is locked.
- The paper's `vlm.tex` still says "closed question"; it is now a statement.

---

## P4b: the robot part, attribute sources, people's images in ED

### What it does

- **ED keeps each person's image (37q).** The ED people plugin (`ed_people_recognition`) adds a measurement to every
  person it inserts: the camera image, masked by the box of the person's pose keypoints (10% margin, at least 8 px,
  inside the image). `get_entity_info` then gives a person's picture exactly as it gives an object's, and the message
  definitions do not change.
- **`get_entity_info` is fixed:** it sent `uuid=` while ED's service field is `id`, so it had never worked.
- **`robot.vlm`** (`robot_skills/vlm_part.py`):
  - `describe(entity, attributes, meanings)` for any entity, from ED's picture of it.
  - `check(statement, entity=None)`: in the current camera image, with the entity's 3D shape projected into it and
    shown with its surroundings. It uses the whole image when the box is behind the camera, mostly outside the image,
    or has no shape or transform.
  - It never raises: when it cannot ask (no picture, no camera image, no model server) or cannot read the answer,
    every answer is `unknown` and `failure` says why.
- **Attribute sources (37k, 37s)**, in `robot_smach_states/util/attribute_sources.py`:
  - One interface, `AttributeSource` (`can_judge`, `judge`, `parts`, `combine`), with three sources:
    `PeopleRecognitionSource`, `VlmSource` and `AgreeingSources` (both must agree).
  - The VLM is asked **only** for attributes whose source is `vlm` or `both`, and once per person: those attributes go
    into one request.
  - The source per attribute is the robot's configuration (`skills.yaml`, `person_attribute_sources`). HERO has all
    four on `vlm`.
  - A wrong name, or `vlm` on a robot without a vlm part, stops the action server at start.
- **FindPeople asks about everyone (37r)** and records, per found person, the attributes it could not check. The find
  action says them ("I could not check their garment."). Before the search, it says what no source of the robot can
  judge at all.
- `UNCHECKABLE_PERSON_ATTRIBUTES` is gone: what a source cannot see is now the source's own knowledge (`can_judge`).
- **llm_client** logs tokens per second with every request (the server's own measure; none is made up for the
  cloud). The log forwarding moved from action_server's planner to `robot_skills.util.llm_logs`, used by both the
  planner and robot.vlm.
- **Mockbot** has a `vlm` part (unknown unless a test sets `descriptions` / `checks`) and the perception mocks
  `get_image` and `detect_person_3d`.

### Decisions

| # | In short |
|---|---|
| 37q | ED keeps each person's image (keypoint box) as a measurement: one path for people and objects (the user chose "extend ED") |
| 37r | First version asks the VLM about everyone; the networks are not a pre-filter; slow, so known issue #27 |
| 37s | HERO judges every person attribute with the VLM; configuration only, one line moves an attribute back |
| 37f, 37g, 37i, 37k | As in P4a's table; carried out here |

Changed while building, after checking the design against "robust, generic, no patches":

- Attribute sources are generic (any entity with a vocabulary), not only for people.
- A mix of `vlm` and `both` would have asked the VLM twice per person. Sources are now made of parts that
  judge_attributes asks once each.
- A robot without a vlm part that configures `vlm` was only failing mid-search; it now fails at start.
- "The find action does not say what the VLM could not tell" was first written as a known issue, then fixed (the
  unchecked-attributes designator).

### Review order

1. ed_people_recognition (`075ae15`, new branch `feature/llm`):
   1. `include/ed_people_recognition/person_image.h`, then `src/person_image.cpp`: `personImageBox`, a pure function;
   2. `test/test_person_image.cpp`: 4 gtests (the out-of-image test caught a bug);
   3. `src/people_recognition_plugin.cpp`: `toRgbdImage`, `boxMask` (the mask at quarter resolution) and the
      measurement per person (sensor pose turned from the optical frame to geolib's);
   4. `CMakeLists.txt` and `package.xml`: the library, the gtest, the dependencies (cv_bridge, image_geometry,
      image_recognition_msgs, rgbd, sensor_msgs).
2. tue_robocup robot_skills (`5e9572a61`):
   1. `world_model_ed.py`: the `get_entity_info` fix and its docstring; `test/nosetest/test_world_model_ed.py`;
   2. `vlm/answers.py`: `failure`, `Description.unknown`, `CheckResult.unknown`;
   3. `vlm/projection.py`: `camera_from_info`, `box_corners`, `project_box` (pure, doctested);
   4. `vlm_part.py`: the part; `test/nosetest/test_vlm_part.py` (10 tests and the Mockbot test);
   5. `util/llm_logs.py` and `test/nosetest/test_llm_logs.py`;
   6. `perception.py`: `person_attribute_sources` from skills.yaml;
   7. `mockbot.py`: the `Vlm` mock, the perception mocks;
   8. `package.xml` (llm_client), `README.md` (robot.vlm).
3. tue_robocup robot_smach_states:
   1. `util/entity_descriptions.py`: `people_recognition_verdict` (the people pipeline's rules, one attribute) and
      `person_matches` on top of it; the removed uncheckable list;
   2. `util/attribute_sources.py`: the interface, the three sources, `judge_attributes`, `unjudgeable_attributes`,
      `make_sources`, `person_attribute_sources`;
   3. `human_interaction/find_people_in_room.py`: `judge_people`, `filter_people`, FindPeople's
      `attribute_sources` and `unchecked_attributes_designator`, FindFirstPerson passing it through;
   4. `human_interaction/find_person_in_room.py`: passing it through;
   5. tests: `test/util/test_attribute_sources.py` (19), `test/human_interaction/test_find_people_sources.py`
      (FindPeople on Mockbot).
4. tue_robocup `hero_skills/src/hero_skills/hero.py`: `robot.vlm` added.
5. hero_description (`141126f`): `custom/skills.yaml`, `person_attribute_sources`.
6. action_server (`7cf022b`):
   1. `actions/find.py`: the unjudgeable attributes from the robot's sources; `_not_checked_sentence`;
   2. `server.py`: the sources checked at start;
   3. `llm/planner.py`: the log forwarding now imported from robot_skills;
   4. tests: `test_outcomes.py` (the sentence; a wrong configuration stops the server), `test_recipe_configuration.py`
      (unchecked attributes per configuration; a wrong source), `test_llm_tools.py` (the moved test removed).
7. llm_client (`b383a0b`): `backend.py` `Completion.tokens_per_second`, `jobs.py` the log line, `test_jobs.py`.
8. Docs in tue_robocup:
   - GLOSSARY.md: Attribute source;
   - KNOWN_ISSUES.md: #27 (asking everyone is slow), #28 (people in simulation have no image);
   - LLM_PLANNING_DISCUSSION.md: 37q-37s, "P4b as built";
   - `challenge_gpsr/scripts/checkout_llm_branches.sh`: ed_people_recognition.

### Tests

```bash
cd tue_robocup/robot_skills && python3 -m nose test/nosetest            # 51 OK
cd tue_robocup/robot_smach_states && python3 -m nose test                # 168, the 3 known failures
cd action_server/action_server && python3 -m pytest -q test               # 184 at P4b
cd llm_client && python3 -m pytest -q test                                # 78
```

The ED plugin's gtest: build it outside the workspace, which has testing off (skill `tue-ros-dev`, "C++ gtests").

### Open

- **Not tested yet with a running ED and camera:** the plugin's measurement and robot.vlm. This is P4d; it needs the
  dummy people node to give boxes (KNOWN_ISSUES.md #28).
- **Asking everyone is slow:** about 5-10 s per person with the local 4B (KNOWN_ISSUES.md #27); ways to improve are
  listed there.

---

## P4c: the `open` fact

_Changed in P4f (section "P4f as built"): the fact asks a question ("is the fridge open?"), the entity is named by
`spoken_name` (type, id or id without -N, only names the environment knows; otherwise unknown), an entity the part
cannot show is unknown, and the simulation test judges the fridge (area 11)._

### What it does

The fact `(open ?entity)` has a check in action_server's fact checker (`facts.py`):

- **How it checks:** the robot turns its head to the middle of the entity's shape and waits until it is there. Then
  it asks robot.vlm "the <entity> is open". The entity's box is shown with its surroundings; the whole image is used
  when the world model does not have the entity.
- **What the answer means:**
  - "yes" makes the fact true;
  - "no" makes it false, so the step fails and the robot says "I see that it is not open.";
  - "unknown", or a robot without a VLM, leaves the step's own result standing.
- **Naming:** the entity is named by its type. Furniture whose type is missing or generic is named by its id ("the
  kitchen cabinet").
- **Generic:** the facts the VLM judges are a small table of predicate -> statement (`VLM_STATEMENTS`). Adding `on`
  or `in` later is one line each, plus the sentence the robot says when it is false. A test keeps that table, the
  checks and those sentences consistent with each other.

### Decisions

| # | In short |
|---|---|
| 25 (5d), ADR 0004 | A step is judged by the facts it promises; false fails it, unknown leaves its result; the VLM is one more source of facts |
| 37l | `open` gets its check now; no action declares it until S (ask-for-help or an open action) |
| 37i | Furniture is shown by its projected box, else the whole image after looking at it |

Follows from those decisions, without a new choice:

- The fact checker looks at the entity before asking.
- A clear "no" fails the step, as with every other fact.

### Review order

1. action_server (`6690f55`), `src/action_server/facts.py`:
   - the module docstring (the new predicate);
   - `FALSE_EFFECT_SENTENCES["open"]`, `VLM_STATEMENTS`, `GENERIC_TYPES`, `LOOK_TIMEOUT`;
   - `entity_name`, `check_by_vlm`, `_look_at`, `_vlm_check`, and `CHECKS` filled from the table.
2. `test/test_facts.py`:
   - the helpers `furniture()` and `robot_with_arm(vlm_checks=...)`;
   - `TestVlmFacts`: every answer, look-then-ask, an entity ED lacks, furniture names, no VLM, the table complete;
   - `TestJudgingByEffects.test_a_vlm_fact_found_false_fails_the_step`;
   - the no-check example changed from `open` to `on`.
3. tue_robocup (`1346b6641`): LLM_PLANNING_DISCUSSION.md "P4c as built" and the P4e list.

### Tests

```bash
cd action_server/action_server && python3 -m pytest -q test               # 191 (7 new)
```

### Open

- No action declares `open` yet; closing needs a negated effect (`(not (open ?x))`), to design with S.
- The simulation test of the fact is in P4d.

---

## P4d: the simulation test

### What it does

- **Simulated people get a picture in ED.** The dummy people recognition gives each person the keypoints of an
  upright box around them, from the floor to the head (`sim_people.person_image_points`). The ED people plugin from
  P4b then keeps their picture, as on the robot. People reported in the camera frame (`~people`) get one too,
  assuming a level camera.
- **The test, `vlm_sim_test.py`**, in the sim-validation skill: `~/.claude/skills/sim-validation/scripts/`, with the
  scenario `vlm_sim_scenarios/impuls.yaml`.
  - Per viewpoint it places the robot through Gazebo, waits until it stands still, upright and with its map pose
    caught up, looks, and saves the camera frame.
  - Then it runs the robot's own code:
    - SegmentObjects, then robot.vlm.describe of each entity ED made (truth: the nearest model's type, if clearly
      the nearest);
    - robot.vlm.check of statements (expected answers written from the frames);
    - the fact checker on `(open closet)`;
    - the people pipeline and robot.vlm.describe of the person;
    - FindPeople with HERO's attribute sources.
  - Colours are judged against what the models show (`model_colours`), not the object list.
  - `--frames-only` places the robot and saves the frames, to write the expected answers.
- **Results** (Claude), also in vlm-evaluation.md:

  | What | Result |
  |---|---|
  | Objects ED segmented (type) | 6 of 7; the "beer" model, a tall labelled cylinder, read as pringles |
  | Checks | 8 of 8 |
  | The person, from ED's picture | 4 of 4 |
  | FindPeople | 3 of 3: "in a t-shirt" found; "in red" and "raising the left arm", which the dummy claims, rightly not found |

### Decisions

| # | In short |
|---|---|
| 37o | The sim test runs on objects, furniture and the person model, against the simulator's truth, counting only what is visible |
| 37q | People's pictures in ED, here also in simulation through the dummy's box |

Chosen while building:

- Placing the robot instead of driving, because navigation is not under test and can box the simulated robot in.
- Colour truth from the model's look.
- The simulated person's data (`people.yaml`) says what their Gazebo model shows: one truth for both sources (#28).
- An entity matches a model only if it is clearly the nearest model.

### Review order

1. people_recognition (`feature/llm`, in `people_recognition_3d`):
   1. `src/people_recognition_3d/sim_people.py`: `PERSON_HEIGHT`, `PERSON_WIDTH`, `LEVEL_CAMERA_AXES`,
      `world_axes_in_camera`, `person_image_points`;
   2. `test/test_sim_people.py`: `TestPersonImagePoints` (4 tests);
   3. `scripts/dummy_people_recognition_3d_node.py`: `_fixed_person3d` fills `body_parts_pose`; both callers pass
      the camera info;
   4. `package.xml`: image_recognition_msgs.
2. hero_bringup `parameters/simulator/worlds/impuls/`: `people.yaml` (the kitchen person as the model shows him, and
   the rule that every person there matches their model), `objects_sdf.yaml` (the comment on the person model).
3. The sim test (skill, not a repo): `vlm_sim_test.py`, `vlm_sim_scenarios/impuls.yaml`; the sim-validation SKILL.md
   row; the robot-sim HERO profile (placing the robot, the person's look vs people.yaml). A find may set its own
   `sources` (`{}`: the people pipeline only), so the scenario checks both sources against the same model.
4. tue_robocup docs: vlm-evaluation.md ("In simulation"), KNOWN_ISSUES.md #28 (replaced, then fixed), LLM_PLANNING_DISCUSSION.md
   ("P4d as built", the P4e list), this file.

### Tests

```bash
cd people_recognition/people_recognition_3d && python3 -m pytest -q test            # 19
# in simulation (robot-sim skill: hero-start, SIM_TRUE_POSE=true hero-free-mode):
python3 ~/.claude/skills/sim-validation/scripts/vlm_sim_test.py \
    --scenario ~/.claude/skills/sim-validation/scripts/vlm_sim_scenarios/impuls.yaml --profile cloud
```

### Open

- **KNOWN_ISSUES.md #28, fixed (the user chose to make `people.yaml` say what the model shows):** the people pipeline's
  source judges the new entry as the model looks (checked offline). The scenario's new finds (standing in white with
  both sources; waving and red with the people pipeline) have not run in simulation yet.
- **Not run:** the local model next to the simulation (memory), and a closable piece of furniture for `(open ...)`.

---

## P4f as built (2026-12-06)

The user's 28 comments and the four reviewers' findings (all in P4F_REVIEW_FINDINGS.md, with the progress log per
area), fixed area by area; each area was reviewed by the user before its commit. What the design is now:
LLM_PLANNING_DISCUSSION.md "P4f as built" and the decisions 37c, 37f, 37g, 37i, 37k, 37l, 37m, 37q, 37s.

| Area | What | Commits |
|---|---|---|
| 0 | Tests pinning the behaviour P4f reuses or changes; ED forgets unknown people at the next detection (the leak) | action_server `003065b`; tue_robocup `5e6876876`, `930847491`; ed_people_recognition `a572b01` |
| 1 | Prompts and picture settings in the bringup; llm_client's prompt loader | llm_client `4860e99`; hero_bringup `7b8427a`; tue_robocup `9bd2618d5`; action_server `416da3e` |
| 2 | The library: one module per tool, check takes a question, ROS's region and camera model, padded views | tue_robocup `8b5342f2b`; hero_bringup `bef9686`; action_server `dc945f3` |
| 3 | The part: ED's recent picture (where and when), a fresh camera image, never raises | ed_gui_server `9434d6a`; tue_robocup `28446d0c8`; hero_bringup `ead4c0b`; llm_client `8ba1db6` |
| 4 | Attribute sources (no `both`, registry, checked at start); FindPeople ranks who surely fits | tue_robocup `91ad3d495`; hero_description `47920eb`; action_server `a17cb27` |
| 5 | Facts: a question, `spoken_name`, unknown when it cannot be checked, a time limit; `Shape.has_volume` | tue_robocup `bd0107081`; ed_python `a7f8cc6`; action_server `85975df` |
| 6 | Only trusted keypoints make a person's picture; `boxMask` tested; a warning without picture | people_recognition `5c063be`; ed_people_recognition `f4fbd09`; tue_robocup `8363c4fb5` |
| 7 | Simulated people from the world's person models, with ROS's camera model; `people.yaml` gone | people_recognition `689c8a5`; hero_bringup `f61ffad`; robot_launch_files `d246115`; tue_robocup `822ef720c` |
| 8 | Manual model tools `*_eval.py`; the photo evaluation re-judges and records every error; the sim test judges every answer | action_server `9593798`; hero_bringup `7a791bb`; llama_server_ros `4e2af4a`; llm_client `ba67f52`; tue_robocup `fb6851ea4` |
| 9 | Docs and skills: glossary, decisions, known issues #31, this section, the dev skill | tue_robocup (this commit) |
| 10 | Asking everyone is slow (#27); a failed search that could check nothing says so | to discuss |
| 11 | Verification: all suites and gtests, the sim test and the photo evaluation rerun | to do |

The sim test (sim-validation skill) and the skills are not in a repo.

---

## What P4 makes possible (explained to the user 2026-12-03)

**New:**

- Find a person by garment: "find the person wearing a jacket in the living room" (no source could judge it before).
- Gesture, pose and clothing colour judged by the VLM instead of the keypoint rules ("guide the person raising their
  left arm from the kitchen to the exit", "follow the sitting person", "find the person in red"); the rules missed every
  waving photo in our set.
- Honest results: "I found a person, but I could not check their garment."
- Building blocks: describe of any entity, check of any yes/no statement, `(open X)` checkable after a step.

**Not yet:**

- "Tell me every object on the table", "the red cup", "the biggest object", objects YOLO does not know (pliers,
  doritos): objects still come from the detector; nothing asks the VLM about objects yet (P2 fallback for rejected
  crops, item 4 comparisons).
- "How many people are waving in the kitchen?": no count action for people (item 4); the judging is ready.
- "Tell me the pose of the person in the kitchen": values between steps (item 4) and an action that uses describe.
- "Is the dishwasher open?" / "open the dishwasher": the fact is checkable, but no action uses it (item S).
- Describing a guest (receptionist): describe can, the challenge does not use it yet.

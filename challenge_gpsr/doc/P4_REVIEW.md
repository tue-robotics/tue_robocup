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
| P4d | (in progress) | No |

Terms: GLOSSARY.md **Describe**, **Check**, **Attribute source**.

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

## P4d: the simulation test (in progress)

Objects, furniture and the `human` model in Gazebo; robot.vlm against Gazebo's truth, counting only what is visible.
This section is filled in as P4d is built.

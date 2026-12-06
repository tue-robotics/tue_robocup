# P4f: every finding of the full P4 review (temporary)

The complete reports of the four independent reviewers of 2026-12-03, unedited, as the work list for P4f. The summary,
the questions for the user (Q1-Q4) and the plan are in P4_REVIEW.md, section "P4f". Delete this file with
P4_REVIEW.md when P4e is done.

Checked by Claude in the code before writing this file: reviewer A 1, 2, 4; reviewer B 1, 3, 4, 5, 7; reviewer C 1;
reviewer D 1, 2, 3. The rest are the reviewers' own verifications (they ran most of them, as each report says).

Status per finding: all open (nothing fixed yet). Mark each one when it is fixed in P4f, with the commit.

---

## Reviewer A: robot_skills VLM library and part, llm_client, llama_server_ros, hero_bringup

Scope: tue_robocup 7157dab24 and 5e9572a61 (robot_skills `vlm/`, `vlm_part.py`, `util/llm_logs.py`,
`world_model_ed.py`, `perception.py`, mockbot, hero_skills `hero.py`), llm_client 9f8bbff and b383a0b,
llama_server_ros 42b75de, hero_bringup f305146.

Tests ran green: robot_skills test_vlm, test_vlm_part, test_llm_logs, test_world_model_ed (35), vlm doctests (11),
llm_client (78), llama_server_ros (14). Scratch scripts: /tmp/claude-1000/review1/shape_bug.py, lib_edges.py.

### Findings

1. **vlm_part.py:128-143 (`_entity_box`), called from `check` at :96 outside the try. Bug, verified by running it.**
   - ed_python's `shape_from_entity_info` returns a bare `Shape()` (not None) for any entity whose convex hull is
     empty. So `shape is None` never holds for a real ED entity.
   - `shape.x_min` then raises `NotImplementedError` straight into the skill (`check("…", Entity(..., Shape(), ...))`
     raised).
   - A `RightPrism([])` gives `ValueError: min() arg is an empty sequence` the same way.
   - This breaks 37g ("never raises into a skill") and the docstring's "no shape -> whole image". It hits
     `(open ?x)` on any entity without a hull, e.g. a room or a waypoint.
   - Same bug in action_server `facts._look_at`: `shape.z_min` on the same `Shape()` crashes before `robot.vlm` is
     asked.
   - Fix: "no usable shape" = `not isinstance(shape, RightPrism) or not shape.convex_hull`. Better: all of
     `_entity_box` in a try that returns None and logs.

2. **vlm_part.py:65-67 and :92-96: the "never raise" guard covers only the model call. Bug, verified for one case.**
   - Before the try: `_is_person` (`is_a` with `super_types=None` gives a TypeError), `_entity_image`
     (`get_entity_info` catches only `ServiceException`), `get_rgb_depth_caminfo` (raises without a ROS node),
     `imgmsg_to_cv2(rgb, "bgr8")` and `_entity_box`.
   - Verified: an rgb message with encoding 16UC1 raised `CvBridgeError` into the caller.
   - Fix: wrap the whole body of `describe` and `check`; return `Description.unknown` / `CheckResult.unknown` with
     the specific messages.

3. **vlm/projection.py:71-73: a sub-pixel box gives UNKNOWN instead of the whole-image fallback. Bug, verified.**
   - `project_box` checks the area before rounding. A box under 1 px returns `Box(320,240,320,240)`.
   - `views.clip_box` then raises `ValueError` inside `vlm.check`, so the part answers UNKNOWN ("ValueError ... not
     inside the image") instead of asking about the whole image.
   - Fix: `project_box` returns None when the rounded box is empty (or below a minimum size, e.g. 8 px).

4. **vlm_part.py:92 with perception.py:376-408: the camera input is fragile, stale, and depends on the depth camera.
   Generality and correctness risk; code path verified, effect on HERO not.**
   - `check` takes its image through `get_rgb_depth_caminfo`:
     - needs the depth and `depth_registered/camera_info` topics: an RGB-only robot, or a robot whose depth driver is
       down, can never check;
     - projects with the **depth** camera's K: right only when the registered depth has the RGB image's size (HERO's
       Xtion probably does; unverified);
     - on timeout it silently returns the previous call's `_image_data`, so `check` (e.g. in facts after `_look_at`)
       can ask about a frame taken before the head turned. (Also: the synchronizer's slop is 10 s.)
   - Fix: a perception method that returns a fresh RGB image with its own camera_info (stamp after the request).
     Reject or scale K when `camera_info.width/height` differ from the image.

5. **vlm_part.py:97-98: the subject is named differently from the statement. Design.**
   - Default subject `"the " + etype`; facts.py's `entity_name` uses the id for generic types.
   - Furniture with etype `furniture`: "The furniture is in the middle of the picture. Statement: the kitchen cabinet
     is open."
   - Naming logic in two places that disagree.
   - Fix: one shared `entity_name` in robot_skills used by both, or facts passes `subject=`.

6. **vlm/views.py:80-82 (CONTEXT): the "middle of the picture" sentence is false after clipping. Design / prompt
   correctness.**
   - For a box at the image edge, `scale_box` clips: `Box(0,100,80,300)` becomes `Box(0,0,120,400)`, so the subject
     is the left two-thirds, not the middle.
   - CONTEXT is check's default for furniture, often large and near the edges.
   - Fix: pad the context cut with a border (`cv2.copyMakeBorder`) so the subject stays centred, or adapt the `where`
     sentence when clipped.

7. **vlm/tools.py:33-34: describe does not check the attribute values. Bug, verified.**
   - A string instead of a list, `{"color": "red"}`, makes the enum `['r','e','d','other','unknown']` and the prompt
     line "- color: r, e, d".
   - An empty list `{"gesture": ()}` sends "- gesture: " with no values.
   - A list containing `unknown` or `other` gives a duplicate enum entry.
   - Fix: `ValueError` unless every value list is a non-empty list or tuple of strings without OTHER or UNKNOWN.

8. **vlm_part.py:72 and :104: `except Exception` turns caller bugs into a model failure. Design.**
   - A `ValueError` from wrong arguments (empty attributes, bad view, items 3 and 7) becomes UNKNOWN with a logwarn,
     the same as "no model server". FindPeople then reports "could not check" instead of exposing the bug.
   - Fix: keep never-raise, but log caller errors (argument `ValueError`s) at error level and say so distinctly in
     `failure`.

9. **Decision 37g vs vlm_part.py: "reports itself not operational" is not built. Design contradiction.**
   - `Vlm` never sets `_operational`; a missing model server or configuration shows only per request.
   - Fix: `_operational=False` after a `BackendError` with `unavailable=True` (True again on success), or change 37g
     and P4_REVIEW.md.

10. **Decision 37m / "P4a as built" vs vlm_part.py:119-124: the robot shows a different crop than the one evaluated.
    Design contradiction.**
    - The evaluation's describe crop is `views.CROP` (10% margin, at least 8 px), "cut with the robot's own
      functions".
    - On the robot, describe sends ED's `measurement_image_unmasked` as is: the gui server's mask bounding box plus
      20 px. For people: the plugin's 10% box plus another 20 px. JPEG-encoded twice (95, then 90).
    - So "crop is best" does not apply exactly to the robot's picture.
    - Fix: ask with `measurement_image_border=0` and apply `views.CROP` margins in robot_skills, or document the
      difference in vlm-evaluation.md.

11. **vlm_part.py:52-75: describe has a single picture source. Design / generality.**
    - Only ED's last measurement: furniture or anything ED never measured is always UNKNOWN ("ED has no picture").
    - The image can be old (last measurement, possibly from another viewpoint).
    - check has the projection path, describe does not.
    - Fix: one `_picture(entity)` for both: ED's image when recent, else the projected box in the current frame.

12. **Test gap, robot_skills/test/nosetest/test_vlm_part.py:41-63, 106-112: transform and projection not really
    tested.**
    - The tf fake is the identity and the entity is already in the camera frame. These would all still pass:
      inverting the transform; composing in the wrong order (`pose.frame * T`); swapping the shape axes; the wrong
      camera_info.
    - Only the "middle of the picture" text and the first two lookup arguments are asserted; not the stamp, not the
      box.
    - Add a test with a rotated or translated camera and assert the resulting Box (e.g. FakeJob decodes the picture's
      size).

13. **Test gaps (no test would catch a break):**
    - vlm_part (no `timeout` or `meanings` test at all):
      - entity with `Shape()` or an empty hull (item 1);
      - sub-pixel box (item 3);
      - rgb present but `camera_info` None (only all-None is tested);
      - `_is_person` via `is_a("person")` (only etype is tested);
      - an explicit `subject=` in describe and check;
      - the default subject with `etype` None or `""`, underscores replaced;
      - `meanings` and `timeout` reaching `vlm.describe` / `vlm.check`;
      - a corrupt JPEG (imdecode None);
      - empty attributes;
      - a box mostly outside the image at part level;
      - lazy `_model()` with `for_job` raising.
    - views: `make_picture` CONTEXT (only `scale_box` is tested; if CONTEXT called `grow_box`, `test_every_view` would
      still pass, it checks only the sentence); enlarging a small WHOLE or CONTEXT picture.
    - llm_logs: `RospyHandler`'s error and debug branches.
    - perception: `person_attribute_sources` loading from the parameter server.
    - llm_client claude_code: a streamed answer with `stop_reason == "max_tokens"`; `structured_output` in a streamed
      result line.
    - Weak tests: `test_a_statement_without_an_entity_is_about_the_whole_image` only asserts a phrase is absent (would
      pass for MARKED too); `TestMockbotVlm`'s `assert_called_with` tests the mock, not behaviour.

14. **util/llm_logs.py:16-25: low design issues.**
    - `RospyHandler.emit` has no try / `handleError`: a record that fails to format raises into llm_client's caller.
    - `forward_llm_client_logs` forces the level to INFO, overriding a DEBUG level someone set.
    - Fix: wrap `emit` like the stdlib handlers; raise the level only when it is NOTSET.

15. **vlm/views.py:39: low generality.** `MIN_LONG_SIDE = 448` (a model-encoder tuning) is fixed in the generic
    library and cannot be set through `describe`, `check` or `Vlm`. Fix: a job or robot setting, or a parameter.

### Checked and fine (A)

- Transform math in `_entity_box`: `lookup_transform(camera, map, stamp)` then `T * pose.frame * corner` is right.
- `project_box` handles corners behind the camera or nearer than MIN_DEPTH, mostly-outside boxes, uncalibrated K (all
  zeros: None) and zero width/height camera info.
- `clip_box`, `grow_box`, `scale_box`, MARKED drawing and `enlarge` (never shrinks) are correct; crop and enlarge
  sizes as tested; a 4-channel image encodes fine.
- `read_description` / `read_check` leniency: fenced JSON, case and hyphens, a value without its object, None or
  missing values -> UNKNOWN, an unlisted value -> OTHER with words, booleans and "true"/"false" in check; non-object JSON
  raises `VlmAnswerError`.
- Prompts: instructions constant (cached); the subject's type is never named in describe (tested).
- `Description.unknown`, `CheckResult.unknown` and the reprs match their doctests.
- `world_model_ed.get_entity_info`: `id=` matches the srv; empty response on `ServiceException` tested; also fixes
  challenge_manipulation/pdf.py.
- `Perception.person_attribute_sources` defaults to `{}`; Mockbot mirrors it.
- Mockbot `Vlm`: UNKNOWN with a failure unless set; `get_image` and `detect_person_3d` mocks added.
- `hero.py` adds `vlm` after `perception` and `ed`; llm_client imported lazily; nothing in vlm_part HERO-specific;
  robots without the part degrade (facts and attribute_sources check for it).
- Concurrency: no shared mutable state apart from the lazily made `_job` (a race there is benign); `CvBridge`
  stateless.
- llm_client 9f8bbff: images as stream-json, one user message with image blocks before the text; the last `result` line
  used; raw pixels refused before the CLI runs; errors and `unavailable` as before; `image_block` public, anthropic
  backend still uses it.
- llm_client b383a0b: `tokens_per_second` only from the server's timings; none invented for the cloud (tested).
- llama_server_ros 42b75de: `--cache-ram` passed, with a default and a test. hero_bringup f305146: the vlm job local by
  default with `cloud: claude_code`; consistent with 37h.
- robot_skills package.xml declares llm_client and python3-opencv (cv_bridge and tf2_kdl already). Doctests run in CI
  through test_doctest.py (`DocTestsRobotSkills` passes).

---

## Reviewer B: attribute sources, FindPeople, the find action, skills.yaml

Scope: tue_robocup 5e9572a61 (robot_smach_states `util/attribute_sources.py`, `entity_descriptions.py`,
`human_interaction/find_people_in_room.py`, `find_person_in_room.py`, tests), action_server 7cf022b (find.py,
server.py, planner.py, tests), hero_description 141126f.

Tests ran green: robot_smach_states in scope 63 + doctests of attribute_sources.py and entity_descriptions.py;
action_server test_outcomes, test_recipe_configuration 33. Scratch script: /tmp/claude-1000/review2/p4b_check.py
(confirmed 2, 4, 5 on Mockbot); 1 and 3 are confirmed by tests that assert the behaviour.

### Findings

1. **A person nobody could check wins over a confirmed fit** (bug, confirmed)
   - `find_people_in_room.py:298-331` (attribute filter, then `nearest` sort, then `return 'found'`).
   - A person whose attributes are UNCHECKED counts as fitting exactly like a confirmed fit; the nearest is taken, and
     the search stops at the first look with any such person.
   - "find the person in a jacket": VLM says jacket for anna at 3 m, can't tell for carl at 2 m -> carl.
     `test_find_people_sources.py` asserts `["carl", "anna"]`, locking this in.
   - Worse: model server down -> on HERO every attribute is `vlm`, everyone unchecked; "find the waving person"
     returns the nearest person at the first look, as a success with only "I could not check their gesture".
   - Fix: rank by (number of unchecked attributes, distance); accept an unchecked person only when no confirmed fit was
     seen after the whole sweep; consider not reporting success when nothing at all could be checked. (Q2.)

2. **`both` lets through people the working source rejected** (bug / design, confirmed)
   - `attribute_sources.py` `AgreeingSources.combine`: people recognition DOES_NOT_FIT + VLM UNCHECKED -> UNCHECKED,
     person kept.
   - `gesture: both` with the VLM unable to answer: a non-waving person gives `Judgement(fits=True, ['gesture'])`;
     `people_recognition` alone gives `fits=False`. `both` accepts more people than either source alone.
   - 37k "a disagreement is unknown": no + unknown is not a disagreement. Test `test_attribute_sources.py` case "d"
     encodes the current choice.
   - Fix: ignore UNCHECKED parts: all known verdicts equal -> that verdict; FITS vs DOES_NOT_FIT -> UNCHECKED; all
     unchecked -> UNCHECKED. Changes how 37k reads: the user's decision. (Q1.)

3. **The find result hides attributes no source can judge** (bug, honest results; confirmed by an existing test)
   - `find.py` `_not_checked_sentence`: `_unchecked_attributes` (no configured source can judge them) are only spoken
     in `_start`, then filtered out as "said before", so they never reach `execute_result.message`.
   - A robot with the defaults, or HERO with garment back on `people_recognition`: "find the person in a jacket" ->
     "I found a person at the kitchen."; the planner never hears the garment was not checked. `test_outcomes.py`
     asserts this (`(["garment"], ["garment"], "")`).
   - Fix: every unchecked attribute (judgeable or not) into the result message; only avoid speaking it twice.

4. **People outside the room are sent to the VLM, every look** (design / performance, confirmed)
   - `find_people_in_room.py` runs `judge_people` before the `query_entity_designator` room check.
   - A person in the next room was described by the VLM, then thrown away.
   - Nothing reused between looks: the same person described again on each of the 8 looks.
   - `search_timeout` (60 s) is only checked between looks, the find step's limit (`step_limits.py`) is 120 s: with a
     few people at 5-10 s each, a search where nobody fits ends as a step timeout instead of not_found.
   - KNOWN_ISSUES #27 covers slowness, not this ordering, which can be fixed without touching 37r.
   - Fix: filter by room (and distance) before judging; one judgement per person uuid for the whole search.

5. **Some wrong configurations get through the start check** (bug, minor, confirmed)
   - `person_attribute_sources`: `garment: both` or `garment: people_recognition` accepted at start; the garment is
     then never judged; the robot says so only when a task asks ("I cannot see the garment of people yet").
   - `{gesture: null, pose: vlmm}` raises `TypeError` in `sorted()` (None with a string); `gesture: [vlm]` raises
     `TypeError: unhashable`. Docstrings promise `ValueError`.
   - Fix: at start reject any attribute whose source cannot judge it (`can_judge` false); check every value is a string
     before building sets.

6. **Adding a new source means editing code in several places** (generality)
   - `make_sources` hard-codes the three names; `both` is always people recognition + the VLM. A face-recognition
     source or "both" over another pair needs code changes. Fix: a registry `{name: factory(robot)}`; the configuration
     lists the sources to agree, e.g. `pose: [people_recognition, vlm]`. (Q4.)
   - The attributes people recognition can judge appear three times: `PeopleRecognitionSource.can_judge`,
     `people_recognition_verdict` (`entity_descriptions.py`), `DEFAULT_PERSON_ATTRIBUTE_SOURCES`. Fix: one
     `PEOPLE_RECOGNITION_ATTRIBUTES` constant; derive the defaults from `can_judge`.
   - `parts()` flattens nested combinations: a nested combination whose rule depends on grouping ("any one fits"
     inside "all agree") would be judged wrongly. Fix: document the limit in the ABC, or call `combine` recursively.

7. **Duplicated paths and docstrings that no longer match the code** (design)
   - `filter_people(attributes=...)` no longer used by FindPeople (it judges inline); its docstring says "as FindPeople
     selects them" and "the VLM is asked about everyone"; its default is people recognition only, FindPeople's the
     robot's configuration.
   - `person_matches` has no caller outside tests; the module docstring still lists it as one of the three rules.
   - `AgreeingSources.judge` gives the same answer by a different path than `judge_attributes`.
   - Fix: remove the attribute path from `filter_people` (or have FindPeople use it); `person_matches` a thin wrapper
     over `judge_attributes` with the people-recognition source, or drop it.
   - Small: the `test_outcomes.py` find test docstring cites "KNOWN_ISSUES #28", which is now about the simulated
     person's look.

8. **Behaviour no test would catch if broken** (test gaps)
   - Passing `unchecked_attributes_designator` through FindFirstPerson and FindPersonInRoom, and `find._configure`
     wiring `_unchecked_while_searching` into FindPersonInRoom (test_outcomes injects the designator by hand).
   - FindPeople with both a room and attributes: judging vs room check order; the unchecked map holding only people in
     the room.
   - VlmSource: an `other` answer -> DOES_NOT_FIT; a wanted value in a different case;
     `meanings=PERSON_ATTRIBUTE_MEANINGS` reaching `describe`; `make_sources` with its own vocabulary or meanings
     (needed for objects).
   - `both` when the person has no `person_properties`; `unjudgeable_attributes` for `garment: both`.
   - FindPeople's failed path (the unchecked designator left as it was).
   - Configuration values that are not strings (the `TypeError`s of 5).

### Checked and fine (B)

- Other callers of FindPeople, FindFirstPerson, FindPersonInRoom, SetPoseFirstFoundPersonToEntity unaffected
  (restaurant, stickler_for_rules, serving_drinks, receptionist, final, `world_model/people.py`, the example): keyword
  arguments, new parameters at the end, none passes attributes.
- Without attributes FindPeople never builds the sources: HERO's all-`vlm` setting cannot affect other challenges.
- `person_matches` gives the same results as before the refactor.
- Mixing `vlm` and `both` still makes one VLM request per person (parts shared; tested).
- A robot without a vlm part configuring `vlm` or `both`: `ValueError` at start; the defaults need no VLM (AMIGO fine).
- A person without `person_properties` doesn't crash.
- A VLM failure -> UNCHECKED; an `other` answer -> DOES_NOT_FIT, as documented.
- `skills/person_attribute_sources` loaded by `hero_bringup.launch` from `hero_description/custom/skills.yaml`; the four
  values match 37s.
- The unchecked map is keyed by uuid, written only for the people returned; find.py reads it only on found, with a fresh
  designator per configure (no stale value).
- `Server.__init__` validates the configuration at start (tested); a configuration error during configure becomes a
  failed configuration with the message (tested).

---

## Reviewer C: the people image in ED, the simulated people, people.yaml

Scope: ed_people_recognition 075ae15, people_recognition (uncommitted P4d), hero_bringup (uncommitted
people.yaml/objects_sdf.yaml).

Built and ran in /tmp/claude-1000/review3: ed_people_recognition gtest 4/4 and catkin_lint pass; people_recognition_3d
pytest 19/19. Probes: probe.cpp (box and mask edge cases), probe2.cpp (ED types, linked to libed_core), check_sim.py
(projection).

### Findings

1. **ed_people_recognition_plugin.cpp:168-176 and 198-206: unknown people are never removed. Bug, verified against
   ED (and by Claude in ed's update_request.h).**
   - `setType(id, "unknown_person")` then `setType(id, "person")` write one map entry (`UpdateRequest::types` is a
     `std::map`), so the entity only ever has the type `person` (`hasType("unknown_person")=0`). The removal loop never
     fires.
   - Older than 075ae15 (2019); now each leaked person holds a measurement with the full `rgbd::Image` (BGR + float
     depth, about 2.1 MB at 640x480, shared by the people of one call).
   - The clearer only removes entities with convex hulls; people have none. Each `detect_people` call that sees someone
     leaks about 2 MB for the rest of the run. WaitForOperator (guidance.py) polls at 2 Hz; find_people_in_room calls
     `detect_people` twice per head view.
   - Each view also gives two entities for the same unknown person: `judge_people` makes two VLM requests per person
     (37r, KNOWN_ISSUES #27).
   - Fix: `setType(id, "person"); addType(id, "unknown_person")`, plus a test that applies the UpdateRequest to an
     `ed::WorldModel`. Optionally store only the RGB crop.

2. **dummy_people_recognition_3d_node.py:105-106 with sim_people.py:63: corners outside the image are clamped onto
   the border. Bug (sim), verified.**
   - `people_in_view` checks only the horizontal field of view; a person entirely above or below the image is still
     reported.
   - Head tilted 40° down, standing person 4 m away: all v between -437 and -0.2, clamped to 0; `personImageBox`
     accepts `[168 x 8 from (236,0)]`. ED keeps an 8-px strip of the top of the image as "the person"; the VLM
     describes it.
   - Fix: the box from the unclamped points, intersected with the image in Python; no body parts when empty; a vertical
     field-of-view check in `people_in_view`.

3. **hero_bringup objects_sdf.yaml:19-23 and people.yaml:18: the Gazebo person is not static and drifts.
   Design/robustness.**
   - Moved from (12.25, 2.2) to (12.43, 2.40), about 0.27 m. The dummy's box is placed from people.yaml's x/y.
   - The box is 0.3 m half-width + 10% margin: after that drift it holds about half the person; the VLM judges a
     cut-off person.
   - Fix: a `static` key in `ed_object_models/sdf_tools.spawn_sdf_from_yaml`; or, more robust, a world_people entry
     names its model and the dummy reads the model's pose from Gazebo.

4. **person_image.cpp:29-30 and people_recognizer_3d.py:349: picture from too little. Design; real-data part not
   verified.**
   - One keypoint is enough for a picture: a single body part gets one at the 8-px minimum (16x16 box); the VLM
     describes a person from 16 px, enlarged to 448.
   - Low-confidence keypoints are included: `body_parts_pose` holds every 2D keypoint, also below people_recognizer_3d's
     `probability_threshold`; the box uses all of them. YOLO-pose predicts hidden limbs with low confidence, so the box
     can grow over occluders (not checked on real images).
   - Fix: a minimum keypoint count or box size, and the same probability threshold; otherwise no measurement (the VLM
     honestly answers unknown).

5. **dummy_people_recognition_3d_node.py:101-107 and 156-159 (the camera-frame `~people` path). Design.**
   - These people do not exist in Gazebo, yet now get a box, assuming a level camera.
   - With every person attribute on `vlm` (37s), the VLM describes background as a person; before this change it
     answered unknown ("no picture").
   - Fix: no body parts on this path, or state the limitation in P4_REVIEW / P4d docs (they present it as a feature).

6. **dummy_people_recognition_3d_node.py:104-106: pixel coordinates from `camera_info_depth.K`, clamped with its size;
   the ED plugin reads them as RGB pixels. Generality.**
   - Right only with depth registered at the RGB resolution (HERO's `depth_registered`); otherwise the box is scaled or
     shifted.
   - Fix: clamp with `req.image_rgb.width/height`; document that K must be the RGB camera's.

7. **people_recognition_plugin.cpp:215-223: a named person's old picture. Design, low.**
   - If a named (face-recognised) person's new detection gets no measurement (conversion failed, no box),
     `get_entity_info` returns an earlier frame's picture; the VLM describes it as current (e.g. an old gesture).
   - Fix: warn when a person gets no picture; consider giving `vlm_part` the measurement's timestamp.

8. **sim_people.py:23 and 96-97. Generality, low.**
   - Lying: `PERSON_WIDTH['lying']=1.8` on both the east and north axes: a 1.8 m square footprint; seen end-on the box
     is about three times the person's width.
   - Very near: corners closer than 0.1 m are dropped, not clipped (centre at 0.35 m: 4 of 8 dropped). Small effect
     (the box is clamped anyway).
   - Fix: optional `yaw` in people.yaml (objects_sdf has one) for an oriented footprint; clip corners to the near plane.

9. **Test gaps.**
   - ED plugin: the optical-frame flip (a wrong flip passes every test); `toRgbdImage` (16UC1 to metres, rgb8 to bgr8,
     the failure path); `boxMask` (factor-4 rounding, sizes not divisible by 4); "measurement only when there is a box";
     unknown-person removal (would have caught 1). Fix: move `boxMask` and the pose flip into person_image.cpp, gtest
     them, add a WorldModel-level test.
   - `personImageBox`: a single keypoint (minimum size); keypoints partly past the right or bottom edge.
   - Python: the dummy's `_fixed_person3d` body-part filling (clamping, the `K[0]==0` guard, uint32 range); a tilted
     camera through `world_axes_in_camera` (only level rotations tested); a person outside the vertical field of view
     (2); the lying posture; the near-person corner dropping.

### Checked and fine (C)

- `personImageBox` matches its docstring example `(92,15,96,420)`; the out-of-image guard works.
- `boxMask`: mask pixels inside the image at 640x480 and 642x481; rounding grows the box by at most 3 px;
  `get_entity_info` iterates with the RGB width, so the factor is right.
- The optical-to-geolib flip `R * diag(1,-1,-1)` equals rgbd_image_buffer's; the sensor pose comes from the image's own
  frame.
- Timestamps agree: measurement stamp = RGB stamp = person header stamp = the TF lookup time.
- Thread safety: the service runs from `cb_queue_` inside `process()`; the image is a shared const pointer.
- Entity and measurement arrive in one UpdateRequest (no half state).
- Encodings: cv_bridge RGB -> BGR8; 16UC1 depth in mm -> 32F metres; a failed conversion is caught and the people are
  still inserted; no people -> no image copy.
- Real vs dummy messages: the plugin reads only `roi` from `body_parts_pose`; both give RGB pixel coordinates; nothing
  in tue_robocup or action_server reads `body_parts_pose`.
- Named people: the measurement buffer is bounded at 5 plus the best one.
- Projection: in the world_people path at least one corner always has z ≥ 0.3; `world_axes_in_camera` returns columns
  (a transpose would be caught).
- Docstring numbers in sim_people verified; people.yaml tags `LNotHolding`/`RNotHolding` valid.
- Docs: 37q and "P4b/P4d as built" match the code, except finding 5.

---

## Reviewer D: the `open` fact (P4c), the photo evaluation (P4a), the sim test (P4d)

Scope: action_server 6690f55 and e5b4118; `~/.claude/skills/sim-validation/scripts/vlm_sim_test.py` and
`vlm_sim_scenarios/impuls.yaml`.

Tests ran green one file at a time: test_facts 26, test_outcomes 37, test_recipe_configuration 68, test_llm_tools 7;
`entity_name` doctest by hand. Scratch scripts: /tmp/claude-1000/review4 (`repro_subject.py`, `repro_rejudge.py`).

### Findings

1. **facts.py:178-183 (`check_by_vlm`): a clear "no" about an entity the robot is not looking at becomes FALSE and
   fails the step. Bug.**
   - ED lacks the entity: no look; the VLM gets the whole image of wherever the head points with only "Statement: the
     dishwasher-2 is open". Reproduced: no head call, a fake "no" gives FALSE.
   - The look fails: `wait_for_motion_done`'s return value is ignored. Entity behind or mostly outside the camera:
     `vlm_part` quietly falls back to the whole image. Reproduced with the entity behind the camera: "no" -> FALSE.
   - Only the prompt's "never guess" keeps this from failing a step that succeeded; whether a real model answers "no"
     here is not verified.
   - Against "Honest results" (not checked = unknown) and 37i (whole frame "after looking at it").
     `test_an_entity_the_world_model_lacks_..._in_the_whole_image` (test_facts.py) asserts FALSE: locks it in.
   - Fix: UNKNOWN when ED lacks the subject or the look did not arrive; `vlm.check` reports whether the box was shown
     (or a `require_box` option); a whole-image answer is UNKNOWN for facts.

2. **facts.py:183: the prompt's subject contradicts the statement. Bug.**
   - `check_by_vlm` passes no `subject=`; `vlm_part.check` uses "the <etype or object>".
   - In SDF worlds such as impuls furniture has an empty type in ED (the loader only sets `<model type=...>`, used for
     rooms and waypoints). Reproduced for `(open closet)`: "The object is in the middle of the picture.\\n\\nStatement:
     the closet is open". With type `furniture`: "The furniture is in the middle…".
   - Fix: pass `subject="the " + entity_name(...)`.

3. **facts.py:150-163 (`entity_name`, `GENERIC_TYPES`): naming breaks on real ED types and ids. Bug, verified.**
   - `(open entry_door)` -> "the waypoint is open": every arena door entity (`entry_door`, `exit_door_*`,
     `initial_pose_door_*`) has type `waypoint`. Waypoints have no shape, so `_look_at` looks at the floor.
   - A room -> "the room is open" (matters for a future `(in ?x ?room)`).
   - A segmented object with an empty or `unknown` type -> "the 4235a1c9e0f94c2a is open".
   - `dishwasher-2` stays "the dishwasher-2".
   - Fix: the type only when it is an object or furniture name from the environment's knowledge (allowlist, not
     denylist); otherwise the id without its `-N` suffix; never a UUID: UNKNOWN for such an entity.

4. **vlm_sim_test.py:262: a positive find counts as correct even when none of its attributes were checked. Bug in the
   sim test.**
   - attribute_sources keeps an entity whose answers are UNKNOWN (also a failed request) as fitting, attributes
     "unchecked". With the model server down, `{garment: t_shirt}` and `{pose: standing, clothing_color: white}` still
     find the only person in view and are judged correct; the unchecked list is printed, not judged.
   - Negative finds pass whenever nobody is detected at all.
   - Fix: a found person is correct only when none of the find's attributes are in `unchecked[first.uuid]`; require the
     person to be detected (a describe-person result) before judging negative finds.

5. **Sim test can show "nothing wrong" without having judged anything. Test gap.**
   - :275: a check whose request failed (no model, no camera) counts as "declined", not "failed" (`judge()` keeps them
     apart for describe).
   - :291: the only fact, `(open closet)`, has `expected: null`: the P4c path (look, naming, box, mapping) is never
     judged in simulation.
   - :172/178: a segmented entity with no clear nearest model gets `expected={}` and adds nothing to the totals, unseen.
   - No exit code.
   - Fix: "failed" for checks and facts; count "unmatched" entities; a judged `open` case (a door model from
     ed_object_models, or a closable model); exit 1 on any wrong or failed answer.

6. **server.py:260 with facts.py:194-195: effect checks are outside the step time limit and cancel. Design.**
   - The look can take up to 6 s, then the VLM job timeout: 30 s local, 60 s cloud plus the local fallback; all
     synchronous after the step; a cancel takes effect only afterwards.
   - Fix: a time budget for effect checks; pass `timeout=` to `vlm.check`.

7. **test_facts.py `TestVlmFacts`: no test for**
   - a look that fails, or an entity behind the camera;
   - a robot with a VLM but no head;
   - the subject passed to `check` (2);
   - waypoint, room or UUID names (3);
   - a statement with more `{n}` than arguments (IndexError, becomes UNKNOWN);
   - an off-centre hull for the look point (the fixture is centred and unrotated).
   - Also: `catkin_add_nosetests(test)` (CMakeLists.txt:17) runs no doctests, so `entity_name`'s examples never run in
     CI.

8. **facts.py:192-196 (`_look_at`). Generality.**
   - Needs `robot.head`: a robot with a VLM but no head always gives UNKNOWN, logged "Checking … failed" (verified).
   - Looks at the pose origin's x/y with the shape's middle height, not the hull's centre: wrong for models whose origin
     is not their centre.
   - Fix: look at `((x_min+x_max)/2, (y_min+y_max)/2, (z_min+z_max)/2)`; without a head skip the look and rely on the
     box check of 1.

9. **The sim test's generality.**
   - The object list comes from `ROBOT_ENV` (:352), not the scenario: a mismatch judges against the wrong list
     silently (`vlm_photo_test` sets it from its file).
   - FindPeople's `look_range`, `look_steps`, `search_timeout` hard-coded (:246).
   - Assumes the Gazebo world equals the map and model names equal the objects_file ids; for another world placement
     raises (good), but truth matching silently stops matching.
   - Robot and model names correctly come from the scenario.
   - Restore: `person_attribute_sources` restored in a `finally` (good); robot pose, head and the ED entities it adds
     (segmented objects, people) are not; whether that affects later views or runs is unchecked.

10. **vlm_photo_test.py:340 (`rejudge`), P4a. Bug, low.**
    - When the expected answers gain an attribute an old run did not answer, `--report` crashes with KeyError
      (reproduced: `KeyError 'material'`).
    - `send` (:212) catches only BackendError, VlmAnswerError and ValueError: any other exception in a worker ends the
      run without writing `--output` (not run).
    - `send`'s box scaling for `--full-size` and its "missed" path have no tests.
    - Fix: judge only the attributes present in the answer (others "not asked"); catch Exception per request.

11. **Docs contradict the code. Design.**
    - 37l says the `open` fact is "tested with the mock and in simulation"; P4d says "reported, not judged"; P4_REVIEW's
      P4c "Open" still points to P4d for it.
    - P4_REVIEW, "P4c as built" and the `VLM_STATEMENTS` comment say id naming is for furniture; the code uses the id
      for any entity, objects too (3).
    - 37i's fallback is the whole frame "after looking"; the code asks without looking when ED lacks the entity (1).

### Checked and fine (D)

- Adding a VLM fact: one `VLM_STATEMENTS` line + its false sentence; a test keeps `CHECKS`, `VLM_STATEMENTS` and
  `FALSE_EFFECT_SENTENCES` in step.
- A missing predicate gives UNKNOWN with a warning; any exception in a check gives UNKNOWN through `check_fact`.
- yes/no/unknown -> TRUE/FALSE/UNKNOWN; a robot without a vlm part gives UNKNOWN; `robot.vlm` never raises for a model
  that is down or times out.
- Server: FALSE fails the step with the action's `EFFECT_NOT_REACHED_REASON` and the "open" sentence; UNKNOWN leaves the
  step's result; `correct_records` does nothing for open.
- Unknown and false facts reach the planner as "(open x) unknown/false" in `describe_outcome`, ids replaced by anchors;
  the planner instructions list no predicates (no vocabulary mismatch).
- No action declares `open` (37l).
- `look_at_point(timeout)` waits for the setpoint; the order look, wait, check is tested.
- `vlm_photo_test`: scaling never enlarges; `iou` and `detector_box` correct; balanced accuracy; nulls and removed
  photos drop out in `rejudge`; exit code 1 on failures; the YAML expected values are real booleans.
- `llm_measure` uses `vlm.check`/`describe` on the vlm job; its test checks both prompts and the job routing.
- Sim test placement: tilt and tolerance checks and the localization wait raise instead of passing silently.

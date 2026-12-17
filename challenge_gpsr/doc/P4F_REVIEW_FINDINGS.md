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
   - Default subject `"the " + etype`; facts.py's `spoken_name` uses the id for generic types.
   - Furniture with etype `furniture`: "The furniture is in the middle of the picture. Statement: the kitchen cabinet
     is open."
   - Naming logic in two places that disagree.
   - Fix: one shared `spoken_name` in robot_skills used by both, or facts passes `subject=`.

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
`spoken_name` doctest by hand. Scratch scripts: /tmp/claude-1000/review4 (`repro_subject.py`, `repro_rejudge.py`).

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
   - Fix: pass `subject="the " + spoken_name(...)`.

3. **facts.py:150-163 (`spoken_name`, `GENERIC_TYPES`): naming breaks on real ED types and ids. Bug, verified.**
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
   - Also: `catkin_add_nosetests(test)` (CMakeLists.txt:17) runs no doctests, so `spoken_name`'s examples never run in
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

---

## The user's review (P4e comments, 2026-12-06), with the proposed action

The user's comments per increment (shortened, their numbers), Claude's answer in short, and the proposed action. Order
agreed: the user's comments first, then Q1-Q4, then the reviewers' findings above. Status: answered, waiting for the
user's agreement on the actions.

### P4a

1. `Description` vs `CheckResult` naming. -> Rename to `DescribeResult` and `CheckResult` (tool name + Result).
2. `check_schema` reads as "check the schema". -> `describe_answer_schema`, `check_answer_schema`.
3. Hard-coded view parameters, edge cases? -> Yes: box at the image edge (context not centred, A6), tiny boxes
   enlarged to 448 (C4), MIN_LONG_SIDE/JPEG are model settings (A15). Action: model settings into the vlm job
   configuration; geometric ones stay constants, documented with the evaluation that set them; context padded so the
   subject stays centred; minimum subject size.
4. views.py: explain, smarter? -> Explained. Proposal: a table of views (view -> how its box is made + its "where"
   sentence) instead of the if-chain; grow_box and scale_box become one `expand_box(box, scale, min_margin)`; keep
   clip/cut/enlarge/encode (each one job).
5. Prompts in Python. -> Agree: instructions and question templates into .md files (package data of robot_skills, like
   the planner's task_planner.md in the bringup), loaded by prompts.py with placeholders.
6. tools.py in robot_skills? -> Explained the layering (part = robot-facing, vlm/ = ROS-free library shared with the
   photo evaluation, 37m). Proposal: organise vlm/ per tool: `describe.py` (describe, DescribeResult, its schema and
   reader), `check.py` (same for check), `views.py`, `projection.py`, prompts as .md; drop the name "tools".
7. Explain the views in views.py. -> Per-view docstrings: what it shows, when to use it, what the evaluation measured.
8. "check takes a statement": a command asks a question. -> check takes a closed (yes/no) question ("is the cabinet
   open?"), as the design and the paper say ("closed question"); VLM_STATEMENTS become questions; parameter `question`.

### P4b

9. What are attributes, sources, can_judge? -> Explained; glossary and docstrings to say it plainly.
10. Asking everyone is the bottleneck? -> Yes (#27). P4f: room/distance filter before asking (B4), one judgement per
    person per search, ED's duplicate people fixed (C1). Faster schemes (stop at the first fit, one request per image)
    stay #27, to measure.
11. Mockbot? -> Explained (one fake robot class, parts are mocks, answers only where a test sets them). No action.
12. Both target_link_libraries needed? -> Yes: each target links what it uses itself. No action.
13a. gtest convention and CI. -> Matches the siblings (ed_sensor_integration, geolib2, tue_config). CI runs every test
    CMake registers (gtests, nosetests on test/, catkin_lint, rostests); not the scripts/ tools nor the sim tests.
    Proposal: rename the manual model tools so they do not look like tests (`*_eval.py`), and make CI run action_server's
    doctests (D7).
13b. get_entity_info `id=uuid`. -> The service field is `id`; `uuid=` raised before sending (not caught) and the log
    printed the builtin `id`. No action.
14. projection.py: for what, accurate, tested? -> For entities with a shape in ED (furniture, segmented objects) in
    the current frame; conservative box of the 8 corners, pinhole without distortion; tested by doctests, a weak part
    test (A12) and the sim closet checks. Action: real transform test (A12).
15. Camera generic? -> The model is any pinhole CameraInfo; the dependency on the depth camera and its K is the
    problem (A4). Action: fresh RGB image with its own CameraInfo.
16. Vlm part pattern. -> Explained (part = where pictures come from, never raises; library = the questions). Keep;
    document as the pattern for model-backed parts in tue-ros-dev.
17. person_matches sentence unclear. -> person_matches and the attribute path of filter_people are removed (B7);
    the module docstring says plainly who decides (attribute_sources).
18. No garment in people_recognition_verdict. -> The people pipeline has no garment classifier. Action: one constant
    PEOPLE_RECOGNITION_ATTRIBUTES (B6).
19. "as far as the people pipeline can tell" repeated. -> Wording; cleaned with 17.
20. attribute_sources calls robot.vlm.describe? -> Yes: states call robot parts, the normal layering. No action.
21. "(the garment has no source)" unclear. -> Rewrite: "garment is not in sources, so it stays unchecked".
22. Examples in person_attribute_sources, make_sources, judge_attributes docstrings. -> Add.
23. judge_people: before and why. -> Before: filter_people + person_matches (people pipeline, yes/no only). Now one
    Judgement per person (fits + unchecked) for the report and the ranking (Q2). Remove the old path.
24. _not_checked_sentence in find? -> The judging gives the complete unchecked list (it already includes attributes
    without a source); the action only turns it into words, with one shared helper in action_server for every action
    that finds people; fixes B3.

### P4c

25. Why a fact? -> A fact is a post-condition checked after a step (did "please open the dishwasher" work?), with check
    as its judge; answering "is the door open?" would be an action calling robot.vlm.check directly. check and describe
    are tools; the fact is one user of check. No action declares `open` until S. To confirm with the user: keep it.
26. spoken_name: exists elsewhere? -> Several namings exist (find._found_name, hand_over._object_name, the Vlm part's
    subject, anchors). Action: one function in robot_smach_states.util.entity_descriptions (it knows the object list),
    allowlist naming (D3), used by facts, the Vlm part, find and hand_over.
27. _look_at in facts. -> Duplicates LookAtEntity / look_at_segmentation_area. Action: one `look_at_entity(robot,
    entity, timeout) -> bool` in robot_smach_states.perception (shape centre, waits, False without a head or when not
    arrived), used by LookAtEntity and facts (D1, D8).

### P4d

28. The people_recognition change and the duplicated truth (people.yaml vs objects_sdf.yaml). -> Explained (the dummy
    gives a keypoint box so ED keeps a picture). Proposal for one source of truth: the person's look is a property of
    the Gazebo model (a description file next to the model), the world file places the model, and the dummy reads the
    people models' live poses from Gazebo and their look from the model; people.yaml stays only for people without a
    model (tests). Fixes C3 (drift) too.

### Q1-Q4, the user's answers (questions back) and the revised proposals

- Q1 `both`: the user leans to dropping it. -> Proposal: drop `both` (AgreeingSources, parts/combine); one source per
  attribute; a combining source can be added later as one more AttributeSource.
- Q2: what is "confirmed", example of an unchecked person? -> Explained; decision pending.
- Q3: what now, what diff? -> Explained; revised proposal: ED's GetEntityInfo also returns the measurement's box and
  stamp; robot_skills cuts the picture itself with views (as evaluated); a fresh camera frame + projected box when ED
  has no recent picture (furniture). Decision pending.
- Q4: what diff, why? -> With Q1 dropped: a registry name -> source factory; validation by can_judge at start.
  Decision pending.

### Decisions of 2026-12-06 (the user)

- All proposals for comments 1-28 agreed. Q1: drop `both`. Q2 yes: confirmed fits first; after the whole sweep the
  nearest unchecked person when some attribute could be checked, "not found" when nothing at all could be checked.
  Q3 yes, including ED's GetEntityInfo returning the measurement's box and stamp (ed_gui_server_msgs). Q4 yes
  (registry, can_judge at start).
- **Rule (the user): every configurable value lives in the robot's bringup, in YAML; LLM/VLM prompts as .md next to
  them (hero_bringup/parameters/llm/, like task_planner.md).** Code takes values as arguments and fails clearly when
  the file is missing; the evaluation tools read the same files. Comment 5 (prompts) and comment 3 (view settings)
  follow it.
- Comment 10 / #27 (asking everyone is slow): moved to the end of P4f, to discuss first with the user's information on
  how others solve it.
- Comment 14 follow-up: projection reuses ROS image_geometry.PinholeCameraModel (already used by people_recognizer_3d
  and all C++ perception) instead of our own pinhole math; the dummy's person_image_points too.
- Comment 15 follow-up: robot.vlm takes a fresh rectified colour image with its own camera info (HERO:
  rgb/image_rect_color + rgb/camera_info), no depth; project3dToPixel (P matrix) matches the rectified image.
- Not started: implementation waits until the user's follow-up questions are cleared.

---

## P4f work list (proposed 2026-12-06, to confirm by the user)

IDs: U = the user's comments (above), Q = Q1-Q4, A/B/C/D = the reviewers' findings. Each item gets a regression test
that fails without its fix. Commits `[LLM-P4f]` per repo and area; the user's items and the reviewers' fixes in
separate commits where they do not touch the same lines.

### 0. Impact check and regression tests first (before any change, green on the old code)

What P4f changes that other code uses, and who uses it (grepped 2026-12-06):

| Change | Users | Protection |
|---|---|---|
| ED people plugin removes unknown people at the next detection (C1; the 2019 intent, never worked) | FindPeople (2 detections per look), SetPoseFirstFoundPersonToEntity -> UpdateDestEntityPoseWithSrcEntity (needs the person in ED right after the find), CheckSeatEmpty / PeopleInSeatDesignator (counts person entities near a seat; used by no challenge: the receptionist's FindEmptySeat uses CheckVolumeEmpty, i.e. segmentation), guidance operator check, WaitForPersonInFront, entity_from_operator_pose | C++ test of the contract on an ed::WorldModel (unknown people of the last detection stay, earlier ones go, named people stay); the contract in the plugin's and world_model_ed.detect_people's docs; sim check of GPSR find/guide. Decided 2026-12-06: fix it, in its own commit. |
| ed_gui_server_msgs GetEntityInfo response gets the measurement's box and stamp (Q3); fields added, none changed | ed_gui_server (server), robot_skills world_model_ed (vlm_part, challenge_manipulation pdf.py), ed_sensor_integration tools/segment_and_show.cpp | Old fields unchanged (test_world_model_ed, a gui server test for both old and new fields); rebuild every user; ed_gui_server gets branch feature/llm and goes into checkout_llm_branches.sh |
| Perception: a fresh rectified colour image with its own camera info | new method; `get_rgb_depth_caminfo` (15 users) is NOT changed | Its stale-frame-on-timeout behaviour logged in KNOWN_ISSUES for its users |
| One `look_at_entity` (U27) | LookAtEntity (perception.py, test_perception), look_at_segmentation_area (world_model.py, take_out_the_garbage pick_up.py), facts | Characterisation tests of LookAtEntity and look_at_segmentation_area before; their behaviour (LookAtEntity tracks the entity's frame) stays unless the user decides otherwise |
| One entity naming function (U26) | facts, robot.vlm subject, action_server find (`_found_name`) and hand_over (`_object_name`), 9 call sites | test_outcomes' sentences before and after |
| FindPeople ranking and room filter (Q2, B1, B4) | only with `attributes` (GPSR find); other challenges never pass attributes | Their existing tests; a test that FindPeople without attributes is unchanged |
| Removing person_matches and filter_people's attribute path (U17, B7) | tests only | — |

### 1. Configuration and prompts (U3, U5, the bringup rule)

- `hero_bringup/parameters/llm/vlm_describe.md`, `vlm_check.md` (instructions and question templates);
  `vlm.yaml` (view settings: margins, context scale, minimum subject size); image size and JPEG quality in the vlm job
  of `llm_client.yaml` (A15).
- robot_skills loads them (clear error when missing, like action_server.llm.knowledge); vlm_photo_test and llm_measure
  read the same files; CI tests pass their own values.

### 2. The VLM library (U1, U2, U4, U6, U7, U8, U14; A3, A6, A7, A8)

- A region of an image is the ROS standard sensor_msgs/RegionOfInterest everywhere (as perception, people
  recognition, the ED people plugin and robot_skills.util.image_operations use it), not our own views.Box.

- Per tool: `describe.py` (describe, DescribeResult, describe_answer_schema, its reader), `check.py` (check,
  CheckResult, check_answer_schema, its reader), `views.py`, `projection.py`; no `tools.py`, no prompts in Python.
- check takes a closed yes/no question (parameter `question`).
- views: a table of views instead of the if-chain; one `expand_box`; context padded so the subject stays centred;
  a minimum subject size (below it: UNKNOWN); a docstring per view (what, when, what the evaluation measured).
- projection: `image_geometry.PinholeCameraModel` for the projection; ours keeps the corners and the visibility rules;
  an empty rounded box is None (A3).
- describe validates the value lists (A7).

### 3. The robot part robot.vlm (U15, U16, Q3; A1, A2, A4, A5, A8, A9, A10, A11, A12, A13, A14)

- Never raises: the whole of describe and check guarded; Shape() or an empty hull = no box (A1, A2); caller errors
  logged as errors with their own failure text (A8).
- A fresh rectified colour image with its own camera info, stamped after the request, nothing on timeout; topic names
  from the robot's configuration; image size = camera info size checked (A4, U15).
- Q3: ED's GetEntityInfo returns the measurement's box and stamp (ed_gui_server_msgs + gui server); robot.vlm cuts the
  picture itself with views (as evaluated, A10); a fresh frame + projected box when ED has no recent picture
  (furniture, A11).
- Subject named by the shared naming function (A5, U26). `operational` false while the model is unavailable (A9).
- Tests: a moved and rotated camera with the resulting box (A12), every gap of A13; llm_logs emit and level (A14);
  llm_client claude_code gaps (A13).

- **Reuse ED (the user, 2026-12-06): before writing the entity-box path, reuse what ED has and delete our copies.**
  Found so far: ED renders world entities into the camera's view (ed_sensor_integration kinect/renderer.cpp with
  geolib's DepthCamera) for its segmentation, but no service gives an entity's region in an image. Options to decide
  in area 3: keep projecting the shape's corners in Python with image_geometry.PinholeCameraModel (area 2), or an ED
  service that returns the entity's rendered region in the current camera image (exact shape, occlusion), reusing ED's
  renderer. Also reuse ED for the measurement's box and stamp (Q3), and robot_smach_states' look-at and naming (area 5).

### 4. Attribute sources and FindPeople (U9, U17-U24, Q1, Q2, Q4; B1-B8)

- Q1: `both` dropped (AgreeingSources, parts/combine); one source per attribute.
- Q4: a registry name -> source factory; at start every configured attribute is checked with can_judge, values must be
  source names (B5).
- One constant of what the people pipeline judges (B6, U18); person_matches and filter_people's attribute path removed
  (B7, U17, U19); module docstrings say plainly who decides; examples in person_attribute_sources, make_sources,
  judge_attributes (U22); U21 rewritten.
- Q2: confirmed fits first, nearest first; the whole sweep before an unchecked person is taken; "not found" when
  nothing at all could be checked (B1).
- Room and distance filter before asking; one judgement per person per search (B4).
- The judging's complete unchecked list reaches the result; one shared helper in action_server turns it into words for
  every action that finds people (U24, B3).
- Tests of B8.

### 5. Facts (U25, U26, U27; D1, D2, D3, D6, D7, D8, D11)

- `open` as a question ("is the {0} open?"); UNKNOWN unless the entity's box was shown after the look (D1).
- One naming function in robot_smach_states.util.entity_descriptions (type when it is a known name, else the id
  without -N, never a UUID) for facts, robot.vlm, find, hand_over (D2, D3, U26).
- One `look_at_entity(robot, entity, timeout) -> bool` in robot_smach_states.perception (shape centre, waits, False
  without a head or when not arrived), used by facts (D8, U27).
- Effect checks inside a time budget (D6). Tests of D7; CI runs action_server's doctests. Docs fixed (D11).

### 6. ED people plugin (C1, C4, C7, C9)

- setType(person) + addType(unknown_person), with the contract test of 0 (C1).
- A picture only from enough keypoints above people_recognition's probability threshold and a minimum box size, both
  from configuration (C4).
- A warning when a person gets no picture; the stamp in GetEntityInfo (C7, with Q3).
- boxMask and the optical-frame flip into person_image.cpp with gtests (C9).

### 7. Simulated people (U28; C2, C3, C5, C6, C8)

- One source of truth: a person's look in a file next to their Gazebo model, the world places the model, the dummy
  reads the people models' live poses from Gazebo; people.yaml only for people without a model (C3).
- The dummy projects with PinholeCameraModel (U14), checks the vertical field of view, intersects the unclamped box
  with the image, uses the RGB image's size (C2, C6); no picture for `~people` given in the camera frame (C5); lying
  people oriented by a yaw (C8). Tests of C9.

### 8. Test tools (U13a; D4, D5, D9, D10)

- vlm_sim_test: a find is right only when its attributes were checked; failed checks and facts counted as failed;
  unmatched entities counted; a judged `open` case; exit code; the object list from the scenario; FindPeople settings
  from the scenario (D4, D5, D9).
- vlm_photo_test: rejudge without KeyError, every request's exception caught, tests of the full-size scaling (D10).
- The manual model tools renamed so they do not look like CI tests (`*_eval.py`) (U13a).

### 9. Docs and skills

- GLOSSARY (attribute, source, describe, check as a closed question); decisions 37g, 37i, 37k, 37l, 37m, 37q updated;
  P4_REVIEW "P4f as built"; KNOWN_ISSUES (get_rgb_depth_caminfo stale frames for its other users).
- tue-ros-dev: the pattern for model-backed parts (part = where the input comes from, never raises; library = the
  model's questions, evaluated offline).

### 9b. Audit gaps (proposed 2026-12-06 after the audit below; agreed by the user 2026-12-10)

The user (2026-12-10): each item comes from P4_REVIEW / this file's findings and is first validated as a real issue in
the code before it is fixed (the audit is not trusted blindly); every fix validated, with the dev skill (impact list,
regression tests, no duplication). #27: the user brings other teams' papers; until then only 9b. A search that could
check nothing gives the planner the reason `not_possible` (option b). U3, B8.7 and C1-optional: recorded and left (the user,
2026-12-10): U3 in vlm.yaml and llm_model_server.yaml comments, B8.7 in 37k, C1 in 37q and the plugin's comment.

What the audit found open, except what belongs to area 10. Each fix with a test shown to fail without it; shared code
with its impact list and regression tests first (tue-ros-dev).

- Behaviour: the look reports whether it arrived (one look-at-entity returning a bool, used by the facts; U27, D1b);
  robot.vlm's default subject from spoken_name (U26, A5); a corrupt picture or internal error is a failure, not a
  "wrong call" (A8.2); the person picture's margin once, as evaluated, and one JPEG encoding (A10); a minimum for a
  person's picture (keypoints or size; C4b); the dummy clips near corners (C8b); the sim test restores pose, head and
  added entities and checks world = map (D9); search time against the find step limit decided and recorded (B4.3);
  a docstring per view with its evaluation (U7).
- Tests: the missing ones of A12, A13, B8 (2, 4, 6, 10), C9 and D7 (list in the audit below).
- Docs: 37l and P4_REVIEW's P4c section match the code.
- To record and leave unless the user decides otherwise: picture size and JPEG quality with the bringup, not the model
  (U3); make_sources only for people (B8.7); the full RGBD image per person until the next detection (C1 optional).


#### 9b step 1: each item checked against the review and the code (2026-12-10)

- Real, to fix: a corrupt ED picture is logged as "wrong call" (A8.2: imdecode gives None, views raise ValueError);
  check's default subject is "the <etype>" (U26/A5; robot_skills cannot use spoken_name, which is in
  robot_smach_states, a package above it: design choice for the user); the dummy drops corners nearer than 0.1 m, so
  the box of a person within ~0.4 m is too small (C8b); the sim test crashes (IndexError) when no model of the objects
  file is in Gazebo (D9, world = map); 37l says the open fact is judged in simulation (not run yet) and P4_REVIEW's
  P4c section is unmarked (D11); per-view notes with what the evaluation measured are missing (U7).
- Not an issue (evidence): the person picture's margin twice (A10): ED's margin turns the keypoints' box into the
  person's box (the area 6 evaluation used ED's box with its margin: IoU 0.90-0.95 with the expected person boxes),
  so the robot's crop is the evaluated one (expected box + crop margin); the photos are JPEGs too, so both paths decode
  and encode once more. The look's arrival ignored (U27/D1b): the picture is taken after the look with the transform
  at its own stamp, so a look that did not arrive shows the entity where it is, or it is out of view and unknown;
  pinned by a test (D7). The sim test restoring pose, head and entities (D9): every view places the robot and looks
  again, and each step uses only what that view found (segmentation ids, a new detection); nothing carries over.
  Search time against the find step limit (B4.3): the server stops the step at 120 s as `timeout`, an honest
  outcome; the limits are starting values to tune from logs, so this moves to area 10's measurements (#27).
- Moved: C4b (a person from one trusted keypoint gets a 16 px picture) to KNOWN_ISSUES #30, the partly hidden people:
  the minimum needs their photos, not a guess. B8.10 (FindPeople's failed path) to area 10, which changes that path.
- Tests to add (each checked as missing): A12 (stamp, a translated camera); A13 (sub-pixel box, a person by
  super_types, explicit subject, meanings and timeout passed on, a corrupt picture, for_job raising, enlarging a small
  WHOLE/CONTEXT picture, make_picture CONTEXT size, a mostly-outside box at part level, person_attribute_sources from
  the parameter server); B8.2, B8.4, B8.6; C9 (toRgbdImage and "a measurement only with a box", which need the code
  moved into a testable function; a tilted camera; near corners; the K guard); D7 (a failed look gives unknown; room,
  -N and type-first naming; every VLM question has as many {n} as its predicate's arguments). Dropped: A13 "rgb
  without camera_info" (the new API gives both or neither); D7 "off-centre hull" (pins D8b, deferred on purpose).

### 10. Asking everyone is slow (#27, U10), Q2 over the whole sweep, a failed search that could check nothing

To discuss with the user's information on how others solve it, then design.

Also in area 10 (found in the audit): Q2 as agreed, the nearest partly checked person over the whole sweep, not only
the last view's: needs remembering people by their place in the map within a search, the same as #27.

Also in area 10 (found in area 8; the user, 2026-12-06): a person search that could check nothing (the VLM down)
fails, and the find action tells the planner "not found", as if nobody fitted. The search reports what it could not
check, and the find says "I could not check ..." instead. FindPeople has many users (challenges): an impact list of
every user and regression tests pinning what each relies on, green on the old code, before the change.

### 11. Deep validation (expanded 2026-12-06, the user asked for hard simulation tests)

1. CI as GitHub runs it for every changed repo (tue-ci-local), all suites, the gtests, catkin_lint.
2. An independent review of all P4f changes by fresh reviewers, before P4e.
3. The photo evaluation rerun: check with questions, describe with the robot's crop; local Qwen and Claude.
4. Simulation, fresh per run, judged on Gazebo's truth: the VLM scenario with both sources, local and cloud, 3 runs
   each (the fridge open case); failures on purpose (model server stopped mid-search, slow camera, entity out of view
   or behind); typed commands end to end (find by garment, a step with the open effect, hand-over naming); 50+ person
   detections watching ED's entity count and memory (the leak fix); a cancel during an effect check; a challenge that
   searches without attributes (receptionist or serving drinks) and people detection. Area 10a (the user,
   2026-12-11): an inspect right after ED starts (the segmentation models still loading: `perception_failed`, the known
   objects in view kept in ED); the model server stopped during a find by garment (HERO asks at most 2, nearest first;
   nobody says yes: `perception_failed` with the VLM's failure); a find in a room where one place has no such object
   and another cannot be looked at (the per-place result, the sentences, the planner's next plan: only the failed
   place again); a find by clothing colour with the people_recognition source and a world person whose colour
   extractor failed (`failed_properties: [shirt_colors]` in the objects file): HERO asks them. Area 10b: a person seen
   in several looks is judged once and the nearest who might fit over the whole sweep is chosen (PeopleMemory's gate
   against Gazebo's truth); a search that ends at its deadline with time to ask; the time to ask a person
   (seconds_to_ask_a_person) measured.
3b. The photo evaluation with the robot's own person questions (hero_bringup vlm_person_questions.md, 37w): the checks
   of the robot, with several people per photo; then the questions' wording tuned if needed.
5. On the real robot later (pending; collected with every older robot test in LLM_PLANNING_DISCUSSION.md 4.5, to run in
   one session): every new face kept in ED by face auto-enrolment, the possible leak (#32, the user asked
   to list it, 2026-12-11); HERO2's GPU total with the model server at parallel 4, context 65536 (37w), and the time
   per look; the rectified image and its camera info, partly hidden people (#30), latency on HERO2,
   stale frames (#31).

### Progress

- 2026-12-06, step 0 (reviewed by the user, committed): tests pinning the old behaviour, green on the old code:
  robot_smach_states test_world_model.py TestLookAtSegmentationArea (3), test_find_people_sources.py
  TestFindPeopleWithoutAttributes (4, shared setup PeopleInView); action_server test_outcomes.py TestNamesInSentences
  (2). Still in step 0, done at the start of their steps: GetEntityInfo's old fields (step 3: the image cut moves into
  a testable function first) and LookAtEntity (already tested in test_perception.py).
- 2026-12-06, the ED leak fix (C1, its own commit): ed_people_recognition people_in_world.h/.cpp
  (addPerson, removeUnknownPeople), the plugin uses them, gtest test_people_in_world (red on the old typing, green
  now), catkin_lint clean; the package's small library renamed ed_people_recognition_person_image -> _people (it now holds
  both); robot_skills world_model_ed.detect_people docstring states the rule. Reviewed by the user and committed.
- 2026-12-06, area 1 (configuration and prompts; reviewed by the user and committed; revised after the first review:
  no hero_bringup test, names, mock_vlm_config):
  - llm_client: `config.llm_config_file` (a file in <bringup>/parameters/llm, or its override; config_path uses it);
    `prompt_loader.py`: `load_prompt`, `render_prompt` (moved from action_server.llm.knowledge, now SettingsError),
    `prompt_parts` ("## name" parts); test_prompt_loader.py (9, with the moved cases and the doctests).
  - action_server: knowledge.py keeps only the vocabulary; planner.py `INSTRUCTIONS_FILE` and `load_instructions()`
    (used by from_config, llm_measure, llm_smoke_test); the planner test checks that instructions with an unknown
    placeholder are refused; vlm_photo_test and llm_measure load the robot's VLM config and pass it.
  - hero_bringup parameters/llm: vlm_describe.md, vlm_check.md, vlm_views.md (texts byte-identical to the old Python
    ones, checked), vlm.yaml (the view and picture numbers). No test in the bringup (the user: it is configuration;
    load_vlm_config checks the files when the robot loads them).
  - robot_skills: vlm/config.py (VlmConfig, load_vlm_config: every template checked at load), prompts.py fills the
    templates, views.make_picture and describe/check take the config, the part loads it at its first question (a
    missing file -> UNKNOWN with the reason, tested); test_tools/mock_vlm_config.py (mock_vlm_config, a mock for the tests
    of robot_skills and action_server; in src because another package cannot import a package's test folder); module constants for margins,
    sizes, colours and prompts removed.
  - The TDP figure scripts (uncommitted) pass the config.
- 2026-12-06, area 2 (the VLM library; reviewed by the user and committed; robot_skills now declares image_geometry
  and sensor_msgs, which it uses):
  - One module per tool: `describe_tool.py` (describe, DescribeResult, AttributeAnswer, describe_question,
    describe_answer_schema, read_describe_answer) and `check_tool.py` (check, CheckResult, check_question,
    check_answer_schema, read_check_answer); `answers.py` keeps the shared answer values and JSON reading; tools.py and
    prompts.py removed (the module names avoid a module and a function both called describe).
  - check takes a yes-or-no question (U8): vlm_check.md, facts' VLM_QUESTIONS ("is the {0} open?"), Mockbot, the sim
    scenario, llm_measure --question; the photo evaluation's 190 expected checks converted to questions one-to-one
    (~/data/vlm_eval, backup expected_vlm_answers.statements_backup_2026-12-06.yaml; runs from before have no
    "question" and drop out of a re-score).
  - A subject's place is sensor_msgs/RegionOfInterest (views.region builds one), not our own Box.
  - views: a table of the cuts (CROP, CONTEXT) instead of the if-chain; one `cut_around` instead of grow_box and
    scale_box; a cut past the image is padded black so the subject stays in the middle (A6); `too_small` with
    vlm.yaml `min_subject_side: 16` (not measured yet): describe and check answer UNKNOWN without asking (C4); a
    docstring per view (U7).
  - projection: image_geometry.PinholeCameraModel (project3dToPixel, the P matrix); our Camera and camera_from_info
    removed; an empty rounded region is None (A3).
  - describe refuses value lists that are not non-empty lists of words or that list other/unknown (A7).
  - Not done here (their areas): the robot part's picture source and fresh image (3), docs and glossary (9), the
    reruns of the evaluation (11).
- 2026-12-06, area 3 (the robot part; reviewed by the user and committed; after review: GetEntityInfo.WHOLE_IMAGE (-1)
  instead of a large border number):
  - Reuse decided: ROS's camera model and region (area 2); ED's picture, its region and its stamp through ED's own
    get_entity_info (extended, not duplicated). No new ED service for an entity's region in a new image: ED has none,
    and a new one would be new ED code; the Python projection with ROS's camera model stays (ED's renderer would be more
    exact: an option for later).
  - ed_gui_server (new branch feature/llm, in checkout_llm_branches.sh): the picture cut moved into
    measurement_images.{h,cpp} with a gtest pinned on the old behaviour first; then the off-by-one fixed (the last row
    and column were cut off), an empty mask gives no images, and GetEntityInfo answers measurement_image_roi (where the
    entity is in measurement_image_unmasked) and measurement_stamp.
  - robot_skills: perception.get_rgb_image_and_info (rectified colour image + its camera info, taken after the call,
    nothing on a timeout; get_rgb_depth_caminfo and its 15 users unchanged); world_model_ed.get_entity_info takes the
    border; robot.vlm rewritten: describe cuts ED's recent picture (vlm.yaml picture.max_age) with the evaluated views,
    else the current camera image with the projected region (furniture); check uses the current camera image, and a
    question about an entity it cannot show is UNKNOWN (no whole-image fallback, D1); never raises (A1, A2), a wrong
    call logged as an error (A8), not operational while the model is unreachable (A9); tests with a moved and rotated
    camera (A12) and the gaps of A13, two of them shown to catch a broken transform order and a missing guard.
  - llm_logs: a broken record never raises, a level someone set is kept (A14); llm_client: tests of a streamed answer
    (structured output preferred, cut off at max_tokens) (A13).
  - Left for area 5: the subject's name from the shared naming function (A5).
- 2026-12-06, area 4 (attribute sources and FindPeople; reviewed by the user and committed; the user accepted "nothing
  told" over the whole search and the cache moved to #27):
  - attribute_sources: `both` dropped (AgreeingSources, parts, combine; Q1); SOURCES, a registry name -> factory (Q4);
    person_attribute_sources stops at start for a source that cannot judge its attribute (garment:
    people_recognition), a value that is not a word, an unknown name or attribute (B5); examples in every docstring
    (U21, U22). entity_descriptions: PEOPLE_RECOGNITION_ATTRIBUTES, the one list of what the pipeline judges (B6,
    U18); person_matches removed (U17, U19); filter_people keeps only the properties (B7).
  - FindPeople: the search split into _people_in_view (look, distance, properties, room: the room before asking, B4),
    _judged (confirmed / partly checked / whether anything was told) and _found (fewest unchecked, then nearest); Q2:
    a confirmed fit ends the search, someone partly checked only after the whole search and a look there again (the
    earlier detection's people are gone from ED), nothing told of anyone -> failed (B1). Not done: one judgement per
    person per search (B4's second half): with the leak fix every detection gives unknown people new ids, so the same
    person cannot be known again without tracking; moved to #27 with the speed question.
  - action_server: actions/util/unchecked.py (cannot_check_sentence, not_checked_sentence) for every action that finds
    people (U24); find's result has every unchecked attribute, HERO says only what it did not say before (B3).
  - hero_description skills.yaml comment and the perception comment without `both`.
  - Tests: the attribute sources (16, with the VlmSource gaps of B8), FindPeople (Q2, the room, the pass-through of the
    unchecked designator), the people pipeline's verdicts (entity_descriptions), the find sentences; Q2 and B3 shown
    to catch a regression. Docs (GLOSSARY "Attribute source", 37k) follow in area 9.
- 2026-12-06, area 5 (facts; reviewed by the user and committed; Q1-Q3 answered yes; after review: entity_name renamed
  spoken_name, the doors' names added to item S, the dead actions/clear_table.py deleted so action_server uses
  test_tools' doctest runner like the other packages):
  - Reuse: the facts' _look_at deleted, look_at_segmentation_area reused with `height` (default the top, as before;
    the facts look at the middle) and safe for an entity without a shape (it raised); the facts' spoken_name deleted,
    one spoken_name(entity, knowledge) in robot_smach_states.util.entity_descriptions (type, else id, else id without
    -N, each only when the environment knows the name; else None), used by the facts, find and hand_over (U26, U27).
  - "Has a volume" is ed_python's Shape.has_volume, used by robot.vlm and the look-at (it would have been two copies).
  - check_by_vlm: unknown without asking for an entity the world model lacks or cannot name (D1, D3); the question and
    the prompt's subject use the same name (D2, A5); a robot without a head asks without looking (D8); the look and
    the question share the step_limits `effect-check` limit (20 s, overridable; D6), passed by the server's effect
    check through check_fact(timeout).
  - Not done (kept on purpose): the look aims above the entity's origin, not its hull's centre (D8 second half): moving
    it would change UpdateEntityPose and the segmentation looks; ED's furniture origins are their middle.
  - Tests: look_at_segmentation_area height and empty shape (the empty-shape one fails on the old line); spoken_name's
    example (CI runs robot_smach_states' doctests); the facts with the fridge (impuls has no dishwasher), unknown
    entity, unnamed door and segmented object, no head, subject, time limit (D1 and D2 shown to catch a regression);
    test_doctest.py runs every action_server module's examples with test_tools' _TestDocTests (D7).
- 2026-12-06, area 6 (ED people plugin; reviewed by the user and committed; the leak fix C1 was committed earlier):
  - C4 at the source: people_recognizer_3d passes on (body_parts_pose) only the keypoints at or above its own
    probability_threshold (trusted_body_parts), the ones its skeleton uses; the only reader is the ED people plugin. No
    size limit in the plugin: robot.vlm's min_subject_side already refuses a too small picture.
  - C7: the plugin warns when a person gets no picture; an old picture is already handled (area 3: describe uses ED's
    picture only when at most max_age old, from the stamp).
  - C9: boxMask moved into person_image.{h,cpp}; gtests of personImageBox (one keypoint, past the right and bottom
    edge) and boxMask (quarter resolution, full resolution, the corner).
  - The threshold evaluated on the four person photos (vlm-evaluation.md): every keypoint >= 0.66, nothing dropped,
    box IoU 0.90-0.95 with the person boxes; people partly hidden are still to check (KNOWN_ISSUES #30).
  - The optical-frame flip written three times (rgbd_image_buffer twice, the plugin): only duplication, parked by the
    user as KNOWN_ISSUES #29.
- 2026-12-06, area 7 (simulated people; reviewed by the user and committed; Q1 answered yes):
  - One source (U28, C3): people.yaml deleted; the person model's entry in the world's objects_sdf.yaml has
    `person: {posture, tags, shirt_colors}` (the spawner ignores it); the dummy reads the people of the objects file
    (sim_people.people_of_world, launch param world_objects_file in robot_launch_files) and takes each model's pose and
    yaw from Gazebo (/gazebo/get_model_state; the file's place when Gazebo cannot tell); a test can still add people
    without a model on ~world_people. The model "look next to the model" was not possible: person_standing is osrf's.
  - sim_people.person_image_box: ROS's PinholeCameraModel (U14), the footprint turned by the yaw (lying: 1.8 m along,
    0.6 m across; C8), cut to the colour image's size (C6), None when nothing of the person is in it (C2); the dummy
    gives the box's two corners as keypoints; people_in_view checks the vertical field of view too (C2); people in
    the camera frame (~people) get no picture (C5).
  - Tests: sim_people (vertical view, the objects file, lying yaw, cut and none) and the dummy node built without ROS
    (world people, Gazebo's pose and its fallback, people without a model, the picture only for the world's people).
    Not run in simulation yet (area 11).
- 2026-12-06, area 8 (test tools; built, waiting for the user's review):
  - action_server: the manual model tools renamed to `*_eval.py` (vlm_photo_eval, llm_replan_eval, llm_smoke_eval;
    every reference in action_server, hero_bringup prompts' comments, llm_client and llama_server_ros READMEs,
    robot_skills README and llm_logs, the docs, skills, memory and the TDP scripts). vlm_photo_eval: rejudge and send
    share `judge_description` (an attribute not asked is left out: no KeyError), any error of a request is its
    failure, `best_detection` is the one detection matcher (vlm_compare_networks' copy removed);
    vlm_compare_networks no longer stops at its start (SUBJECT_VIEWS moved to robot_skills.vlm in area 2). Tests:
    rejudge of an added attribute and any request error (both red on the old code), full-size box scaling, missed
    subject, every tool shows its help (red on the old compare script).
  - Skill sim-validation vlm_sim_test.py: every answer judged (unchecked finds, negative finds need the person
    detected and described, failed vs declined for checks, unknown facts declined, unmatched objects counted), exit
    code 1, environment and FindPeople settings from the scenario, FindPeople gets the resolved sources; scenario
    impuls: environment, find_settings, the fridge view with `(open fridge)` expected false. A scratch check with
    fakes: 16 cases right (the old script judged 6 of them wrongly). Not run in simulation yet (area 11).
- 2026-12-06, area 8 reviewed by the user and committed. Area 9 (docs and skills; built, waiting for the user's
  review): GLOSSARY (Attribute, Fact with open, Describe's type, Check as a closed question, Attribute source without
  both); LLM_PLANNING_DISCUSSION decisions 37c, 37f, 37g, 37i, 37k, 37l, 37m, 37q, 37s say the design as built, a
  "P4f as built" section, the older as-built sections marked with what P4f changed; KNOWN_ISSUES #31
  (get_rgb_depth_caminfo can return a frame from before the call; its users listed); P4_REVIEW "P4f as built" (areas
  and commits) instead of the proposal; robot_skills README's VLM section to the current API; tue-ros-dev skill: the
  two layers of a model-backed part.

### Audit of 2026-12-06 (two fresh read-only agents, every finding and sub-item against the code)

Most findings are fixed; what is open, to plan with the user:

- **Behaviour still open:** Q2 takes a partly checked person only from the last view where one was seen (not the
  nearest over the whole sweep; nobody at the second look -> failed); the look's arrival is ignored (U27/D1b: no
  look_at_entity -> bool; the projected box is the only guard); robot.vlm's default check subject is "the <etype>", not
  spoken_name (U26/A5); a corrupt ED picture or any internal ValueError is logged as "wrong call" (A8.2); a person's
  picture gets ED's margin (10 %, 8 px) and then the crop's margin again, unlike the evaluation, and is JPEG-encoded twice
  (A10); a one-keypoint person gives a 16 px box that passes min_subject_side 16, no keypoint minimum (C4b); the dummy
  drops corners nearer than 0.1 m instead of clipping them (C8b); the sim test does not restore the robot's pose, head
  and the ED entities it added, nor check that the world matches the map (D9); search_timeout 60 s against the find
  step limit 120 s with Q2's second look, not recorded (B4.3); picture size and JPEG quality are in vlm.yaml, not with
  the model (U3); no per-view docstrings with their evaluation (U7); make_sources only for people (B8.7); the full RGBD
  image kept per person until the next detection (C1, optional).
- **Tests missing:** A12 (tf stamp, a translated camera); A13 (sub-pixel box, super_types person, explicit subject,
  default subject without type, meanings and timeout passed on, corrupt JPEG, for_job raising, enlarging a small
  WHOLE/CONTEXT picture, make_picture CONTEXT size, a mostly-outside box at part level, person_attribute_sources from
  the parameter server); B8.2 (find wires its designator), B8.4, B8.6 (production meanings), B8.10 (failed path); C9
  (toRgbdImage, a measurement only with a box, a tilted camera, near corners, the K guard); D7 (a failed look; room,
  -N and type-first naming; more {n} than arguments; an off-centre hull).
- **Docs:** 37l says the open fact is judged in simulation (not run yet); P4_REVIEW's P4c section still says the old
  naming and points to P4d.
- **Deferred on purpose, recorded:** B4.2 and U10 (#27, area 10), D8b, #29, #30.
- 2026-12-10, area 9b (built, waiting for the user's review; nothing committed): robot.vlm check needs the caller's
  name for an entity (the user chose (a): the part does not name things; Mockbot the same; the sim test names with
  spoken_name); a corrupt ED picture is a failure, not a "wrong call"; facts refuse a VLM fact with another number of
  arguments than its question (_argument_count); the dummy cuts box edges at the near plane (_in_front); the sim test
  stops when Gazebo has none of the scenario's models; per-view numbers in views.py; docs 37l, P4_REVIEW P4c, #30
  (C4b). Tests, each red without its fix or pinning behaviour: robot_skills test_vlm_part (+9), test_vlm (+3),
  test_perception (+1); robot_smach_states spoken_name (+3), sources meanings, room map; action_server facts (+2, one
  test found passing for the wrong reason: a NameError turned into UNKNOWN), find wiring (configuration test);
  people_recognition near person, tilted camera, uncalibrated camera. Suites: no new failures.
  Open: the ED plugin's image conversion duplicates rgbd's ClientROSBase::imageCallback (found in 9b): asked the user
  whether to make one public conversion in rgbd (core library, branch ros1) used by both, before the C9 C++ tests.
- 2026-12-10, 9b C9 with rgbd (the user chose (a); built, waiting for review): rgbd on a new branch feature/llm (in
  checkout_llm_branches.sh). Impact list: ClientROSBase::imageCallback, used by rgbd::ClientROS (rgbd::Client's ROS
  mode) and the ros_to_rgbd nodelet. Pinned first: rgbd test/client_ros_base_gtest.cpp (4 tests: BGR8, 16UC1 mm ->
  32FC1 m, 32FC1 kept, frame/stamp/camera model, a failed conversion leaves no image, nothing before the camera info),
  green on the old code (rostest: a NodeHandle needs a master, as rgbd's other client tests). Then one public
  rgbd::convert(rgb, depth, camera model, Image&) in rgbd/ros/conversions.h, used by imageCallback (same tests green)
  and by the ED people plugin (its own copy and its cv_bridge dependency removed). ed_people_recognition:
  personMeasurement (the measurement only with an image and a box) moved into person_image with 2 gtests; the
  optical-frame flip stays in the plugin (#29, parked). rgbd and the plugin build in the workspace, gtests pass,
  catkin_lint clean.
- 2026-12-10, 9b review questions: sim_people's `_in_front` returned cut points computed at 0.1 m that rounding put just
  under it (39% of random edges), and the caller's depth filter then dropped them. `_in_front` now returns only the
  points in front, with each cut point's depth set to exactly 0.1 m; regression test (fails without the fix).
- 2026-12-10, area 10 step 1 (a failed search that could check nothing): impact list of every FindPeople user.
  Only the find action passes attributes (FindPersonInRoom -> FindFirstPerson -> FindPeople), so only it can meet "could
  not check"; it relies on found/not_found, the found person and the unchecked attributes per found person. All others
  pass no attributes and rely on the outcomes found/failed, the people written only when found, nearest first, the
  look distance, the room, the search ending at the first look with someone: receptionist (introduce_guest, FindPeople),
  restaurant and stickler for the rules x4 (FindFirstPerson), serving drinks get_order x2 (SetPoseFirstFoundPersonTo-
  Entity -> FindFirstPerson), world_model/people.py and FindPeopleInRoom (FindPeople), the example script.
  serving_drinks serve_one_drink uses FindPersonInRoom by name (FindPerson, not FindPeople); challenge_final has its own
  FindPeople class: neither is affected. Regression pins added, green on the old code: robot_smach_states
  test_find_people_sources (the search ends at the first look, a failed search leaves the designator as it was,
  FindFirstPerson nearest and nobody, everyone told and nobody fits stays a plain failure); action_server test_outcomes
  (a person not found: not_found, the message and what HERO says). Not committed.
- 2026-12-11, area 10 design agreed with the user (decisions 37t, 37u, 37v): reason `perception_failed` only from a
  perception module that reports its own failure; ED's segmentation reports its failures in a typed field; per-place
  results in the step outcome for the planner; might-fit people are asked (AskYesNo, at most 2, bringup), never taken on
  a guess; planner rule for a named place not found. Build order: impact lists and pins, message, ED, searches, find,
  prompt.
- 2026-12-11, area 10a built (not committed, waiting for review): `perception_failed` and per-place results (37t, 37u),
  asking who might fit (37v).
  - ED (ed_sensor_integration): the segmentation says when its models are still loading; the update then stops before
    removing the known objects in view (it removed them: a second bug found); Update.srv `error_code` (PERCEPTION_FAILED:
    no camera image, the models; INVALID_REQUEST), `error_msg` unchanged (was a second string `perception_error` until
    the user's review). gtest test_segmentation_pipeline (fails without the change).
  - action_server_msgs: REASON_PERCEPTION_FAILED, SearchedPlace, StepOutcome.searched. action_server: outcomes,
    ActionResult.searched, planner line "searched cabinet not_found, dinner_table perception_failed"; find: per place
    (failed_search_reason: perception_failed > unreachable > not_found), the sentences per place, asking (AskYesNo, robot
    perception.people_to_ask_at_most), `_not_checked_sentence` removed (every such person is asked now).
  - robot_smach_states: SegmentObjects/Inspect optional perception_failure_designator (the ~17 other users pass none);
    navigation.Find outcome perception_failed (its only user is the find action); attribute sources raise
    PerceptionFailed for a failed VLM request, Judgement.failures; FindPeople records no image, a failing people
    detector and VLM failures, writes a PeopleSearchReport (replaces unchecked_attributes_designator, read only by
    find), no longer drops the people who might fit when nothing could be told (the find action asks them).
  - robot_skills: perception.people_to_ask_at_most (skills.yaml, default 0: asks nobody); hero_description: 2.
  - conversation_engine: perception_failed replans. hero_bringup task_planner.md: the reason, `searched`, the rule for
    a named place.
  - Regression pins of step 1 green after the change, except the ones meant to change (stated in the tests). Every new
    rule shown caught by a test (mutation). Not tested with ED running: the updater's early return (area 11, sim:
    inspect right after ED starts).
- 2026-12-11, the user's review of area 10a (10 comments): renamed SEARCH_REASONS / search_reason to
  FAILED_SEARCH_REASONS / failed_search_reason and the list of failed searches in the find action to failed_searches
  (searched_places, the `searched` field and PeopleSearchReport keep their names: they also hold what was found);
  described_person and the gesture wording (SPOKEN_GESTURES) moved from action_server unchecked.py to
  robot_smach_states entity_descriptions, next to PERSON_ATTRIBUTES and spoken_name, with a test that every gesture has
  its wording; the area 10a simulation checks added to area 11. Then, decided by the user:
  - Update.srv: one text `error_msg` and `error_code` (SUCCESS, INVALID_REQUEST, PERCEPTION_FAILED) instead of a second
    string; SegmentObjects writes `error_msg` when the code is PERCEPTION_FAILED. A request error is no perception
    failure (test).
  - The people pipeline's colour extractor no longer swallows its failure (shirt colours empty, so "does not fit"):
    Person2D/Person3D `failed_properties` (["shirt_colors"]), passed on by people_recognizer_3d and the simulated
    detector (a world's person can have it, for area 11), kept by ED's people plugin (its person data moved into
    `personData`, with a gtest of what Python reads), read by ed_python PersonProperties (default [], so older data
    works). robot_smach_states: the verdict is unknown when what it is judged from failed (failed_measurements); the
    people_recognition source raises PerceptionFailed with the verdicts it could still give, so the person is asked
    and the search reports "the people pipeline could not measure shirt_colors". people_recognition_2d got its test
    setup (as people_recognition_3d) and tests of the colour step. Pins green on the old code (ed_python person data,
    a shirt with no colour does not fit); every new rule caught by a test (mutation).
  - Checked: ED's YAML writer writes the list strings raw, so ed_python gets real lists (not a string of a list).
- 2026-12-11, area 10a committed (not pushed): ed_sensor_integration 7de3758, people_recognition ebbdadd,
  ed_people_recognition f60f3e3 (the list helper moved unchanged, after the user asked about reuse), ed_python 87216e8,
  tue_robocup 4328f4b3e, action_server 2f657a0, conversation_engine 2ce9d61, hero_bringup cfa2115, hero_description
  2c2168b. Left in area 10: B8.10 is done by 10a (FindPeople's failed path writes the report: tests
  test_no_camera_image_is_a_perception_failure, test_a_failed_search_leaves_the_found_people_as_they_were); B4.3 (search
  time against the 120 s step limit) is part of #27's measurements; #27 and Q2 wait for the user's papers of other
  teams.
- 2026-12-11, area 10b agreed (decisions 37w, 37x, 37y; research people-search-research.md). Impact list:
  - FindPeople / FindFirstPerson / FindPersonInRoom (37x memory, one detection per look, the choice over the sweep,
    37y deadline): users as in area 10 step 1 above. Without attributes everyone is confirmed, so the challenges keep
    "ends at the first look with someone, nearest first, room, look distance"; one detection per look instead of two
    changes nothing they rely on (the second detection removed the first's unknown people). The deadline is optional
    (no deadline: as before). Pins: TestFindPeopleWithoutAttributes, TestFindFirstPerson (exist).
  - VlmSource (37w checks instead of describe): its only caller is judge_attributes (FindPeople, find action via
    FindPersonInRoom); vlm_sim_test.py and the photo evaluation use robot.vlm directly. robot.vlm.check gets the
    entity's picture from ED like describe (_entity_picture) for people; its other caller, the `open` fact
    (facts.py), keeps the current camera image. Questions per attribute value in HERO's vlm.yaml (config rule).
  - Model server (37w): parallel 2 -> 4, context 32768 -> 65536 (per slot stays 16384): llm_client's planner and VLM
    jobs; GPU total checked on HERO2 in area 11.
  - Action.start(deadline=None) and TaskManager.execute_next_action(deadline=None) (37y): every action; None keeps
    today's behaviour for every script that calls action.start(). The server passes the step's deadline.
  - Find action (37y): the asking reserve, perception.seconds_to_ask_a_person (skills.yaml, default 0 = no reserve).
  - robot_smach_states package.xml: exec_depend python3-scipy (tue-env target exists; image_recognition_analysis
    uses it) for linear_sum_assignment.
  Build order: 10b-1 memory (helper + FindPeople), 10b-2 checks (robot.vlm.check with ED's picture, VlmSource,
  vlm.yaml questions, model server), 10b-3 deadline (server, Action, find, FindPeople, VLM timeouts, report when
  stopped, asking reserve).
- 2026-12-11, area 10b built (not committed, waiting for review): decisions 37w (checks, parallel), 37x (people memory),
  37y (time budget).
  - 10b-1 robot_smach_states: PeopleMemory (people_memory.py, scipy linear_sum_assignment, face label decides);
    FindPeople one detection per look, judges only new people, looks again at the nearest who might fit over the whole
    sweep; tests: each person judged once, the whole sweep (both fail on the old code), memory rules (mutations).
  - 10b-2 checks: robot.vlm.check(recent_picture) and person_questions (vlm.load_person_questions, person_question);
    hero_bringup vlm_person_questions.md; VlmSource one check per attribute in threads, judge_people in threads (tests
    that fail when made sequential); spoken_value shared with described_person; Mockbot answers person questions from
    its descriptions; model server parallel 4, context 65536.
  - 10b-3 deadline: step_limits.robot_time (moved from server), Action.start(deadline) / _time_left, TaskManager and the
    server pass it; AttributeSource.judge(timeout); FindPeople deadline_designator, a stopped search reports; the find
    action's search deadline and asking time check (perception.seconds_to_ask_a_person, HERO 20, Mockbot 20).
  - Suites (known failures only): robot_smach_states 216, robot_skills 80, action_server 218, conversation_engine 38.
- 2026-12-11, the user's review of 10b: (1) time: four places computed time left with two clocks (the server, Action,
  FindPeople, the effect check with time.monotonic) and the find converted between them; now one Deadline in
  robot_skills util/deadline.py used by all (tests test_deadline.py; mutations caught). (2) a check's answer as a truth
  value was in three places (VlmSource.VERDICTS, facts, vlm_photo_eval): now vlm.truth. (3) seconds_to_ask_a_person
  measured in simulation (below).
- 2026-12-11, seconds_to_ask_a_person measured in simulation (impuls, SIM_TRUE_POSE; ROS time; what find's asking does:
  NavigateToWaypoint radius 1.0 looking at the person, the sentence, AskYesNo; script in the session scratchpad):
  | ask | drive (3.3-3.6 m) | speak | listen | total |
  | answered (random answerer) | 79.4 / 46.2 / 33.0 s | 6.8 / 6.7 / 6.6 s | 9.2 / 5.2 / 5.3 s | 95.4 / 58.2 / 45.0 s |
  | no answer | 43.6 / 30.4 s | 6.6 / 6.7 s | 10.0 s (one 19.9 s: a test artifact, the killed answerer) | 70.1 / 47.1 s |
  Without driving an ask is 12-17 s (the long sentence 6.7 s, the answer 5 s or AskYesNo's 10 s timeout); the drive
  dominates: 30-79 s for 3.5 m, the local planner (DWA) discarding all trajectories between the couches several times.
  So 20 s is not enough when HERO drives to each person; decision for the user (asking from where HERO stands, or a
  longer time per person and a longer find step). The drive on the real robot to be measured (area 11).
  Also found: the impuls world has no kitchen_waypoint (FindPersonInRoom drives to <room>_waypoint first): area 11.
- 2026-12-11, the user chose (b): keep driving to each person; seconds_to_ask_a_person 45 (HERO, Mockbot), the find
  step's limit 180 s (step_limits.py). Tests unchanged in outcome (action_server 218, robot_skills 85, known failures).

- 2026-12-11, area 11.2: an independent review of all of P4f by four fresh reviewers (reports in the session
  scratchpad review11/: r1 VLM library and part, r2 person search, r3 action server, r4 perception), every finding
  checked with a probe or step by step. 38 findings, no regression for the challenges (FindPeople without attributes
  unchanged). Triage:
  - Fix (within the agreed decisions): r1 F1 a subject too small is an honest unknown, not a failure; r1 F2 describe
    with a wrong argument raises into the skill; r1 F3 / r2 F3 a request cut short by the search's own deadline is no
    perception failure and does not mark robot.vlm not operational; r1 F6 the subject words ("the person") and r1 F8
    MIN_VISIBLE_PART, TF_TIMEOUT in Python, belong in vlm.yaml; r1 F7 two normalise functions (reuse one); r1 F10
    no test of the part from several threads; r1 F11, F12 docs; r2 F1 the memory's gate unbounded (cap it, 37x: about
    0.5-0.8 m); r2 F2, F4 / r3 F2 a search out of time drops who might fit, and the look again reports one view only
    (37y: the report from the memory; 37v: up to 2 asked); r2 F5 new people judged nearest first; r2 F6 who might fit
    asked nearest first (37v); r2 F7 a copy of VectorStamped.from_framestamped; r3 F1 a cancel while driving to a
    person still asks and listens (past the stop grace); r3 F3 the real-model replan cases for 37t; r3 F6 a person
    confirmed by every source is asked about an attribute no source judges; r3 F7 spoken sentences with raw ids
    (spoken_name); r3 F8 `hmi` not in find's required skills; r3 F9 tests of a stop while asking and of the
    effect-check limit; r3 F10 GLOSSARY reasons; r4 P1 a YOLO/SAM exception is no PERCEPTION_FAILED; r4 P2 a failed
    transform in the people plugin returns success with nobody, after removing the unknown people; r4 P3, P4 tests
    (the updater's early stop and error code; failed_properties through the 3D recognizer); r4 P5 sim_people's own
    pinhole check and a hard-coded field of view; r4 P6 a single-dict objects file; CI: action_server's new doctest
    test imports open_door.py, which needs challenge_storing_groceries, never declared (since 2021).
  - For the user (reasons and wording): r2 F8 / r3 F4 a search or object find out of time: which reason; r3 F5 a room
    with no place to search: which reason; r1 F9 a test of HERO's own VLM files (hero_bringup CI).
  - Noted, not fixed now: r1 F4 the camera wait, tf and ED calls inside robot.vlm not bounded by the deadline (item D);
    r1 F5 in simulation a request's timeout counts wall seconds, the deadline simulated seconds.
- 2026-12-11, area 11 fix round of the review (not committed, waiting for the user's review), decisions 37z:
  - VLM: a subject too small is an honest unknown (reason in the answer's words, no failure); a wrong describe call
    gives unknown with "wrong call"; robot_skills uses robocup_knowledge's `normalize` (the VLM's copy removed);
    vlm.yaml `subjects` (the robot names a person or an object; the part names a person also in check, VlmSource and
    the photo evaluation no longer repeat it), `views.min_visible_part`, `picture.tf_timeout` (were Python constants);
    the dead "the subject" defaults removed (a view of a subject needs its name); `Deadline.timeout()` always at least
    MIN_TIMEOUT (1 s) for every caller; tests: several threads set the part up once (fails without the lock).
  - Person search: PeopleMemory's gate capped (max_gate 0.8 m); a search without a confirmed person reports everyone
    who might fit from the memory, nearest first (37v, 37y), after one look again at the nearest; the report has
    `out_of_time` (37z); new people judged nearest first; who might fit ordered by distance only; the find passes
    no search_timeout of its own (the step's deadline bounds it, 37z); VectorStamped.from_framestamped reused.
  - Find action: a stop while driving to a person asks nobody; who might fit only in what no source can see is not
    asked; a person search out of time, or an object search whose deadline passed between places: `timeout` with
    `searched` and what was not looked at; a room with no place to search: `not_found`, "I know no place in the
    kitchen to look for a coke"; places said by spoken_name (which now also takes a place id); `hmi` required; the
    server keeps `searched` when it stops a step; action_server exec_depends on challenge_storing_groceries (the
    doctest test of P4f imports open_door.py; CI failed on it).
  - Perception: a YOLO/SAM exception is the segmentation's error (PERCEPTION_FAILED); the people plugin looks up the
    camera's transform once, before removing anyone, and fails without removing when it is missing (plugin
    `tf_timeout`, HERO 0.5); sim_people decides "in view" with PinholeCameraModel (the Xtion defaults removed); a
    one-entry objects file is read.
  - Tests: the replan cases of 37t/37u (llm_replan_eval.py: not_found looks once more, not_found twice asks,
    perception_failed looks only where it failed); GLOSSARY reasons. Not unit-tested, honestly: a model that throws
    in the segmentation (needs a failing model), the updater's early stop (covered by simulation T7), the 3D
    recognizer copying failed_properties (robot session).
  - Suites (known failures only): robot_smach_states 220, robot_skills 88, action_server 227, conversation_engine 38,
    people_recognition_2d 3 / 3d 33, ed_python 19; ED gtests pass; black clean; lint: no new problems.
  - Photo evaluation, local Qwen3.5-4B on this laptop (11.3): describe crop 0.87, check 0.95-0.96, the robot's person
    questions 0.88 balanced (pose 1.00, garment 0.90, colour 0.81 with a label artifact, gesture 0.79: left/right);
    4 photos of one person, so an example; photos with several people still needed.
- 2026-12-12, area 11.4 simulation (impuls, SIM_TRUE_POSE, judged on Gazebo's truth; scripts in the session scratchpad
  sim11/):
  - T7 ED right after start: PERCEPTION_FAILED "the segmentation models are still loading", nothing deleted; 1.1 s
    later SUCCESS. Pass.
  - T2 the VLM down (no model server), find by garment: the failure recorded, HERO drove to the one person who might
    fit and asked; no answer; `perception_failed` in 80.5 s (limit 180). Pass; the spoken report said "said no" for
    no answer and read the raw HTTP error out: fixed (below).
  - T4 61 person detections: ED keeps 1 person entity, ED's memory 533-537 MB. Pass (the leak fix holds).
  - T6 a search without a description (as the challenges): found at (12.43, 2.40) = the truth. Pass.
  - T9 colour with the people pipeline and a person whose colour extractor failed (world_people with
    failed_properties): reported as might fit, "the people pipeline could not measure shirt_colors"; the failure
    travels through ED and ed_python. Pass.
  - T10 two people, find by garment (cloud VLM): each person judged once over the sweep (3 and 2 sightings, 1 check
    each); the t-shirt person "does not fit"; the pictureless person asked; 95 s. Pass. One detection failed: the
    image was 11 s old (#31), so the people plugin had no transform; reported now (r4 P2) instead of "nobody".
  - T8 a find in the dining room: per place correct ("I couldn't find a coke at the dinner table and the cabinet. I
    could not get to the bookcase", reason unreachable). The simulated detector labelled the coke cans "apple" (4
    objects, all apples): an honest not found of a detector that is wrong (as #21). A room of 3 places took 159 s of
    the find's 180 s: too little margin for normal operation (37z), for the user.
  - T11 a person find in the kitchen without kitchen_waypoint: FindPersonInRoom drives to the room itself. Pass.
  - T1 the VLM scenario (vlm_sim_test, cloud) x3: 27/29/22 correct. The person finds: run 1 all right; runs 2-3 the
    narrow sweep (look_range +-0.3, 2 looks) saw nobody in some looks (the placed robot's heading varies), and in run 3
    the VLM was shown pictures without the person: the simulated detector used the latest transform for a stale image
    (#31), so the box was off; fixed (no fallback). The "not in view" failures of the dinner table and the closet's
    shelves: HERO's torso is not raised to look at a high or near area (look_at_segmentation_area raises it only for
    AMIGO, by name): for the user. vlm_sim_test.py (skill) updated to the search report.
  - T3 a typed command end to end (conversation engine, Claude planner): "find the person wearing a white t-shirt in
    the kitchen": first look could not confirm (stale-frame picture), asked, no answer, not_found; the planner looked
    once more (37t) and found her. Pass; "found someone at the kitchen" -> "in" fixed.
  - T5 a cancel during an effect check: a unit test (the task ends cancelled, the server takes the next).
  - Fixed after the simulation: who did not answer is said ("of the 2 I asked, 1 said no and 1 did not answer"); a
    short spoken sentence for a perception failure (details in the log and the reason); "in" a room; the simulated
    detector reports nobody without the transform of the image's time. CI: action_server and people_recognition_3d
    needed an undeclared dependency each (challenge_storing_groceries; python_orocos_kdl): declared.
  - Open, for the user: #31 (stale frames of get_rgb_depth_caminfo) now seen twice in simulation; FindPersonInRoom
    turns a failed drive into not_found (before P4f; seen twice); HERO's torso for high and near areas; the find's step
    limit (159 s seen of 180).
  - Fix round 2 (2026-12-12, the user: "yes to 1-4", decision 37za), each with a test shown to fail on the old code:
    (1) #31 fixed at the source (KNOWN_ISSUES #31: every caller checked; `ed.detect_people` and
    `hmi.show_image_from_msg` take a missing frame as nobody / nothing to show); (2) FindPersonInRoom `unreachable`;
    (3) `look_at_segmentation_area` asks the robot's own inspect pose (`move_to_inspect_pose`, the seam Inspect and
    storing groceries' shelves use) at the point it looks at (`segmentation_area_point`, shared with RiseForInspect);
    AMIGO's spindle moved into `Amigo.move_to_inspect_pose`; (4) the find's limit 300 s.
    Found while testing them, fixed the same way: HERO's inspect pose left the arm raised for a later low look at the
    same place (the raised arm filled the fridge picture: "a close-up of rounded white blocky shapes"), and changed
    the arm's own `arm_out_of_way` pose in place (every later arm_out_of_way, e.g. move_to_hmi_pose, raised the arm):
    a low look now lowers a raised arm, the pose is copied (hero_skills tests). A check's subject counts as in view
    also when it fills `min_visible_part` of the image: large furniture seen up close was "not in view" (the dinner
    table at 1.3 m had 50-62% of its box in the image: its checks were flaky; the fridge 48% while it filled 66%).
    "I found a apple": robot_smach_states `with_article` (the a/an rule of described_person, now shared).
  - Simulation after round 2 (cloud VLM):
    T1 vlm_sim_test: people 7/7 finds, 4/4 descriptions (before: 2/7 finds); checks 7 correct, 1 declined (bowl or
    plate on the top shelf: honest), 1 "not in view" (the closet 1.76 m high at 1.1 m: 58% of its box, 50% of the
    image, at the limit: one picture cannot show all of it); fact (open fridge) correct; object descriptions 16
    correct, 1 declined (a banana), 2 "not in view" (the camera fallback, below; not reproduced: 3/3 right after).
    T12 hand-over to the person in a t-shirt: the simulated grasp failed ("I could not pick up the apple"; truth:
    nothing held), then the robot was boxed in at the table ("I could not get to the dinner table"): both honest;
    the person part was tested on its own (T13). T13 find the person in a t-shirt in the kitchen: the VLM said yes
    ("a short-sleeved white t-shirt"), found in 137 s, the person really there; with the local model server not
    running: "part of my perception failed" (correct); boxed in: "I could not get to the kitchen", reason
    unreachable (fix 2), after 292 s of navigation retrying (row D: navigation does not get the step's deadline).
    T8 a coke in the dining room: "I couldn't find a coke at the dinner table": the simulated detector labelled the
    3 cokes there "apple" (the COCO detector has no coke class, LLM_PLANNING_DISCUSSION.md 3.1; P2/P3); the cabinet and bookcase unreachable (boxed in); 78 s.
  - Open, for the user: ED's picture of an object counts for 5 s (`picture.max_age`, set for people who move); a
    look's third object is described after ~6 s with the cloud VLM (later with the local one), so describe falls back
    to the camera image. A per-kind age (objects longer) is a design choice. A tall piece of furniture seen close
    fits no picture: a check about it is unknown; looking at it in parts is a feature for later. Grasping and the
    boxed-in robot in simulation keep the hand-over end to end untested (robot session, §4.5).
  - Round 3 (2026-12-13, the user's answers to the open points):
    (5) `picture.max_age` per kind: person 5 s, object 300 s, `.inf` for always (decision 37zb). (6) Looking at tall
    furniture in parts: the loop over a place's inspect areas exists three times (storing groceries `InspectAreas`,
    cleanup `CleanInspect`, the find's one machine per area), each built from the shared `RiseForInspect` +
    `SegmentObjects`; no generic state, and the fact check looks once. Recorded as item P6 (order of work), to design.
    (4) ed_sensor_integration's CI: locally the TensorRT archive fails to unpack (`Can't create
    'TensorRT-10.16.1.11/lib/stubs'`) on a disk with 26 GB free. Rerun with 39 GB free (after removing my
    unused CI images): build PASSED, tests PASSED (23), the run needed 27 GB at its peak, so the disk
    was the cause. GitHub's CI of feature/llm (2026-11-26) failed after 5 minutes; its log needs a GitHub login.
  - Simulation with the local VLM (Qwen3.5-4B, HERO's settings except gpu_layers auto and 16384 tokens on the
    development laptop's 4 GB RTX 3050: requests 5.6-18.9 s, median 11.8 s, 26 requests):
    T1: people 7/7 finds correct (as with Claude), descriptions 3 of 4 attributes right per person (a white t-shirt
    in shade said gray); checks 5 correct, 2 declined (the fridge from 0.5 m shows only white blocks: honest; a
    cereal box "resembles a coke can"), 2 wrong (a cup on the dinner table: there is none, a coke can taken for one;
    no bowl in the closet: the top shelf's bowl taken for a plate-like shelf item); facts: (open fridge) correct;
    object attributes 22 correct, 3 declined, 2 wrong (a bottle called hair gel). Same behaviour as with Claude
    (every path answered, "unknown" when it cannot tell), lower accuracy on small or ambiguous objects.
    Pick-up then hand-over to the person in a t-shirt (3 runs): found "an apple", the grasp planning failed
    ("grasp precompute goal failed": the apples lie 0.5-0.8 m from the table edge, the base stopped 0.79 m from the
    apple) and knocked coke-4 off the table (KNOWN_ISSUES #17); placed elsewhere the robot was boxed in. Honest
    reports every time; the hand-over itself not reached in simulation (robot session).
    Find the person in a t-shirt in the kitchen, then go to them: found, then the drive was `unreachable`
    ("Navigating to area 'near' of entity ... isn't possible, because it doesn't have a shape"): navigate-to "it"
    used the area 'near', which an ED person does not have. Fixed (decision 37zc): navigate-to drives to within
    0.7 m of a person also when the person is "it" after a find. And the report said "I found someone in the
    kitchen": the find wrote the id "someone" into an unnamed person, so its "a person" and "They told me they are"
    sentences never ran. Fixed: the id stays empty; a person found by checks alone is told as described. After both:
    "I found the person wearing a t-shirt in the kitchen. I successfully navigated." in 128 s, 0.45 m from the person
    (truth). Each fix has a test that failed on the old code.

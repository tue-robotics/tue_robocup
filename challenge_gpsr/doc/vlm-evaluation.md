# VLM evaluation on our photos: describe and check, per model, against today's networks

Measured 2026-12-03 (P4a, [LLM_PLANNING_DISCUSSION.md](LLM_PLANNING_DISCUSSION.md) 5f, decisions 37l-37p). This note
holds the results and what they mean for decisions; [vlm-or-llm.md](vlm-or-llm.md) holds the research behind the
design and points here. A new model or a new photo set is a new run: add its rows and keep the date.

## What was measured

- **Photos.** 18 photos taken in the lab with a phone, scaled to the robot camera's 640 px long side before anything
  sees them:
  - 4 of a person (one person, sitting and standing, waving);
  - 9 of a table with a coke, doritos, a bottle, a toy and red pliers;
  - 3 of a cabinet (open and closed);
  - 2 close-ups (a device in a cabinet, a locker lock).

  The photos and their expected answers (`expected_vlm_answers.yaml`) are in `~/data/vlm_eval`, outside git: they
  show a person, who consented to the paper only.
- **Tasks**, with the vocabularies the robot uses (impuls object list, `PERSON_ATTRIBUTES`):
  - *describe*: 139 attribute answers per view (type, category and colour of objects; gesture, pose, clothing colour
    and garment of people);
  - *check*: 120 statements about a subject per view (58 true, 62 false), and 65 about the whole photo (36 true,
    29 false). Since 2026-12-06 (P4f, U8) they are yes-or-no questions, converted one-to-one, as check takes them.
- **Views** (37j):
  - crop: the box with a 10% margin;
  - context: twice the box;
  - marked: the whole photo with the box drawn on it;
  - whole: the photo, no subject.
- **Boxes.** *Expected* boxes are drawn by us and measure the VLM alone. *Detector* boxes are what the robot would get:
  - objects: YOLO26m at confidence 0.4 through the impuls label map, matched to the expected box by IoU;
  - people: YOLOv8-pose;
  - furniture: the map's box.

  A subject the detector does not find is *missed*.
- **Scores.**
  - describe: the share of attribute answers that are right. "unknown" (declined), missed and failed count as not
    right.
  - check: balanced accuracy, the mean of the share right on true and on false statements, so always answering
    "yes" scores 0.5.
- **Machine.** The models ran on the development laptop (RTX 3050 Laptop, 4 GB, model partly on the CPU, about
  10 tok/s for the 4B), not on HERO: the latencies show the order between models, not HERO's speed. Claude Sonnet
  ran through Claude Code (cloud). One run per model; no repeats.

## Results

### describe: accuracy per view (expected boxes)

| Model | crop | context | marked | Median latency |
|---|---|---|---|---|
| Claude Sonnet (cloud) | **0.97** | **0.97** | **0.97** | 3.2 s |
| Qwen3.5-9B | 0.88 | 0.78 | 0.76 | 15.9 s |
| Qwen3.5-4B | 0.83 | 0.75 | 0.75 | 9.5 s |
| Qwen3-VL-4B | 0.76 | 0.73 | 0.65 | 5.8 s |
| Qwen3.5-0.8B | 0.63 | 0.55 | 0.49 | **1.0 s** |
| Gemma-4-E4B | 0.54 | 0.29 | 0.15 | 8.4 s (37% timed out) |

### check: balanced accuracy per view (expected boxes) and of the whole photo

| Model | crop | context | marked | whole photo | Median latency |
|---|---|---|---|---|---|
| Claude Sonnet (cloud) | **0.99** | **1.00** | **0.98** | **0.99** | 3.0 s |
| Qwen3.5-9B | 0.94 | 0.97 | 0.97 | 0.95 | 7.1 s |
| Qwen3.5-4B | 0.95 | 0.95 | 0.94 | 0.90 | 4.3 s |
| Qwen3-VL-4B | 0.91 | 0.93 | 0.85 | **0.99** | 4.4 s |
| Qwen3.5-0.8B | 0.87 | 0.83 | 0.78 | 0.81 | **0.5 s** |
| Gemma-4-E4B | 0.93 | 0.94 | 0.76 | 0.76 | 6.2 s (37% timed out) |

### Robot resolution against the full photo (Claude Sonnet)

The same run with the photos at their own size (1536 x 2048), as a reference for what the robot camera's resolution
costs:

| | describe crop | context | marked | check crop | context | marked | whole photo |
|---|---|---|---|---|---|---|---|
| Robot resolution (640 px) | 0.97 | 0.97 | 0.97 | 0.99 | 1.00 | 0.98 | 0.99 |
| Full size | 1.00 | 1.00 | 0.99 | 0.99 | 1.00 | 0.99 | 0.98 |

At full size even the edge-on pliers are named. At the robot's resolution, describe loses about 3 points, all of them
on that small, thin object. Check does not change.

### VLMs against today's networks (crop, expected boxes)

The networks are what the robot uses now:
- objects: YOLO26m with the impuls label map gives type and category; `image_recognition_color_extractor` gives
  colour;
- people: the people pipeline (YOLOv8-pose keypoints with `PeopleRecognizer3D`'s rules for gesture and pose, the
  colour extractor on the shirt region); nothing gives the garment.

| Attribute (answers) | Networks | Claude | Qwen3.5-9B | Qwen3.5-4B | Qwen3-VL-4B | Qwen3.5-0.8B | Gemma-4-E4B |
|---|---|---|---|---|---|---|---|
| Object type (41) | 0.00 | 0.95 | 0.85 | 0.71 | 0.73 | 0.44 | 0.27 |
| Object category (41) | 0.22 | 0.95 | 0.80 | 0.78 | 0.49 | 0.37 | 0.44 |
| Object colour (41) | 0.10 | 1.00 | 0.95 | 1.00 | 0.95 | 0.95 | 0.73 |
| Clothing colour (4) | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| Garment (4) | none | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| Pose (4) | 0.50 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 | 1.00 |
| Gesture (4) | 0.00 | 1.00 | 1.00 | 0.50 | 1.00 | 1.00 | 1.00 |

Of the 41 object answers, YOLO left 26 without a detection and declined 11 more (no colour, or a class outside the
label map). The networks' waving rule needs the wrist 0.2 m above the shoulder; in these photos it was about 8 px
above it.

### Qwen3.5-4B with the robot's detector boxes

| | crop | context | marked |
|---|---|---|---|
| describe | 0.39 | 0.33 | 0.34 |
| check (balanced, of the subjects found) | 0.97 | 0.93 | 0.91 |

78 of the 139 attribute answers and 46 of the 120 statements per view were *missed*: YOLO found no box for the
subject, so the VLM was never asked. The VLM's own accuracy on what was found stays as with expected boxes.

### Mistakes that repeat

- **The person's left and right.** The Qwen models answer from the viewer's side:
  - "the person raises their left arm" (true) was answered no 6 times by the 4B and 9 times by the 9B;
  - the 4B describes the waving person as raising_right_arm in 2 of 4 photos.

  Claude made no such mistake. The prompt already says "the person's own left/right" (`PERSON_ATTRIBUTE_MEANINGS`).
- **Thin objects seen from the side.** The pliers seen edge-on (a box of about 60 x 20 px) became a knife (category
  cutlery) for Claude, the 9B and the 4B alike. At full resolution Claude names them, so this is the camera's
  resolution, not the model: moving closer or looking again helps.
- **Unlisted objects.** For objects not in the impuls list (the pliers, the toy), the 4B often declines ("unknown")
  where Claude and the 9B use "other" with words ("red pliers"). Declining is the safe failure.
- **Seeing what is not there.** "There is a cup on the table" (false) was answered yes 3 times by the 4B and once by
  the 9B. The "lean towards success" bias ([vlm-or-llm.md](vlm-or-llm.md) 8) is visible, but small.
- **Gemma 4 E4B writes too much.** Its answers run to about 350 tokens (about 30 s at 12 tok/s), past the job's 30 s
  timeout: 207 of 560 requests failed, spread over the whole run. The 0.8B repeated itself until `max_tokens` (1024)
  twice.

### In simulation, through the robot's code (P4d, 2026-12-03)

`vlm_sim_test.py` (skill `sim-validation`; scenario `vlm_sim_scenarios/impuls.yaml`) places HERO at three viewpoints
in the impuls simulation, then runs the robot's own code:

- ED segments the furniture and `robot.vlm` describes every entity from ED's picture;
- `robot.vlm.check` takes statements about furniture (its projected box) and about the whole image;
- the fact `(open closet)` goes through the fact checker;
- the people pipeline (the dummy recognition, which now gives the person's box) and `robot.vlm.describe` describe the
  person from ED's picture of them;
- FindPeople runs with HERO's attribute sources (all `vlm`).

Truth: the models' types (objects file) and what the saved camera frames show. Model: Claude Sonnet (cloud). The local
model was not run: the development laptop had about 1 GB of memory free next to the simulation.

| What | Result |
|---|---|
| Objects ED segmented (7: 3 apples on the table; apple, banana, cup, "beer" in the closet), type / category / colour | 6 / 6 / 6 of 7 right; the "beer" model, a tall labelled cylinder, was called pringles (a fair reading of what it shows; scored wrong) |
| Checks (8: cans, apple, no cup on the table; a person, no dog in the room; banana, bowl, no coke in the closet) | 8 of 8 |
| The person (pose, gesture, clothing colour, garment), from ED's picture of them | 4 of 4: standing, no gesture, white, t-shirt |
| FindPeople: "in a t-shirt" (found), "in red", "raising the left arm" (not found: the dummy claims both, the model shows neither) | 3 of 3; nothing left unchecked |
| `(open closet)` (shelves without doors: not judged) | true |

What it shows:

- **The whole path works:** the dummy's box, ED's picture of the person, robot.vlm, the attribute sources and
  FindPeople.
- **Since P4f the test judges every answer** (review D4, D5): in this run a find with an unchecked attribute or a
  failed request would still have counted as right; none happened (nothing was left unchecked, no request failed).
  The rerun (P4f area 11) adds a judged `open` case, the closed fridge.
- **The VLM judges what is shown, not what the pipeline reports:** in this run the dummy people recognition claimed a
  raised arm and a red shirt; the VLM saw neither, and FindPeople followed the VLM. Since P4f the person's look for
  the people pipeline is written on the model's own entry in objects_sdf.yaml (KNOWN_ISSUES.md #28), so both sources
  agree.
- **The detector stays the bottleneck:** ED segmented no coke can, no bowl and no bottle, so they were never described
  (the checks about the whole image still saw the cans and the bowl).

### In simulation after P4f (area 11, 2026-12-12 and 2026-12-13)

The same test and scenario, after the fixes of area 11 (37za-37zc: HERO's inspect pose, the in-view rule, the picture
age per kind), once with each model. ED segments a different set of objects in each run, so the object counts differ.
Claude ran before the picture age per kind: its 2 "not in view" were describes that fell back to the camera image.

| What | Claude Sonnet (cloud) | Qwen3.5-4B (local, 4 GB development GPU) |
|---|---|---|
| FindPeople, 7 finds (should find / should not) | 7 of 7 | 7 of 7 |
| The person's 4 attributes | 4 of 4 | 3 of 4 (the white t-shirt in shade: gray) |
| Checks (9) | 7 right, 1 cannot tell (bowl or plate), 1 not in view (the closet close by) | 5 right, 2 cannot tell (the fridge from 0.5 m, a cereal box like a coke can), 2 wrong (a cup on the table: a coke can; no bowl in the closet) |
| `(open fridge)` | right (closed) | right (closed) |
| Object attributes (type, category, colour) | 16 right, 1 cannot tell, 2 not in view | 22 right, 3 cannot tell, 2 wrong (a bottle called hair gel) |
| Time per request | about 2-3 s | 5.6-18.9 s, median 11.8 s (part of the model on the CPU; HERO2 has 16 GB) |

The local model behaves as Claude does (every path answers, "unknown" when it cannot tell, the people right) and makes
more mistakes on small or ambiguous objects. Through the action server with the local model: "find the person in a
t-shirt in the kitchen, then go to them" found her and stopped 0.45 m from her (128 s).

### Which keypoints make a person's picture (P4f, 2026-12-06)

Since P4f the people recognition passes on (body_parts_pose) only the keypoints at or above its own
probability_threshold (people_recognition_3d config.yaml: 0.2), and ED's picture of a person is the box around them.
Checked on the four person photos at the robot's resolution with YOLOv8-pose (the robot's pose network), against the
person boxes of expected_vlm_answers.yaml:

| Photo | Keypoints kept at 0 / 0.2 / 0.5 | Box vs. the person box |
|---|---|---|
| sitting | 17 / 17 / 17 | IoU 0.94, covers 96 % |
| sitting (2) | 17 / 17 / 17 | IoU 0.95, covers 96 % |
| standing | 17 / 17 / 17 | IoU 0.92, covers 95 % |
| standing (2) | 17 / 17 / 17 | IoU 0.90, covers 94 % |

The lowest keypoint probability in these photos is 0.66: the threshold removes nothing, and the box holds the whole
person. These people are fully in view; what the threshold is for (a hidden arm guessed with a low probability) is not
in the photos yet (KNOWN_ISSUES.md #30). A person left with no trusted keypoint gets no picture: robot.vlm answers
unknown and the ED people plugin logs a warning, so a threshold set too high shows.

The robot cuts the person with the crop margin once, on ED's box: ED's margin already turns the keypoints' box into
the person's box (the IoU above), so the robot's crop is the one evaluated on the photos (expected box plus margin).

### The robot's own person questions (P4f area 11, 2026-12-12)

Since 37w the robot asks a yes-or-no check per attribute (hero_bringup `vlm_person_questions.md`), in check's own view
for a subject (the context view). `vlm_photo_eval.py` now asks every labelled person these questions, for every value
of each attribute's list (`person_check`): yes expected where the labels accept the value. Same photos (4 of one
person), expected boxes; development laptop (local) and Claude Code (cloud).

| Model | pose | garment | clothing colour | gesture | all (balanced) | median latency |
|---|---|---|---|---|---|---|
| Qwen3.5-4B (local) | 1.00 | 0.90 | 0.81 | 0.79 | 0.88 | 2.9 s |
| Claude Sonnet (cloud) | 1.00 | 1.00 | 0.75 | 1.00 | 0.92 | 2.7 s |

- The colour's yes questions are a label artifact: the photos accept "blue or black" for a dark navy shirt, so both
  questions expect yes, and both models say yes to one only (no right 36/36 for both).
- The local model's gesture errors are left/right: "raising their right arm" answered yes when the left is raised (as
  the research expected, people-search-research.md part 2).
- The same run, for comparison (describe, crop): Qwen3.5-4B 0.87, Claude 0.91; check (context): 0.96 and 1.00.
- Still needed: photos with several people (the robot asks about each), to measure the questions where it matters.

## What this means for decisions

1. **The detector is the bottleneck, not the VLM.** With the robot's boxes, describe falls from 0.83 to 0.39 because
   YOLO finds about half of the objects (it never finds the coke or the doritos; it calls the pliers scissors). This
   confirms the order of work: stage 1 (P3, YOLOE prompted from the object list) and stage 2 (P2, the gallery) before
   leaning on the VLM.
2. **The VLM beats today's networks** on every object attribute (type, category, colour) and on the garment, which no
   network gives. Clothing colour is equal. For the people attributes the set is 4 photos of one person: enough to
   keep the VLM as a source behind the same interface (P4b), not enough to replace the pose network for gesture.
   Left/right is the Qwen models' weak point, so a left/right gesture should stay with the keypoints until the
   real-robot test says otherwise.
3. **Ask about the crop.**
   - describe: crop is the best view for every local model (0.83 vs 0.75 for the 4B).
   - check: the views are within a few points, so check keeps context as its default (37j), and crop and marked
     remain allowed.
   - Marked is the worst view for the smaller models.
4. **Model on HERO: Qwen3.5-4B stays the choice.**
   - The 9B is better at describe (0.88 vs 0.83) and in its answers for unlisted objects, but at twice the latency
     and about twice the memory. Measure both on HERO with perception running before switching (vlm-or-llm.md 6).
   - Qwen3-VL-4B is the best local model for whole-photo checks (0.99) but weak on category (0.49).
   - The 0.8B is fast enough for checks in a loop (0.5 s, 0.87) but not for describe.
   - Gemma 4 E4B is out unless its answers are capped.
5. **Claude through Claude Code is the reference** (0.97 to 1.00 at about 3 s). It is a candidate cloud backend for
   the `vlm` job while the network is up, with the local model as fallback (`profile: cloud` in llm_client.yaml).

## Limits

- **A small set from one place:** one person, one table and one cabinet, photographed by a phone in one session. Each
  people attribute has 4 answers, so 0.50 is two mistakes.
- **One run per model.** Answers vary between runs; differences of a few points are within that variation.
- **Not HERO's camera or speed.** Photos are scaled to 640 px but come from a phone; latencies are from the
  development laptop. Only Claude was run at full size.
- **We wrote the expected answers.** Unclear statements are left out (`expected: null`). Two are still open: what
  the device in the cabinet is, and whether the lock is locked.

## How to rerun

From `action_server/action_server/scripts`, with the model server running the model to test (the
`llm-model-server` skill, step 5):

```bash
LLM_PROFILE=local python3 vlm_photo_eval.py --workers 2 --label qwen3.5-4b --output runs/qwen3.5-4b.json
LLM_PROFILE=local python3 vlm_photo_eval.py --boxes expected detector --label qwen3.5-4b-robot --output runs/robot.json
LLM_PROFILE=cloud python3 vlm_photo_eval.py --full-size --label claude-full-size --output runs/claude-full.json
python3 vlm_photo_eval.py --report runs/*.json                       # the tables above, judged by the current answers
python3 vlm_compare_networks.py --detect                              # once: the networks' boxes (detections.json)
python3 vlm_compare_networks.py --vlm runs/qwen3.5-4b.json            # the networks against one run
```

`--report` judges earlier runs against `expected_vlm_answers.yaml` as it is now, so a corrected expected answer needs
no new run. Runs from before 2026-12-06 asked statements, which have no `question` and drop out of a re-score; the
statements are kept in `expected_vlm_answers.statements_backup_2026-12-06.yaml` next to it. Set `YOLO_AUTOINSTALL=false` before anything imports ultralytics (the compare script does), or it
installs packages into the venv.

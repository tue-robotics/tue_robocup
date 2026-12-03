# VLM or LLM? Models for perception and planning on HERO, and how they fit options (d) and (f)

Research note, 2026-11-27. It follows [hierarchical-task-planning.md](hierarchical-task-planning.md) (written "HTP" below,
with its options (a) to (f) and its sources cited as HTP [n]) and [LLM_PLANNING_DISCUSSION.md](LLM_PLANNING_DISCUSSION.md)
(the detector label map in section 5, open-vocabulary models in 5b, decisions Q16 to Q23). It does not repeat them.

Conventions are the same as HTP. Text in "quotes" is verbatim. **Inference** marks this note's own reading. Numbers come
from the sources, mostly from the authors, and we have not reproduced any of them. Rulebook quotes are from
RoboCupAtHome/RuleBook master at commit 67bd6ad (2026-11-24).

Questions:

1. Does (f) combined with (d) make sense for us?
2. Should HERO's model be a text LLM or a VLM, and where does a VLM fit?
3. What replaces the closed-set COCO detector?

## Summary

1. **Keep the planner a text LLM, and do not send camera images to it.**
   - EmbodiedBench: GPT-4o on high-level household tasks scored 56.3 with images and 58.0 with text only [1].
   - UniPlan: a VLM that only grounds the scene locally, with a PDDL solver doing the planning, succeeds 82-85.5% of
     the time. An LLM planning directly from the same images succeeds 17.5-40.5% [6].
   - RoboCup@Home: every 2024-2026 team we found except FBOT plans from text and calls a VLM as a tool (section 3).
2. **Add a VLM as a perception and verification service.** Skills use it, and the planner can call it as a tool. Its
   jobs:
   - describe people (garment, the HRI guest description);
   - answer closed questions about the scene (is the door open? which shelf group?);
   - give a second opinion on crops the classifier rejects;
   - act as a second signal when checking whether a step succeeded.

   This is how the 2026 winner Tidyboy, and also RoBorregos, b-it-bots and NimbRo, use VLMs (section 3).
3. **"LLM or VLM" is a question of role, not of model.** Small open models are now multimodal by default. Qwen3.5
   (Feb 2026) is a "Causal Language Model with Vision Encoder", and its authors claim "cross-generational parity with
   Qwen3" on text [33]. One local model on HERO's RTX 4090 Laptop GPU (16 GB) can take text-only planning calls and image calls.
   RoBorregos' current code already does this, with `qwen3.5:4b` in Ollama [21].
4. **Do not make a VLM the object recogniser. Replace COCO YOLO with a three-stage pipeline:**
   1. a high-recall proposer: YOLOE-26 prompted from the object list (5b);
   2. a crop classifier that matches DINOv3/SigLIP 2 embeddings against the official pictures, plus views captured
      while the training objects are on loan. It plugs into ED's existing `ed.classify` hook;
   3. the VLM, only for crops that stage 2 rejects and for attributes.

   When setup time allows, fine-tune a closed-set detector on labels produced by stage 2, as in NimbRo's 2026
   best-paper pipeline [15]. The reasons for this design:
   - at competitions, open-vocabulary prompting "did not generalize to the larger object vocabularies" [15];
   - VLMs "completely fail" on exact product names [14].
5. **(f) + (d): yes, as one DELTA-style design** (DELTA, HTP [9], hands each sub-goal to a PDDL planner).
   - (f) is the frame for every task; Q16 stands.
   - (d) expands only the sub-goals that are world states over known objects and destinations: Pick and Place, and the
     tidy-up problems of the Finals.
   - GPSR stays on (f) without PDDL.
   - In Pick and Place the goal comes mostly from rules over the object list, not from an LLM. The planner's real job
     is to choose and order the goals within 7 minutes (section 5).
6. **A VLM changes none of the options.** It adds two tools and one source of facts:
   - in the action server: `describe` and `check` tools;
   - in (d): the VLM grounds only the predicates geometry cannot measure (door open, shelf group), and may answer
     "unknown";
   - in (f): the VLM is a second signal for a step's outcome, never the only judge. The best VLM failure detector
     reaches 0.77 balanced accuracy and leans towards "success" [10].
7. **Measured on our photos (2026-12-03, [vlm-evaluation.md](vlm-evaluation.md)).**
   - Qwen3.5-4B, on our own boxes: describe 0.83 (crop), check 0.95 balanced. Claude Sonnet: 0.97 and 0.99.
   - Every VLM beat today's networks on object type, category and colour, and gave the garment.
   - With the robot's YOLO boxes, describe falls to 0.39: the detector is the bottleneck (P2, P3 first).

## 1. LLM and VLM: what differs for HERO

### 1.1 Inputs, outputs and costs

| | Text LLM (today's planner) | VLM |
|---|---|---|
| Input | Command, dialogue, object list, ED facts as text | The same, plus images (some models also take video) |
| What it knows of the scene | What perception wrote into ED: entity ids, types, furniture, positions | The pixels in the frame. Nothing outside it, and no ED ids |
| Output | JSON steps or tool calls, checked by `compile_plan` | Text or JSON. Some also give boxes or points in image coordinates: Qwen3-VL as JSON on a 0-1000 grid, Gemma 4 as `box_2d` [34][35] |
| Link to ED | Direct, through names and ids | Indirect. A box or point must be projected to 3D and matched to an entity, or ids drawn on the image ("set-of-marks") |
| Strong at | Decomposition, dialogue, commonsense about objects (where it belongs, heavy, pourable), following a schema | Open-set recognition; visual attributes (colour, garment, open/closed, full/empty); describing people and scenes; judging outcomes |
| Weak at | Anything not in ED | Counting, spatial relations, exact product names, hallucinated objects, answering "success" when unsure (section 2) |
| Extra cost per call | None | About 256-300 tokens per 640×480 image for Qwen3.5, Qwen3-VL and Gemma 3; InternVL3.5 tiles to 3,328 by default. Generating the answer dominates the time: Qwen3-VL-2B on an RTX 4090 takes 48 ms for vision, 35 ms for prefill and 3.1 s for decoding [37] |
| Local on HERO (16 GB, shared with perception) | 4B-9B at 4 bit | Same sizes, plus a vision projector of 0.5-1 GB |

**Inference:** the row that decides is the link to ED. `compile_plan`, ADR-0001 and ADR-0003 all work on names from the
object list and on ED ids. A planner that reads pixels can name things perception never put into ED, and a skill then
has to find them again before it can act on them. So images sent to the planner add a grounding step we do not have
today. Images sent to perception fill gaps we do have: garments, objects missing from the list, door states.

### 1.2 Four jobs, and which model fits each

| Job | Input → output | Fit for HERO | Why |
|---|---|---|---|
| Plan | Command + ED facts → steps or a goal | LLM role (a text-only call) | Section 2; ids stay checkable |
| Recognise | Crop → an object of the list, or "none" | Embedding match or detector first; VLM as fallback | Speed and a closed answer set (sections 3, 4) |
| Describe | Person or scene → attributes or a sentence | VLM | people_recognition has no garment. The HRI Challenge asks to "Visually describe the first guest to the second guest" [41] |
| Verify | View after a skill + a predicate → true / false / unknown | ED or gripper check **and** a VLM; if they disagree, count it as failure | FailBench [10]. NimbRo checks grasps with the gripper encoder and point cloud, not a VLM (section 3) |

## 2. Does the planner need to see?

| Work | Setting | Finding |
|---|---|---|
| EmbodiedBench [1] (2025) | 1,128 simulated tasks, high-level (ALFRED, Habitat) and low-level (navigation, manipulation) | GPT-4o with images vs text only: EB-ALFRED 56.3 vs 58.0, EB-Habitat 59.0 vs 56.0, EB-Navigation 57.7 vs 17.4, EB-Manipulation 28.9 vs 16.2. "high-level tasks show much less dependence on visual input". Of GPT-4o's EB-ALFRED failures, 4% were perception, 55% planning, 41% reasoning |
| Octopus [2] (2024) | OctoGibson | Task completion: GPT-4 with text only 0.43, GPT-4V 0.45 |
| ViLa [3] (2023) | GPT-4V planner on a real robot | 80% vs SayCan 13%. The baseline "recognizes the items (apple, banana, blue plate) but lacks awareness of their spatial relationship" |
| COME-robot [4] (2025) | GPT-4V, closed loop | 13/20 vs 6/20 on mobile tasks. Still "6 falsely detected objects after verification", 3 of which made the task fail |
| ViPlan [5] (2025) | VLM as planner vs VLM as grounder for a symbolic planner | Blocksworld: grounder 46%, planner 9%. Household: planner 34%, grounder 5%; the grounders are "hindered by partial observability". Even for the strongest models, "nextto, open, and reachable remain below 90% accuracy" |
| UniPlan [6] (2026) | Mobile manipulation over a large map with real images; perfect skills assumed; GPT-5.2 | VLM grounds objects and states locally, a PDDL solver plans: 82-85.5% success. LLM as planner 17.5-40.5%, SayPlan 33-49.5%, DELTA at most 26.5%. "the VLM only performs local visual grounding, while global spatial relationships are calibrated deterministically from the map". Without vision: 73.5% vs 85.5% (one setting) |
| VLM-TAMP [7] (2024) | Tasks of 30-50 actions | VLM sub-goals refined by TAMP: 50-100% success, vs 0% when the VLM's action sequences are run directly |
| ViLaIn-TAMP [9] (2025) | VLM writes the PDDL problem, then TAMP | "outperforms a VLM-as-a-planner baseline by 17.5% in mean success rate" |
| Anthropic [8] (2026) | Frontier models controlling robots | With images replaced by text descriptions, older Claude models did better, while Opus 4.6 and 4.7 did "slightly worse" and Gemini dropped more: "raw visual input contains useful information that is lost when the scene is compressed into language" |

**Inference:**

- **HERO's planner works at EB-ALFRED level.** Its steps are find, pick and place, and the skills do the visual work.
  At that level images gave GPT-4o nothing in EmbodiedBench, and its errors were in planning and reasoning, not
  perception.
- **The evidence in favour of images comes from setups where the text side lacked something.** In ViLa it lacked
  spatial relations. In ViPlan the whole symbolic state had to be grounded from images. HERO has ED geometry for
  relations; what it lacks are visual attributes, and those belong in perception (section 4).
- **UniPlan is the pattern for (d) with a VLM:** the VLM grounds locally, the map and geometry give the global
  relations, and a solver plans. ViPlan's household result is the warning: section 5.4.
- **Keep the door open.** Frontier models are getting better at using pixels [8]. `backend.py` already speaks the
  chat API that carries images, so the planner interface can accept optional image parts later. Re-evaluate once local
  models catch up.

## 3. What RoboCup@Home teams do (2024-2026)

Results: Tidyboy won OPL in 2025 (according to its own TDP) and won the merged 2026 league in Incheon. NimbRo won OPL
in 2024 and was second in 2025. Hibikino-Musashi@Home (HMA) won DSPL in 2024 and 2025.

| Team | Object recognition | VLM used for | Planner input | Compute |
|---|---|---|---|---|
| Tidyboy [18][19] | Closed-set YOLOv10L, now YOLO11 | 4-bit InternLM-XComposer2-VL-7B, called through planner actions (`Vision_Ask`, `Search_Person('wearing black t-shirt')`) | Text: fine-tuned Llama3-8B at INT8, "approximately two to three seconds inference time without cloud dependencies" | Jetson AGX Orin; "Our robot does not connect to any cloud services" |
| NimbRo [15][17][19] | Class-agnostic MaskDINO proposals. CLIP, ViT and Theia embeddings label them automatically, a person reviews, and the final MaskDINO is fine-tuned on the result. mmGrounding-DINO for tasks with few classes | "VLMs for scene state analysis", e.g. "estimating the door state of furniture items" | Text (GPT-4o function calling, HTP [33]) | Onboard RTX A4500; RTX 4090 for training |
| HMA [20] | YOLO11 trained on synthetic images of objects scanned with a phone (500,000 images in under 2 h on a CPU). Grounding DINO + NanoSAM as the training-free path, with "Humans ... required to choose and tune the prompt" | None described | Text (LLM over 12 skills) | RTX 4090 laptop |
| RoBorregos [19][21] | Grounding DINO + SAM cut-outs pasted onto backgrounds to train YOLO11, "within a 24-hour timeframe". YOLOE as fallback, "although supervised YOLO models provide higher accuracy". A DINOv2 gallery of 10-30 photos per object in the repo | Moondream for clothing, glasses and hair, and for visual questions in GPSR (about 5 s) | Text (`qwen3.5:4b` in Ollama; Moondream behind a tool) | Jetson AGX Orin 64 GB, all local |
| b-it-bots [22] | Not checked | LLaVA in Ollama with constrained answers: `empty_seat`, `door_state`, `shelf_placement` | Not checked | Not checked |
| SOBITS [19] | Gemini prompted "Detect the following objects: ..." for JSON boxes; MiniCPM-V when offline; a fine-tuned YOLO | Person attributes | Text (Ollama or Gemini) | RTX 5060 |
| Pumas, TRAIL, eR@sers [19] | Crop matching instead of a trained detector: CLIP-style similarity to generated reference images (Pumas), CLIP with only the FC layer trained (TRAIL), DE-ViT few-shot (eR@sers: 39 objects took 10 h, now 8 min) | Not described | Text | Laptop GPUs |
| FBOT [19] | Trying Moondream2 for boxes | Not described | **Images:** SmolAgents with "Gemini or Qwen2.5-VL", given "previous actions and current camera observations as context" | Jetson Orin AGX |

Other competitions:

- **NeurIPS 2023 HomeRobot OVMM.** The winner used Detic with per-class thresholds and a heuristic state machine; there
  was no LLM or VLM planner [23].
- **Amazon Robotics Challenge 2017.** MIT-Princeton matched objects against product images without retraining, with
  77.5% top-1 on novel items: "While other teams used the 30 minutes to collect training data for the new objects and
  re-train models, our unique system did not require any of that" [24].

Memmesheimer (NimbRo) on open-vocabulary detectors: "They work fine with 5 to 10 different classes, but we had issues
distinguishing all 50 classes just by prompting them" [16].

**Inference:**

- No 2025-2026 winner used an open-vocabulary detector or a VLM as its main recogniser for 30-50 objects.
- VLMs appear as tools for describing people and for closed questions about the scene.
- Planners are text LLMs.
- The teams closest to our constraints (pictures supplied, little time) match crops against reference images, either
  to classify directly or to label training data.

## 4. Replacing the closed-set detector

### 4.1 What the 2027 rules ask of perception

The rulebook text, without interpretation:

- **What we get.** Each object has "a picture, an official name, and an Object Category". The listed objects "are
  published and available for testing and training on the first setup day". "Teams may keep at most five training
  objects at a time and for up to one hour" [39].
- **Similar Objects:** "similar enough to one of the listed objects that a person would consider them the same kind
  (e.g., an apple with a different color or a cloth with a different pattern)". **Unknown Objects:** "Any other object
  not in the object list but can be grasped or handled (e.g., Arena decorations)" [39].
- **Requests by attribute:** colour, relative size, relative weight, relative position, and description ("is fragile,
  is a container, can be poured, requires two hands"). "Measurements are estimations and based on common sense" [39].
- **Pick and Place** [40]:
  - "One object category will be treated as trash for this task. Announced during Setup Days."
  - "Objects that do not semantically belong to any of the categories represented on the shelves should put in an
    empty part of the shelf."
  - Score sheet: "Correctly recognize an object" (12 × 10) and "Perceive objects on a shelf and indicate the correct
    placement" (2 × 30).
- **HRI Challenge:** "Visually describe the first guest to the second guest" [41].
- **Picture format.** Past competitions publish one picture per object, as
  `objects/known_objects/<categories>!<category>/<name>.jpeg` (Incheon 2026 [42]).

**Inference:** this gives four needs.

1. Recognise each of 30-40 objects from one picture plus the views captured while the object is on loan.
2. Generalise to the category for Similar Objects.
3. Answer "none of these" for unknown objects and decorations.
4. Answer a few open visual questions: guest description, garment, shelf groups.

Needs 1-3 are classification with a reject option. Only need 4 needs a generative VLM.

### 4.2 The approaches

| Approach | Examples | Uses the official picture | Work on the setup days | Evidence |
|---|---|---|---|---|
| Open vocabulary, text prompt | YOLOE-26, YOLO-World, Grounding DINO / LLMDet, OWLv2, SAM 3 | No | None: prompts come from names and aliases (5b) | YOLOE-26m: LVIS AP 35.4, AP on rare classes 31.1 [25]. Degrades on the full competition vocabulary [15][16]. RoBorregos and HMA keep it only as a fallback |
| Open vocabulary, prompted with a picture from another image | YOLOE-26 `refer_image`, OWLv2 image-guided, T-Rex2 / DINO-X (cloud API only) | Yes | Crop the pictures | YOLOE-26m visual prompt: LVIS AP 35.4 → 33.9 [25]. No study tested exactly one reference image. YOLOE: "Once exported, the model can no longer accept new prompts", so the TensorRT engine has to be rebuilt on the setup day. SAM 3 takes example boxes only inside the image it searches [26] |
| Class-agnostic proposals + embedding matching | SAM or YOLO masks + DINOv3 / SigLIP 2 / CLIP; NIDS-Net, L2G-Det | Yes, plus views captured while the objects are on loan | Capture views (5 objects at a time, 1 h each) and build a gallery in minutes. No training | NIDS-Net (Grounding DINO + SAM + DINOv2): 63.9 AP with 14-25 views per object [28]. L2G-Det (DINOv3 + SAM 2): 76.2 AP with 12 views [29]. Grounding DINO + DINOv2: 51.68 AP vs at most 27.99 for detectors trained on cut-and-paste data [30]. NimbRo: plain cosine matching against 4-5 prototypes per class reached 0.52 mAP (CLIP) on ground-truth masks [15] |
| Fine-tuned closed-set detector | YOLO26 or MaskDINO trained on the announced set | As training data | Labelling and training. NimbRo: 60% of labels automatic, 2-3 min to label about 160 images, MaskDINO trains in 30 min on an RTX 4090 [15] | What the winners use (section 3). It has no "similar" or "unknown" answer |
| VLM classifying each crop | Qwen3.5, Qwen3-VL, Gemma 4, answering a multiple choice from the list | Can put the pictures in the prompt | None | Brands are recognised "with high accuracy", but models "completely fail" on the exact product name [14]. Hallucination and a slow call per crop |

Which embedding to use:

- **DINOv3 is the best general instance matcher.** On ILIAS instance retrieval (mAP@1k with 5M distractors):
  DINOv3-L 31.1, SigLIP2-L 25.3, DINOv2-L 18.5, CLIP-L 12.1 [31].
- **CLIP is better where printed text and brands matter.** On 28 retail classes (Pringles, toothpaste and others):
  CLIP-B/32 91.7, DINOv2 84.0, and an ensemble of the two 92.2 [32].
- **NimbRo's ensemble of trained heads** reached 0.825 mAP on ground-truth masks [15]. With real mask proposals it fell
  to 0.613, and to 0.255 on "complex" scenes. Fully automatic labels trained to 0.634 mAP, against 0.788 with human
  review, and they "regard fully automatic training as a fallback".

### 4.3 Proposed pipeline

```
SegmentObjects (inspect a furniture area)
 └─ ED rgbd plugin (sam_seg_module.cpp)
     stage 1  proposer: YOLOE-26, prompted with object names and aliases (5b) plus generic object words
              → boxes → SpeedSAM masks → 3D clusters → entities; label → label map → vote      (as today, other model)
 └─ ed.classify → object_recognition/recognize   (image_recognition_msgs/Recognize, the existing hook)
     stage 2  masked crop → DINOv3 + SigLIP 2 embeddings → nearest gallery entries
              (official picture + views captured during the loans) → distribution over the object list + "unknown"
              → the same vote
 └─ only when stage 2 is unsure, or a step asks for an attribute
     stage 3  VLM: crop + candidate names (and their pictures) → one name, a category, or "none"; or an attribute value
```

Notes:

- **The hook exists.** In the ed_perception repository, `ed_perception/src/perception_plugin_image_recognition.cpp` crops each entity's mask and calls
  `object_recognition/recognize`. `robot_skills` still has `ed.classify()`. HERO's world model stopped loading the
  plugin when the TensorFlow classifier was retired. `hero_bringup` still has `world_model_learn_objects.yaml` from
  that pipeline's data collection.
- **Stage 1 is judged on recall, stage 2 on identity.** SAM is prompted by the detector's boxes, so an object stage 1
  misses never becomes an entity.
- **Every stage outputs names from the object list.** The label map, the vote, `Find` and ADR-0001 stay as they are.
- **The fine-tune comes later.** Once the gallery exists, stage 2 can label images for a YOLO26 fine-tune, as NimbRo
  does. Stage 1 then becomes the fine-tuned model, and stage 2 stays on as a check and for "unknown".

### 4.4 Where each attribute should come from

| Need | Best source | Avoid |
|---|---|---|
| Name, category | Stages 1 and 2; VLM as fallback | A VLM alone (product names [14]) |
| Similar Objects | Stage 2 at the category level (nearest category, looser threshold), then the VLM | Instance matching alone |
| Colour | VLM on the crop (objects: 0.95-1.00 measured vs 0.10 for the colour extractor, [vlm-evaluation.md](vlm-evaluation.md)); people's clothing: either (both 4 of 4) | |
| Relative size (smallest, largest) | ED entity geometry | A VLM. VSI-Bench object counting: humans 94.3, GPT-4o 46.2 [12] |
| Relative position (left of, rightmost) | ED poses and the robot's viewing direction | A VLM. What'sUp: humans 99% vs 56% for BLIP [13] |
| Relative weight; fragile, container, pourable, needs two hands | New properties in the object list, or LLM commonsense on the object's name | Vision |
| Trash (Pick and Place) | The announced trash category in the object list | Vision |
| Garment, guest description | VLM | |
| Gesture, pose | people_recognition (as now); the VLM as a second source. Measured on 4 photos: VLMs 4 of 4 on pose, networks 2 of 4; left / right is the Qwen models' weak point ([vlm-evaluation.md](vlm-evaluation.md)) | A VLM alone for left / right |
| Dishwasher door or rack open, container open | A closed VLM question, plus geometry where ED can measure it | |
| Shelf groups ("by category or likeliness") | Stages 1 and 2 on the shelf objects give the categories; the LLM picks the group for a new object; the VLM helps when the shelf objects are unknown | |

## 5. (f) + (d) for us

### 5.1 Verdict

Yes, with a clear scope. (f) stays the frame (Q16). (d) is used only for sub-goals that are a world state over known
objects and destinations. That is DELTA's split (HTP [9]): sub-goals on top, a symbolic planner per sub-goal.

### 5.2 Pick and Place under (d)

The score sheet has `timelimit=7` [40]:

| Item | Points | Max count |
|---|---|---|
| Recognise an object | 10 | 12 |
| Pick an object | 50 | 12 |
| Place an object | 40 | 12 |
| Open/close the dishwasher door | 200 | 2 |
| Pull/push the rack | 100 | 2 |
| Open the milk | 400 | 1 |
| Pour | 200 | 2 |
| Perceive a shelf and indicate the placement | 30 | 2 |
| Penalty: dropped or thrown object | -40 | 12 |

**Inference:**

- **The plan's structure is fixed.** HERO has one arm, so every object is a pick followed by a place. What decides the
  score is:
  1. the destination of each object;
  2. which goals to try in 7 minutes, and in which order;
  3. a few hard ordering constraints. Closing the door scores "only ... after at least one item has been placed
     inside", pouring comes after the bowl is placed, and the breakfast area has to stay clear.
- **The destination is mostly rules, not an LLM:**
  - tableware and cutlery → the dishwasher;
  - the trash category → the bin;
  - breakfast items → the table;
  - everything else → the cabinet group of the same category.

  The LLM is needed only for grouping by "likeliness" when no shelf group has the object's category, and for Similar
  and Unknown objects. So this is a perception and knowledge problem, not a planning problem.
- **Choosing goals is an expected-value schedule.** Rank goals by points × chance of success ÷ expected seconds, using
  a table of success rates and durations per skill measured in tests. One door action (200 points) is worth as much as
  two complete pick-place pairs (2 × 100).
- **A classical planner does the ordering constraints well, but it cannot choose goals.** It must reach every goal, so
  dropping goals that do not fit in 7 minutes needs an oversubscription planner, or selection outside the planner.

**Recommendation:**

- Adopt (d)'s interface: the goal is a set of facts (`in(mug_3, dishwasher)`, `on(bowl_1, dining_table)`,
  `closed(dishwasher)`), not a list of steps.
- Start with a deterministic scheduler: greedy by value per second, keeping the ordering constraints, and replanning
  after each outcome.
- Move to Fast Downward with action costs when goals interact more (Finals, or interleaved GPSR moves).

The goal format is the decision; the solver can be swapped.

### 5.3 Finals and GPSR

- **Finals.** Most problems are goal states: floor trash → bin, misplaced objects → their "default location", close
  the dishwasher, laundry basket → next to the washing machine (HTP [52]). They use the same machinery as Pick and
  Place. Two points to note:
  - The rules penalise solving the same problem category twice ("Repeating Problem Category"), so the selector should
    prefer new categories.
  - Person requests and the welcome guest go to the GPSR planner inside (f).
- **GPSR.** A command is one to three sub-goals, centred on people and dialogue. (d) adds nothing, with one exception:
  for the interleaving bonus, when all three commands are object moves, their goals can merge into one (d) problem.
  Otherwise (f) merges the sub-goal lists (HTP).

### 5.4 ViPlan's warning, and how to avoid it

In ViPlan's household domain, a symbolic planner on VLM-grounded predicates solved 5% of tasks. Errors in the facts add
up under partial observability [5]. UniPlan avoids this: the VLM grounds only local facts, and global relations come
from the map [6].

For HERO:

- Spatial predicates (on, in, next to, reachable) come from ED geometry and the furniture map, never from a VLM.
- The VLM answers only state predicates ED cannot measure (door, rack or container open), as closed questions that
  allow "unknown".
- An "unknown" becomes a sensing step in the plan (inspect again from another view), not a guess.
- Facts are grounded again after every step's outcome (the closed loop per sub-goal of (f)). A wrong fact then costs
  one replan, not the task.
- If the current facts make the goal unsolvable, that sub-goal falls back to the LLM planner of (f).

### 5.5 How it fits together

```
command or task start
   │
   ▼
(f) level 1: LLM, text only → sub-goals             ◄── ED facts (entities, types, furniture), dialogue
   │
   ├─ sub-goal is a world state over known objects (Pick and Place, Finals tidy-up)
   │     goal facts ← rules from the object list (+ LLM for "likeliness", + VLM for unknown objects)
   │     initial facts ← ED geometry + closed VLM predicates (open/closed, "unknown" allowed)
   │     (d) scheduler, later PDDL → steps
   │
   └─ any other sub-goal (a GPSR command, a person's request)
         (f) level 2: LLM, text only → flat list of steps
   │
   ▼
validator (compile_plan) → the action server runs the steps
   │
   ▼  after each step: outcome = skill result AND ED/gripper check AND VLM check (`check`)
   ├─ success → next step
   └─ failure + reason + new ED facts → replan this sub-goal (at most k times) → skip
```

### 5.6 What a VLM changes per option

| Option | Role of a VLM | Change to the option |
|---|---|---|
| (a) Sub-goals → flat plans | Labels unknown crops during the inspection before decomposing | None |
| (b) ReAct | A VLM orchestrator looking at images (Gemini Robotics-ER style) *is* this option | Not chosen: latency per step, the network, no ED ids (HTP) |
| (c) Behaviour tree / DSL | VLM questions become condition nodes | None |
| (d) Goal + planner | Grounds state predicates geometry cannot measure; may answer "unknown" | Initial facts get a second source |
| (e) Skeleton + parameters | Answers parameter questions (which shelf, describe the guest) | None |
| (f) Hybrid | Second signal for each step's outcome; `describe` and `check` tools when replanning | A step succeeds only if every check agrees |

## 6. Running it on HERO's RTX 4090 Laptop GPU (16 GB)

Candidates for one local multimodal model that does both jobs:

| Model | 4-bit file size (weights + vision) | Tool calls | Function calling | Licence |
|---|---|---|---|---|
| Qwen3.5-4B | 2.74 + 0.67 GB | Yes | BFCL-V4 50.3 (vendor, thinking mode) [33] | Apache-2.0 |
| Qwen3.5-9B | 5.68 + 0.92 GB | Yes | BFCL-V4 66.1 (vendor) [33] | Apache-2.0 |
| Qwen3-VL-4B | 2.50 + 0.45 GB | Yes | Not found | Apache-2.0 |
| Gemma 4 E4B | 4.59 + 0.56 GB (Q4_0) | Native | τ²-bench 42.2% (vendor) [35] | Apache-2.0 |
| Reference: Qwen3-8B, text only | — | Yes | BFCL V4 42.57 (official leaderboard) [36] | Apache-2.0 |

Vendor scores and leaderboard scores come from different runs and settings and cannot be compared.

- **VRAM (inference).** HERO's GPU is an RTX 4090 Laptop GPU with 16 GB (NVIDIA's specification; the laptop part,
  not the 24 GB desktop card). The 9B model's files are about 6.6 GB before the KV cache, so it is a candidate next to
  YOLO, SAM and the pose model; the 4B model (about 3.4 GB) leaves more room for stage 2 and the KV cache. We found no
  measured 4-bit VRAM figures, so measure on the robot with perception running, as Q23 already says.
- **Latency.** The length of the answer dominates [37]. Perception calls should ask for one label, yes / no /
  unknown, or a short JSON. Turn thinking off: Qwen3.5 models "operate in thinking mode by default" [33].
- **Stage 2 is light.** DINOv3 ViT-B and SigLIP 2 B have 86M parameters each. RoBorregos embeds 8 crops in 209 ms
  with TensorRT on an Orin (code comment, [21]).
- **Serving needs no new protocol.** The planner and the VLM tools reach the model through `llm_client` (OpenAI chat
  completions over plain HTTP, with images); the server is `llama_server_ros` (6.1). The model server is its own
  process, so the Python 3.8 of ROS Noetic does not constrain it.
- **Cloud.** The rules allow cloud services, but robots "must be able to operate safely" without them (HTP [53]). A
  cloud VLM can be stage 3 while the network is up, with the local model as fallback behind the same API. Gemini
  Robotics-ER 2 (vendor numbers: success detection 87.7% on images [11]) and Claude are options.

### 6.1 Serving engine (decided 2026-12-02, LLM_PLANNING_DISCUSSION.md 5e, 36g)

Research of 2026-12-02 for one multimodal model serving the planner and the VLM tools next to perception on the 16 GB
laptop GPU, on Ubuntu 20.04:

| Engine | Our models (Qwen3.5, Qwen3-VL, Gemma 4 with images) | For us |
|---|---|---|
| **llama.cpp `llama-server`** (MIT) | all, vision included [43][44] | **chosen**: JSON-schema output, images, parallel slots, uses exactly the GPU memory it is given; matched vLLM on a desktop 4090 under 32 concurrent requests [45]. Official CUDA binaries need Ubuntu 24.04, so it is built from source [46] |
| vLLM (Apache-2.0) | all, official Qwen3.5 recipes [47] | fallback: same protocol; needs Python >= 3.11 and CUDA 13 (Docker, driver >= 580), preallocates GPU memory [48][49] |
| Ollama (MIT) | Qwen3.5 and Gemma 4 | no: serves Qwen3.5 one request at a time whatever its settings (101.7 s to the first token at 32 concurrent on a 4090) [45] |
| SGLang | Qwen3.5 vision from main / Docker | no small-GPU path [50] |
| TensorRT-LLM / TensorRT Edge-LLM | Edge-LLM lists all three | no Ada / SM 89 wheels; aimed at Hopper, Blackwell, Jetson [51][52] |
| ONNX Runtime GenAI (in process, like sam_onnx_ros) | no evidence of Qwen3.5 or Gemma 4 | no: and batching, caching and constrained output would be rebuilt [53] |
| LMDeploy, ExLlamaV3, MLC-LLM | no Qwen3.5 vision / no Gemma 4 E4B / no Qwen3.5 | no [54][55] |

Findings that shaped the client and the server:

- **Qwen3.5's tool-call parsing has been buggy in every engine** (the model was trained on another tool format) [56][57]:
  the planner asks for JSON-schema output, never native tool calls.
- **Thinking is on by default** in Qwen3.5 [47]: the server runs with `--reasoning off`.
- **Prefix caching on the hybrid Qwen3.5** (most layers recurrent) was reported unreliable in llama.cpp [58] and
  experimental in vLLM [47]. Measured with llama.cpp v1.1.0 and Qwen3.5-0.8B it works for our planner (6.2): keep the
  instructions byte-identical and the varying parts last.
- **The `openai` SDK no longer supports Python 3.8** [59]: `llm_client` speaks plain HTTP with `requests`.

### 6.2 Measured

`action_server/scripts/llm_measure.py` measures each job on its real work (the planner's instructions, schema and a
command; an image question), alone and both together, with the GPU memory of every process (`--output` for a JSON
record). HERO2 with the candidates and perception running is still to be measured.

| Machine, model | Job | Median latency | Tokens in (cached) / out | Notes |
|---|---|---|---|---|
| RTX 3050 Laptop 4 GB, Qwen3.5-0.8B Q4_K_M (stand-in) | planner | 2.02 s alone, 1.68 s with the VLM | 3896 (3892) / 160-270 | prompt 651 ms first, 50 ms cached; about 140 tok/s; server 1.45 GB |
| same | vlm (a simulated camera frame) | 0.45 s alone, 0.69 s with the planner | 347 (343) / 43 | |

Generation dominates: a plan is 300 to 500 tokens, so shorter plans save more than a shorter prompt. A model that
repeats itself is cut off at `max_tokens` (1024 for HERO's local server), which this stand-in did in 4 of 20 planner
requests. (Measured 2026-12-02, 10 rounds, after the end-of-L1 review fixed the tool: before, its planner rows had
sent the VLM's question.)

### 6.3 The VLM on our photos (P4a, 2026-12-03)

[vlm-evaluation.md](vlm-evaluation.md) has the results per model, view and attribute, against today's networks, and
what they mean for decisions. In short:
- Qwen3.5-4B stays HERO's choice: describe 0.83, check 0.95.
- The 9B is better at describe (0.88) but twice as slow.
- Qwen3-VL-4B is best on whole-photo checks.
- The 0.8B is too weak for describe.
- Gemma 4 E4B writes past the timeout.

## 7. Order of work

The order of work is kept in one place, [LLM_PLANNING_DISCUSSION.md](LLM_PLANNING_DISCUSSION.md) section 4. This
note's steps are there as:

- P1: the evaluation set (official pictures, our own objects, the GPSR command table for the planner);
- P2: stage 2, the gallery classifier behind `ed.classify`;
- P3: stage 1, YOLOE-26 prompted from the object list;
- L1 and L2: the local multimodal server, and measuring the planner on it;
- P4: the VLM tools `describe` and `check`, and the stage 3 fallback;
- item 3: honest outcomes, with checks after a step that can later include the VLM;
- item 7: Pick and Place, goal facts and the scheduler;
- P5: the fine-tune path.

## 8. Risks and open questions

- **VLMs lean towards "success".** FailBench reports "a systematic bias toward predicting success under ambiguous
  evidence", which more reasoning does not remove; cropping the relevant region adds 2.4 points [10]. Never let a VLM
  be the only judge, and ask it about crops, not whole frames.
- **One reference picture is little.** No study measured instance detection with exactly one reference. The loan rule
  (5 objects, 1 h) is the chance to capture more views: plan the capture as a procedure for the setup days.
- **Prompts are frozen at export.** YOLOE's TensorRT engine is rebuilt after the object list is published. Time this
  on the robot.
- **VRAM.** YOLO, SAM, pose, stage 2 and a 4B-9B model share 16 GB, and we have no measured numbers.
- **Licences.** YOLOE / Ultralytics is AGPL-3.0; SAM 3 and DINOv3 have their own gated licences. Fine for research
  and competitions; check before redistributing.
- **Simulation-only evidence.** The evidence for VLM grounding plus a planner comes from simulators or emulators.
  UniPlan assumes perfect skills; we found no head-to-head on a real robot.
- **Open: does a 4B model plan GPSR well enough?** RoBorregos uses Qwen3.5-4B, but we have no published scores on
  GPSR commands. Measure it (step 4).

## Sources

1. Yang et al., "EmbodiedBench", arXiv:2502.09560; https://arxiv.org/abs/2502.09560
2. Yang et al., "Octopus: Embodied Vision-Language Programmer from Environmental Feedback", arXiv:2310.08588; https://arxiv.org/abs/2310.08588
3. Hu et al., "Look Before You Leap" (ViLa), arXiv:2311.17842; https://arxiv.org/abs/2311.17842
4. Zhi et al., "COME-robot", arXiv:2404.10220; https://arxiv.org/abs/2404.10220
5. "ViPlan: A Benchmark for Visual Planning with Symbolic Predicates and Vision-Language Models", arXiv:2505.13180; https://arxiv.org/abs/2505.13180
6. "UniPlan: Vision-Language Task Planning for Mobile Manipulation with Unified PDDL Formulation", arXiv:2602.08537; https://arxiv.org/abs/2602.08537
7. Yang et al., "Guiding Long-Horizon Task and Motion Planning with Vision Language Models" (VLM-TAMP), arXiv:2410.02193; https://arxiv.org/abs/2410.02193
8. Anthropic, "How Claude performs on robotics tasks" (2026); https://www.anthropic.com/research/claude-plays-robotics
9. "ViLaIn-TAMP", arXiv:2506.03270; https://arxiv.org/abs/2506.03270
10. "FailBench: How Reliable are VLMs at Judging Robot Task Success?", arXiv:2609.03611; https://arxiv.org/abs/2609.03611
11. Google DeepMind, Gemini Robotics ER 2 model page; https://deepmind.google/models/gemini-robotics/embodied-reasoning/
12. Yang et al., "Thinking in Space" (VSI-Bench), arXiv:2412.14171; https://arxiv.org/abs/2412.14171
13. Kamath et al., "What's 'up' with vision-language models?", arXiv:2310.19785; https://arxiv.org/abs/2310.19785
14. Retail VQA case study, arXiv:2408.15626; https://arxiv.org/abs/2408.15626
15. Tutevych, Memmesheimer et al., "Efficient Image Annotation via Semi-Supervised Object Segmentation with Label Propagation", RoboCup Symposium 2026, Best Paper; https://www.ais.uni-bonn.de/papers/RoboCup_2026_Tutevych.pdf ; code: https://github.com/ais-bonn/label_propagation
16. Robohub, interview with Raphael Memmesheimer (2026); https://robohub.org/competing-in-robocuphome-and-winning-the-2026-best-paper-award-an-interview-with-raphael-memmesheimer/
17. Memmesheimer et al., "Adaptive Domestic Service Robotics through Foundation Models...", GRC 2026 (HTP [35]); https://www.ais.uni-bonn.de/papers/GRC_2026_Memmesheimer_NimbRo_Home.pdf
18. Nasrat et al., "RDMM: Fine-Tuned LLM Models for On-Device Robotic Decision Making" (Tidyboy), arXiv:2501.16899; https://arxiv.org/abs/2501.16899
19. RoboCup@Home 2026 team description papers (Tidyboy, NimbRo, RoBorregos, SOBITS, Pumas, TRAIL, eR@sers, FBOT), linked from https://athome.robocup.org/2026-qualified-teams/
20. Hibikino-Musashi@Home TDPs 2025/2026 (HTP [36][37]); https://arxiv.org/abs/2511.20180 , https://arxiv.org/abs/2611.16297
21. RoBorregos `home2` repository, `docker/hri/scripts/ollama-entrypoint.sh` (default `qwen3.5:4b`); https://github.com/RoBorregos/home2
22. b-it-bots `mas_domestic_robotics`, branch `german_open_2026`; https://github.com/b-it-bots/mas_domestic_robotics
23. UniTeam, HomeRobot OVMM challenge winner, arXiv:2407.06939; https://arxiv.org/abs/2407.06939
24. Zeng et al., MIT-Princeton at the Amazon Robotics Challenge 2017, arXiv:1710.01330; https://arxiv.org/abs/1710.01330
25. Ultralytics YOLOE / YOLOE-26 docs; https://docs.ultralytics.com/models/yoloe ; paper arXiv:2503.07465
26. Meta SAM 3; https://github.com/facebookresearch/sam3 ; arXiv:2511.16719
27. OWLv2 (image-guided detection); https://github.com/google-research/scenic/tree/main/scenic/projects/owl_vit
28. Lu et al., NIDS-Net, arXiv:2405.17859; https://arxiv.org/abs/2405.17859
29. L2G-Det (RSS 2026), arXiv:2603.03577; https://arxiv.org/abs/2603.03577
30. IDOW (instance detection, open world), arXiv:2503.00359; https://arxiv.org/abs/2503.00359
31. ILIAS instance-level retrieval benchmark; https://vrg.fel.cvut.cz/ilias/
32. MIMEX retail classification study, arXiv:2409.14963; https://arxiv.org/abs/2409.14963
33. Qwen3.5-4B model card (Feb 2026); https://huggingface.co/Qwen/Qwen3.5-4B
34. Qwen3-VL technical report, arXiv:2511.21631; https://arxiv.org/abs/2511.21631
35. Gemma 4 model card; https://gemma.ai/models/gemma-4/model-card
36. Berkeley Function Calling Leaderboard V4; https://gorilla.cs.berkeley.edu/leaderboard.html
37. Qwen3-VL latency breakdown on an RTX 4090, arXiv:2605.28115; https://arxiv.org/html/2605.28115
38. llama.cpp multimodal support; https://github.com/ggml-org/llama.cpp/blob/master/docs/multimodal.md
39. RuleBook `pages/general_rules/Scenario.tex` (Objects); https://github.com/RoboCupAtHome/RuleBook/blob/master/pages/general_rules/Scenario.tex
40. RuleBook `tasks/PickAndPlaceChallenge.tex` and `scoresheets/PickAndPlaceChallenge.tex`; https://github.com/RoboCupAtHome/RuleBook/tree/master/scoresheets
41. RuleBook `tasks/HumanRobotInteractionChallenge.tex`; https://github.com/RoboCupAtHome/RuleBook/blob/master/tasks/HumanRobotInteractionChallenge.tex
42. RoboCup 2026 Incheon object pictures; https://github.com/RoboCupAtHome/Incheon2026/tree/main/objects/known_objects
43. llama.cpp, Qwen3.5 support, PR 19468; https://github.com/ggml-org/llama.cpp/pull/19468
44. llama.cpp, Gemma 4 vision, PR 21309, and multimodal docs; https://github.com/ggml-org/llama.cpp/pull/21309 ; https://github.com/ggml-org/llama.cpp/blob/master/docs/multimodal.md
45. "Ollama vs vLLM vs llama.cpp" (RTX 4090 measurements, updated 2026-11-29); https://computingforgeeks.com/ollama-vs-vllm-vs-llama-cpp/
46. llama.cpp releases and release workflow (built in Ubuntu 24.04); https://github.com/ggml-org/llama.cpp/releases ; https://raw.githubusercontent.com/ggml-org/llama.cpp/master/.github/workflows/release.yml
47. vLLM Qwen3.5 recipes; https://docs.vllm.ai/projects/recipes/en/latest/Qwen/Qwen3.5.html ; https://recipes.vllm.ai/Qwen/Qwen3.5-4B.md
48. vLLM GPU installation; https://docs.vllm.ai/en/latest/getting_started/installation/gpu.html ; https://pypi.org/project/vllm/
49. vLLM GPU memory; https://discuss.vllm.ai/t/interpret-process-memory-metrics-available-from-metrics-endpoint/1260
50. SGLang Qwen3.5; https://docs.sglang.io/basic_usage/qwen3_5.html
51. TensorRT-LLM Qwen3.5 deployment guide; https://nvidia.github.io/TensorRT-LLM/latest/deployment-guide/deployment-guide-for-qwen3.5-on-trtllm.html
52. TensorRT Edge-LLM supported models and support matrix; https://nvidia.github.io/TensorRT-Edge-LLM/user_guide/getting_started/supported-models.html ; https://nvidia.github.io/TensorRT-Edge-LLM/0.11.1/user_guide/getting_started/support-matrix.html
53. ONNX Runtime GenAI; https://onnxruntime.ai/docs/genai/
54. LMDeploy supported models; https://lmdeploy.readthedocs.io/en/latest/supported_models/supported_models.html
55. ExLlamaV3; https://github.com/turboderp-org/exllamav3 ; MLC-LLM: https://github.com/mlc-ai/mlc-llm
56. Ollama issue 14493 (Qwen3.5 tool calls); https://github.com/ollama/ollama/issues/14493
57. llama.cpp issue 20198, and "Qwen3.5 tool calling" bug notes; https://github.com/ggml-org/llama.cpp/issues/20198 ; https://allanchan339.github.io/bug-fixes/2026/04/13/Qwen35-tool-calling.html
58. llama.cpp issue 24714 (full prompt re-processing on hybrid models); https://github.com/ggml-org/llama.cpp/issues/24714
59. openai on PyPI (Python requirement); https://pypi.org/project/openai/

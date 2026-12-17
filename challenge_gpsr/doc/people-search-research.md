# Finding a person fast: research for P4f area 10

Research of 2026-12-11 for P4f area 10 (decisions 37w-37y in LLM_PLANNING_DISCUSSION.md): #27 asking the VLM about every person is slow, Q2 the
nearest person who might fit over the whole sweep, B4.3 the search time against the find step's limit. Three research
agents read primary sources (team description papers and code, papers, library source) and our workspace; every claim
cites its source. Times for HERO are estimates unless they say measured: our measurements are from the development
laptop (vlm-evaluation.md), not HERO2. The design decisions that follow from this go into LLM_PLANNING_DISCUSSION.md.

- Part 1: how the top RoboCup@Home teams find a person by description.
- Part 2: the fastest reliable way to judge person attributes for several people.
- Part 3: remembering people across looks, and the time budget (our workspace first, then outside).

## Part 1: how the top RoboCup@Home teams find a person by description
Research date: 2026-12-11. Primary sources only (TDPs, team papers, team code).
Code links are permalinks to the commit that was read.
"Not stated" means the source does not say it. It does not mean the team does not do it.

### Summary table

| Team | How they judge clothing / gesture / pose | Per person or per image | Memory across looks | Latency stated | Main source |
|---|---|---|---|---|---|
| Tidyboy (PNU) | 7B VLM (internlm-xcomposer2-vl-7b, 4-bit) handles the description argument of `Search_Person` | Not stated | Not stated | No VLM latency. Planner LLM 2-3 s on Jetson Orin | [RDMM arXiv 2501.16899 p4](https://arxiv.org/pdf/2501.16899), [TDP 2026 p6](https://drive.google.com/open?id=1qzj42bfF-WDDvHreLRVquIzMOwRaa9Df) |
| NimbRo (Bonn) | YOLOv8 pose + face models; "face- and pose analysis" for guest attributes; depth-based gesture rules | Per person (detector-based) | Yes: tracker fuses camera detections with 2D LiDAR leg tracks + re-ID descriptor | Not stated | [arXiv 2412.14989 p4, p8](https://arxiv.org/pdf/2412.14989), [TDP 2026 p4](https://drive.google.com/file/d/1WJJJlfselpDkCGL2KWF9YWRXI9rz3Nn2/view) |
| RoBorregos (code read) | Moondream2 (2B) for clothing colour; LFM2.5-VL-450M multiple-choice for pose and gesture | **Per person, one crop per request** | Within one search: no. In find-by-name: yes, visited people kept by map position (0.75 m) | Moondream2 not timed in docs; ReID 30-100 ms | [home2 code](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/task_manager/task_manager/subtask_managers/gpsr_tasks.py#L781-L882), [TDP 2026 p5-6](https://drive.google.com/open?id=1J5ykE0HPEXrEA-ywQsCNaChVEBFtjO_-) |
| LAR@Home (code read) | No model: shirt colour = pixel colour on the shoulder-to-shoulder line of YOLO-pose keypoints; pose from estimated height; gestures from keypoints | Per person, computed in the detector loop (cheap) | **Yes: merges people across neck angles by map position (1.0 m), keeps the most centred view** | Not stated | [charmie_ws search_for_person](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_std_functions/charmie_std_functions/task_ros2_and_std_functions.py#L3413-L3556) |
| LASR (code read) | 2025: CLIP ViT-B/32 zero-shot labels on a masked person crop. 2026: gemma3:4b VLM via Ollama on a crop | Per person, nearest first | Not across looks; iterates over waypoints | Their own test note: "~10-30s" per Ollama VLM call | [find_person.py 2025](https://github.com/LASR-at-Home/Base/blob/d55e4468203f4d98d00eccfb5424917414539900/skills/src/lasr_skills/find_person.py), [TDP 2026 p6](https://drive.google.com/file/d/11vwbCbIEMSiyQ4wMM7YF_I1VWYcsP5rh/view) |
| UT Austin Villa | YOLO-pose keypoints for gestures (waving, raising arms, pointing) | Per person | **Yes: BoT-SORT tracks people as 2D positions in the map frame; re-ID model for re-entry** | Not stated | [TDP 2026 p7](https://drive.google.com/open?id=1WZI0MwhByNpnvg9FKF1VJ4sOLVT_R5GW) |
| Hibikino-Musashi | 2025: CSRA multi-label attribute classifier; ESN hand-waving classifier. 2026: OpenPose + StrongSORT | Per person | 2026: StrongSORT tracker (details not stated) | Waving ESN: about 15 s less CPU time than deep models | [arXiv 2511.20180 p4, p9](https://arxiv.org/pdf/2511.20180), [arXiv 2611.16297 p10](https://arxiv.org/pdf/2611.16297) |
| SOBITS / Soka (LLM chaining paper) | Gemini API, or local MiniCPM-V, "for feature extraction (e.g. the person in the red shirt)" | Not stated | Not stated | **30 s search window; "Guide by shirt color" failed by timeout on HSR** | [arXiv 2609.29043 p4-5](https://arxiv.org/pdf/2609.29043), [SOBITS TDP 2026 p4](https://drive.google.com/open?id=1Ti4ZuMhLhcReb_n4r8EmCJj0tC3nxg7_) |
| Inha United | YOLOv8-Pose for gestures; InsightFace identities in a "Memory Bank"; VLM on head camera (model not named) | Not stated | Memory Bank for faces (long-term) | Not stated | [TDP 2026 p2-5](https://drive.google.com/open?id=1H8H4nNZC8EhyrJeS2xZyR5VFpbHw__X4) |
| JSK U-Tokyo (Obinata et al.) | Skeleton model to detect people; then ask "Are you X?" | Per person, by visiting | **Yes: one rotation, register people in the map, then visit each** | Not stated | [arXiv 2308.03357 p3, Fig. 4](https://arxiv.org/pdf/2308.03357) |
| Tinker | ReID (ResNet50) fused with colour histograms and clothing descriptors (for following) | Per person | Yes: ByteTrack + ReID; rotational scan after 10 s lost | Not stated | [TDP 2026 p5](https://drive.google.com/open?id=1h1kamAYI2ucbeYKAhTdqDAREAG9dhIew) |
| FAMBOT, RoboCanes | Nothing about person attributes | - | - | - | TDPs (see below) |

### Per team details

#### Tidyboy (Pusan National University) — RDMM, `Search_Person`

- 2026 TDP. Planner RDMM runs INT8 on a Jetson AGX Orin, "approximately two to three seconds inference time" ([TDP p6, Sec. 3.3](https://drive.google.com/open?id=1qzj42bfF-WDDvHreLRVquIzMOwRaa9Df)).
- The TDP only says RDMM is combined with "YOLO detection and vision-language understanding" ([TDP p7](https://drive.google.com/open?id=1qzj42bfF-WDDvHreLRVquIzMOwRaa9Df)). No person-search details.
- RDMM paper. Actions include `Search Person(name, desc.)`; the description argument "is processed using VLM", the name by YOLO ([arXiv 2501.16899 p3, Table II](https://arxiv.org/pdf/2501.16899)).
- The VLM is "a 4-bit quantized internlm-xcomposer2-vl-7b". Example: `Search_Person('', 'wearing black t-shirt')`, "the second argument is processed by the VLM" ([p4, Sec. III-C-2](https://arxiv.org/pdf/2501.16899)).
- People detection and pose: YOLOv8-pose ([p4, Sec. III-C-3](https://arxiv.org/pdf/2501.16899)).
- Whole stack (VLM, Whisper, TTS, YOLOs, RDMM) needs 30 GB memory; smallest board that runs it is the 32 GB Xavier AGX ([p5, Sec. IV-B-2](https://arxiv.org/pdf/2501.16899)).
- Not stated anywhere: crop vs whole image, per person vs per image, VLM latency, tracking across head turns, how one candidate is picked, timeouts.
- D-RDMM paper: "systematic real-world metrics such as task success rate or response latency were not formally recorded" ([D-RDMM PDF in repo, Sec. IV-C](https://github.com/shadynasrat/Dynamic-RDMM/tree/54647d484e2bee120b921dd88d32b1c8bda1c90b/docs)).
- Code: both repos hold only a project page and PDFs. The D-RDMM roadmap lists "Upload inference code" as not done ([README](https://github.com/shadynasrat/Dynamic-RDMM/blob/54647d484e2bee120b921dd88d32b1c8bda1c90b/README.md), [RDMM repo](https://github.com/shadynasrat/RDMM/tree/013a5d3e1443f942ff3b49cb5c7ab307056fedf0)).

#### NimbRo@Home (Bonn) — OPL winner 2024, best GPSR

- People: YOLOv8 pose + face detection, combined by box overlap; VGGFace embeddings for recognition ([arXiv 2412.14989 p3-4, Sec. 3.2](https://arxiv.org/pdf/2412.14989)).
- Depth per detection lets them "naively recognize gestures such as hand waving, and discard detections of persons outside a specified area" ([p4, Sec. 3.2](https://arxiv.org/pdf/2412.14989)).
- Tracking: 2D detector + re-ID that "continuously collects features of the tracked person". If re-ID fails, "the robot asks the operator to wave" ([p4](https://arxiv.org/pdf/2412.14989)).
- 2026: "we combine tracked legs from 2D LiDAR data and person detections from camera images ... augment the person detections with a person descriptor. This allows us to re-identify persons once their track is lost, e.g. by leaving the robot's FoV" ([TDP 2026 p4, Sec. 3.2](https://drive.google.com/file/d/1WJJJlfselpDkCGL2KWF9YWRXI9rz3Nn2/view)). Same in [GRC 2026 p1-2](https://www.ais.uni-bonn.de/papers/GRC_2026_Memmesheimer_NimbRo_Home.pdf).
- Region markers on the map "constrain person and object search areas" ([arXiv 2412.14989 p3, Sec. 3.1](https://arxiv.org/pdf/2412.14989)).
- Picking among candidates: in EGPSR the robot "identified all waving persons, collected tasks, and executed them sequentially, starting with the closest non-rejected task" ([p9, Sec. 4.2](https://arxiv.org/pdf/2412.14989)).
- Receptionist attributes come from "face- and pose analysis" ([p8](https://arxiv.org/pdf/2412.14989)). VLMs are used for scene state (e.g. door state), not stated for people ([GRC 2026 p2](https://www.ais.uni-bonn.de/papers/GRC_2026_Memmesheimer_NimbRo_Home.pdf)).
- Time: GPSR uses GPT-4o function calling; "we use LLMs to reject commands that ... take a long time to execute, so that moving on to the next task increases the overall score" ([p7, Sec. 3.6](https://arxiv.org/pdf/2412.14989)). Stage 1 tasks are 5 min ([p7](https://arxiv.org/pdf/2412.14989)).
- Not stated: which model judges clothing in GPSR, latency, per-person VLM calls. NimbRo's behaviour code is not public (only research repos under AIS-Bonn).

#### RoBorregos (Monterrey) — code read in full for this task

TDP: "A Vision Language Model (VLM) [Moondream] is queried on cropped person images to infer pose and clothing attributes" ([TDP 2026 p6](https://drive.google.com/open?id=1J5ykE0HPEXrEA-ywQsCNaChVEBFtjO_-)). ReID: YOLO11 + ByteTrack, Swin ReID, several stored views per target, "batched feature extraction ... cropped person images from all current detections processed simultaneously" ([p5](https://drive.google.com/open?id=1J5ykE0HPEXrEA-ywQsCNaChVEBFtjO_-)).

Code (`RoBorregos/home2`, commit 55e0331, 2026-11-27):
- Clothing check is one Moondream2 request **per person crop**: "Reply only with 1 if the person is wearing a {color} {clothing}. Otherwise, reply only with 0." ([gpsr_commands.py L393-L446](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/vision/packages/vision_general/scripts/task_nodes/gpsr_commands.py#L393-L446)).
- Pose and gesture: LFM2.5-VL-450M, "one call per person", multiple choice, answer with one letter ([L66-L80](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/vision/packages/vision_general/scripts/task_nodes/gpsr_commands.py#L66-L80), [L708-L750](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/vision/packages/vision_general/scripts/task_nodes/gpsr_commands.py#L708-L750)). Keypoints only decide left vs right, and are the fallback.
- What is sent: the server crops the frame to the box and sends the JPEG crop ([vlm_node.py L134-L190](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/vision/packages/vlm_run/scripts/vlm_node.py#L134-L190)).
- People are first filtered to the robot's current room polygon ([gpsr_commands.py `_filter_people`](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/vision/packages/vision_general/scripts/task_nodes/gpsr_commands.py#L576)).
- Search loop: continuous camera sweep -65°..+65°, checked every 0.1 s; stop at the first look with a match; else rotate the base 90° and sweep again, up to 4 rounds ([gpsr_tasks.py L36-L51, L713-L731, L781-L882](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/task_manager/task_manager/subtask_managers/gpsr_tasks.py#L781-L882)).
- Choice among matches: nearest matched person ([`_approach_found_person` L753](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/task_manager/task_manager/subtask_managers/gpsr_tasks.py#L753)).
- **They ask the person to confirm**: "Is this the person you were looking for?" If "no", they rotate and keep searching. Code comment: "Confirm instead of assuming: the match could be someone else with the same attribute" (L854).
- Memory: the attribute search keeps nothing between sweeps. The name search does: visited people stored by map position (radius 0.75 m) and, as backup, by face, "so the same person is never questioned twice" ([L885-L1000](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/task_manager/task_manager/subtask_managers/gpsr_tasks.py#L885-L1000)). Points are put in the map frame "while the camera still holds the scan pose" ([L1010-L1042](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/task_manager/task_manager/subtask_managers/gpsr_tasks.py#L1010-L1042)).
- Time limits: each crop query waits at most 15 s ([L698](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/vision/packages/vision_general/scripts/task_nodes/gpsr_commands.py#L698)); service calls have `TIMEOUT = 8.0` ([vision_tasks.py L81](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/task_manager/task_manager/subtask_managers/vision_tasks.py#L81)). No overall search deadline was found; the bound is 4 rounds.
- Latency notes: Moondream2 needs 4-5 GB VRAM fp32; no per-query time given. ReID extraction 30-100 ms ([resource_consumption_26.md L30-L32](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/docs/resource_consumption_26.md)).
- Side note: their LLM server is also Qwen3.5-4B via llama.cpp on Jetson ([same doc L84](https://github.com/RoBorregos/home2/blob/55e0331915471f68e6a129bada0c001d8c4d8c59/docs/resource_consumption_26.md)).

#### LAR@Home (Minho) — code read

TDP: YOLO Pose for people and position; custom tuning for raised arms ([TDP 2026 p6, Sec. 3.7](https://drive.google.com/file/d/1wVJOeyEUoGX38BU-PUQ6eygsO7QhKyv4/view)). A VLM is only "being studied" for objects ([p7, Sec. 3.10](https://drive.google.com/file/d/1wVJOeyEUoGX38BU-PUQ6eygsO7QhKyv4/view)). GPSR planning uses two GPT-4o calls.

Code (`SparkRibeiro21/charmie_ws`, commit 461577d, 2026-11-04):
- Detector: YOLOv8-pose with `track(..., persist=True, tracker="bytetrack.yaml")`; the person index is the track id ([yolo_pose.py L548](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_yolo_pose/charmie_yolo_pose/yolo_pose.py#L548)).
- Shirt colour: pixel colour along the line between the two shoulder keypoints, named via HSV. Pants: hip-to-knee line. Comment: "almost instantaneous and don't need a model" ([L707-L710](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_yolo_pose/charmie_yolo_pose/yolo_pose.py#L707-L710), [L1310-L1350](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_yolo_pose/charmie_yolo_pose/yolo_pose.py#L1310-L1350)). Age, gender, ethnicity use small face models and only run when asked.
- `search_for_person(tetas, time_in_each_frame=2.0, time_wait_neck_move_pre_each_frame=1.0, ...)`: for each neck angle, wait 1 s, collect detections for 2 s ([L3413-L3470](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_std_functions/charmie_std_functions/task_ros2_and_std_functions.py#L3413-L3470)).
- **Memory across looks**: after the sweep, people from all angles are merged. Two detections closer than `MIN_DIST = 1.0` m in the map frame are "the same person"; the one nearer the image centre is kept ([L3478-L3540](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_std_functions/charmie_std_functions/task_ros2_and_std_functions.py#L3478-L3540)).
- GPSR: three neck angles `[-60, 0, 60]`. After the sweep, keep people in the current room. Pose from height (sitting 1.3-1.7 m, standing ≥1.7 m, lying <0.8 m, head tilted down). Pointing from keypoints. Clothing: `p.shirt_color == task_parameter` ([L4567-L4790](https://github.com/SparkRibeiro21/charmie_ws/blob/461577d6534c96a1832341fe789f2d83eb2e6ecb/src/charmie_std_functions/charmie_std_functions/task_ros2_and_std_functions.py#L4567-L4790)).
- Choice among matches: the last match in the list wins (no nearest or confidence rule). No confirmation question.
- Observation: in this commit the `clothing` branch is indented inside the `name` branch (L4753), so it seems unreachable as written.
- Time: fixed 3 s per angle (1 s settle + 2 s collect). No search timeout.

#### LASR (King's College London) — code read

- TDP 2026: CLIP "in a visual question answering (VQA) context", e.g. "whether a person in an image is wearing glasses"; re-ID by DeepFace face embeddings ([TDP p6](https://drive.google.com/file/d/11vwbCbIEMSiyQ4wMM7YF_I1VWYcsP5rh/view)).
- 2025 code (`gpsr-robocup-2025` branch, commit d55e446): `FindPerson` drives through waypoints (shortest path order). At each one: YOLO11n-seg 3D detection inside the room polygon, crop each person with a mask, sort nearest first, test one person at a time ([find_person.py](https://github.com/LASR-at-Home/Base/blob/d55e4468203f4d98d00eccfb5424917414539900/skills/src/lasr_skills/find_person.py#L385-L455)).
- Clothing test: CLIP ViT-B/32 picks the best text label for the masked crop ([detect_clothing.py](https://github.com/LASR-at-Home/Base/blob/d55e4468203f4d98d00eccfb5424917414539900/skills/src/lasr_skills/detect_clothing.py), [clip_utils.py L21](https://github.com/LASR-at-Home/Base/blob/d55e4468203f4d98d00eccfb5424917414539900/common/vision/lasr_vision_clip/src/lasr_vision_clip/clip_utils.py#L21)). Observation: the label list holds only the asked colour and garment (singular/plural), so as written it seems the check cannot say "no".
- First match: approach. For names: approach, then ask "Are you X?".
- Memory: none across waypoints. Time: none; the iterator ends with "failed" after the last waypoint.
- 2026 code (`ros2` branch, commit 9c101bb): clothes → detect people, take the **most confident** person, look at them, crop, ask the VLM (`gemma3:4b` via Ollama) for attributes, compare `shirt_color` ([dispatch_skill.py L359-L392, L475-L480](https://github.com/LASR-at-Home/Base/blob/9c101bbc8e9ec20ce9831d65f2a12c8a03ffcd26/tasks/GPSR/GPSR/states/dispatch_skill.py#L359-L392)). Fallback: "please step in front of me", wait 3 s, take any face. Their test script says "Ollama inference may take ~10-30s" ([test_vlm_service.py L132](https://github.com/LASR-at-Home/Base/blob/9c101bbc8e9ec20ce9831d65f2a12c8a03ffcd26/common/vision/lasr_vlm/lasr_vlm/test_vlm_service.py#L132)). A TODO asks for a "search in area which scans and rotates" (L415).

#### UT Austin Villa@Home

- "Instead of tracking the detected persons' bounding boxes in the image frame, we estimate and track their 2D positions in the map frame" with BoT-SORT ([TDP 2026 p7, Sec. 2.6](https://drive.google.com/open?id=1WZI0MwhByNpnvg9FKF1VJ4sOLVT_R5GW)).
- YOLO-pose keypoints for waving, raising arms, pointing. Re-ID model "for when a person leaves the robot's view for some time and re-enters" ([p7](https://drive.google.com/open?id=1WZI0MwhByNpnvg9FKF1VJ4sOLVT_R5GW)).
- 2025: "offline vision language models for adaptive Human-Robot-Interaction" ([p2](https://drive.google.com/open?id=1WZI0MwhByNpnvg9FKF1VJ4sOLVT_R5GW)). Model, input and latency are not stated.
- GPSR parsing with GPT-4o into a JSON schema; a state machine is built per task type ([p4, Sec. 2.3](https://drive.google.com/open?id=1WZI0MwhByNpnvg9FKF1VJ4sOLVT_R5GW)).
- Note: marked as declined on the 2026 qualified-teams page. No public code found.

#### Hibikino-Musashi@Home (Kyutech, HSR)

- 2025 software list: "Human detection: OpenPose", "Attribute recognition: CSRA" (residual-attention multi-label classifier) ([arXiv 2511.20180 p9, App. 1](https://arxiv.org/pdf/2511.20180)).
- Hand waving: ESN on normalised skeleton + fingertip crop; "equivalent accuracy while reducing the CPU processing time by approximately 15 s" ([p4, Sec. 2.3](https://arxiv.org/pdf/2511.20180)). 2026 runs it on an FPGA ([arXiv 2611.16297 p5-6, Sec. 3](https://arxiv.org/pdf/2611.16297)).
- 2026 list: "Human detection: OpenPose and StrongSORT" ([arXiv 2611.16297 p10](https://arxiv.org/pdf/2611.16297)). No more detail.
- GPSR: GPT-4o picks from 12 skills (find_obj, grasp, move, ...) ([2511.20180 p5, Sec. 3](https://arxiv.org/pdf/2511.20180)). Person search not described.
- Their public `gpsr_pkg` is from 2017 and was not used.

#### SOBITS / Soka University — "LLM Chaining" paper (arXiv 2609.29043)

- Real HSR runs: "person detection and gesture recognition run on a parallel YOLO11n-pose branch" ([p4, Sec. IV-B-1](https://arxiv.org/pdf/2609.29043)).
- Failure: "the target person remained within the camera field of view for the whole trial, yet feature-based identification did not converge within the 30 s search window and the task was abandoned" ([p4, Fig. 7b](https://arxiv.org/pdf/2609.29043)). Table III: "Guide by shirt color ... Recognition Timeout" ([p5](https://arxiv.org/pdf/2609.29043)).
- They suggest that "an empty detection or expired search window could prompt the Action Generator to try another sub-location rather than terminate the task" ([p5](https://arxiv.org/pdf/2609.29043)).
- The paper does not name the feature model. The SOBITS TDP 2026 says Gemini (cloud) or MiniCPM-V (local) "are also used for feature extraction (e.g., identifying 'the person in the red shirt')" ([TDP p4, Sec. 4.1](https://drive.google.com/open?id=1Ti4ZuMhLhcReb_n4r8EmCJj0tC3nxg7_)). Per person vs per image is not stated.

#### Inha United

- Head camera "serves visual perception modules and the Vision-Language Model (VLM) for task execution" ([TDP 2026 p2](https://drive.google.com/open?id=1H8H4nNZC8EhyrJeS2xZyR5VFpbHw__X4)). The VLM is not named.
- Identities stored in a "Memory Bank" with InsightFace; YOLOv8-Pose "interpreted as gesture cues" ([p5, Sec. 2.4](https://drive.google.com/open?id=1H8H4nNZC8EhyrJeS2xZyR5VFpbHw__X4)). Gemma 3 for language.
- LLM output becomes a behavior tree with `Fallback(IsVisible?(G), Search(G))` and retry nodes ([p6, Fig. 4](https://drive.google.com/open?id=1H8H4nNZC8EhyrJeS2xZyR5VFpbHw__X4)).
- Code: their gesture repo uses skeleton classifiers (MLP for sitting/standing/lying, TCN for waving/hands-up/pointing) ([Posture-Gesture-Recognition README](https://github.com/inha-united-athome/Posture-Gesture-Recognition/blob/bf33c81ca153ed9d9659f7eb459f99e929d26676/README.md)).

#### JSK, University of Tokyo (Obinata et al., arXiv 2308.03357) — close academic work

- Find a person: "the robot first rotates in place to recognize people. If the recognized person exists on the map, i.e., in the field, he/she is added to the list of people to be visited. Then, the robot visits each registered person" and asks "Are you Mary?" ([p3, Fig. 4](https://arxiv.org/pdf/2308.03357)).
- This is the "sweep first, register in the map, then decide" pattern.

#### Other 2026 TDPs with something relevant

- Tinker: YOLO11-seg + ByteTrack; ReID (ResNet50) fused with "LAB/HSV color histograms and clothing descriptors"; anchors updated only on high-confidence matches; "If the target is lost for over 10 s, the robot ... performs a rotational scan, and re-identifies the user" ([TDP p5, Sec. 3.3](https://drive.google.com/open?id=1h1kamAYI2ucbeYKAhTdqDAREAG9dhIew)). This is for following.
- PyLoT: "the VLM assesses object relevance and selects camera angles ... a gain toward long-unobserved directions drives simultaneous search" ([TDP p7](https://drive.google.com/open?id=1isxHj1zn8ZasCkN2UhCIP-mrum9OK0CN)). Objects, not people.
- rUNSWeep+: re-ID keeps face/head features per one of "8 defined viewpoints" ([TDP p2](https://drive.google.com/file/d/146xafS-UN9s3D2kP9Dzw7_D4_2-XYKqj/view)).
- FBOT: Moondream2 on the whole frame returns boxes for a described object ([TDP p4-5](https://drive.google.com/open?id=1hSRVdKyajLkGcLWqaH8x-eK6uHhj2ef2)). Their `fbot_vision` code uses it for objects only.
- FAMBOT: Gemini 2.0 Flash for commands; OpenVINO OpenPose for gestures and "stable person tracking" ([TDP p1, p5](https://drive.google.com/open?id=1oVrFjVvr9C-WbCs-G5AtTVTpGgd9MSvP)). Nothing on person attributes.
- RoboCanes-VISAGE: Ollama + Whisper and "elements from other tasks" for GPSR ([TDP p7, Sec. 5.4](https://drive.google.com/file/d/1MhzLV47bTrrCRUcfN2tH5bbwKdITJsa2/view)). Nothing on person attributes.

#### General technique (not a team)

- Set-of-Mark prompting overlays marks (numbers, boxes, masks) on one image so a VLM can answer about many regions in one request ([arXiv 2310.11441, abstract](https://arxiv.org/abs/2310.11441)). No @Home team above says it uses this for people.

### Not readable / not found

- All Google Drive TDPs downloaded and parsed fine.
- [Dynamic-RDMM page](https://shadynasrat.github.io/Dynamic-RDMM): readable, but has nothing on person search, VLM input or latency.
- RDMM and Dynamic-RDMM GitHub repos: readable, but contain no inference code (roadmap item open). So Tidyboy's `Search_Person` code could not be checked.
- NimbRo: no public behaviour or person-search code found under AIS-Bonn.
- UT Austin Villa, Tidyboy, Hibikino-Musashi (current), Inha (search logic): no public person-search code found.
- The Tidyboy 2026 TDP and the NimbRo 2026 TDP do not describe how a person is judged by clothing.
- The Soka LLM-chaining paper does not name the feature model or its latency.

### What this means for our three problems (own reading, not a source claim)

1. Speed. No team that publishes code asks a big VLM about everyone. RoBorregos asks small VLMs (Moondream2 2B, LFM2.5-VL 450M) per crop with a one-token answer (1/0 or a letter). LAR uses no model for colour. LASR 2025 used CLIP. Nobody publishes a batched or marked-image VLM request for people.
2. Memory. The common pattern is map-frame positions: LAR merges by 1.0 m after the sweep; RoBorregos remembers visited people by 0.75 m; UT Austin tracks in the map frame with BoT-SORT; JSK registers people during one rotation, then visits them. NimbRo, Tinker and RoBorregos add appearance re-ID.
3. Time. Bounds are counts (4 rounds, 3 angles x 3 s, waypoints), plus per-call timeouts (8 s, 15 s). The Soka paper shows a 30 s window ending in "timeout" for a shirt-colour search. RoBorregos and JSK confirm by asking the person, which also handles false matches.

## Part 2: the fastest reliable way to judge person attributes
Research for HERO (Toyota HSR, RTX 4090 Laptop GPU, llama.cpp `llama-server`, Qwen3.5-4B Q4_K_M + F16 projector).
Date: 2026-12-11. Read-only on the repos.

How to read this note:
- **Measured** means someone ran it and reported the number. It says who measured it and on what hardware.
- **Claimed** means a vendor or an abstract states it without a reproducible table that we read.
- **Estimate** means our own arithmetic. Every estimate is labelled. None was measured on HERO.
- "Our evaluation" is `tue_robocup/challenge_gpsr/doc/vlm-evaluation.md` (development laptop, RTX 3050 Laptop 4 GB,
  model partly on the CPU, about 10 tok/s for the 4B). The person part of that set is small: 4 photos of one person.

### 0. The baseline and how the HERO estimates are made

**What we measured (development laptop, not HERO).**
- Qwen3.5-4B describe: median 9.5 s, accuracy 0.83 (crop), 0.75 (marked).
- Qwen3.5-4B check: median 4.3 s, balanced accuracy 0.95 (crop), 0.94 (marked), 0.90 (whole photo).
- Qwen3.5-0.8B check: 0.5 s, 0.87. Qwen3-VL-4B describe: 5.8 s, 0.76. Claude Sonnet (cloud): about 3 s, 0.97-0.99.
- Source: `challenge_gpsr/doc/vlm-evaluation.md`, tables "describe" and "check".

**HERO's GPU.**
- The RTX 4090 Laptop GPU has 16 GB GDDR6 on a 256-bit bus at 576 GB/s
  ([TechSpot review](https://www.techspot.com/review/2624-nvidia-geforce-rtx-4090-laptop-gpu),
  [Notebookcheck](https://www.notebookcheck.net/NVIDIA-GeForce-RTX-4090-Laptop-GPU-Benchmarks-and-Specs.675091.0.html)).
  The desktop RTX 4090 has 1008 GB/s.
- Measured by the llama.cpp community: Llama-2-7B Q4_0 generates 186-189 tok/s on a desktop RTX 4090 and 142 tok/s on a
  desktop RTX 4080 (tg128). Prompt processing is 12,000-14,800 tok/s on the 4090 (pp512). No 4090 Laptop entry
  ([llama.cpp discussion 15013, CUDA scoreboard](https://github.com/ggml-org/llama.cpp/discussions/15013)).
- **Estimate:** generation is limited by memory bandwidth. The 4B weights are 2.74 GB (`model.gguf`, local
  `build/llama_server_ros/resources/qwen3.5-4b`). Scaling the desktop numbers by bandwidth and weight size gives about
  100-150 tok/s for Qwen3.5-4B on HERO. That is 10-15 times the development laptop. We found no measured llama-bench
  number for Qwen3.5-4B on any 4090. Web "calculator" pages give 56-188 tok/s and are not evidence.

**Image tokens.**
- Qwen3.5-4B's projector is `qwen3vl_merger`: patch size 16, spatial merge 2 (metadata of our `mmproj.gguf`, read
  locally). So one image token covers 32 x 32 pixels. A 640 x 480 frame is 20 x 15 = 300 tokens.
- HERO enlarges a picture to a long side of 448 px (`hero_bringup/parameters/llm/vlm.yaml`, `picture.min_long_side`).
  A person crop of 448 x 180 px is about 14 x 6 = 84 tokens. **Estimate.**
- The vision encoder has 24 layers, width 1024 (same metadata), so about 0.3 B parameters.
- Measured elsewhere: Qwen3-VL-2B on a desktop RTX 4090, PyTorch/Transformers: vision encoder 48 ms, prefill 35 ms,
  decode 3128 ms (1122 prompt tokens; output length not given)
  ([CIVIC, arXiv 2605.28115, Table 1](https://arxiv.org/html/2605.28115)). Decoding dominates.

**The answers are long enough to matter.**
- `vlm_check.md` asks first for a "seen" sentence, then the answer. **Estimate:** 25-40 output tokens per check.
- describe answers several attributes. **Estimate:** 60-100 output tokens. Both estimates fit 4.3 s and 9.5 s at
  about 10 tok/s plus a slow prefill on the development laptop.

**Per-request model used below (estimate).**
`time = image encode + prefill of the new tokens + output tokens / generation speed + overhead`.
On HERO: encode 0.01-0.05 s per crop, prefill 0.02-0.1 s, generation 100-150 tok/s, overhead (HTTP, JPEG, base64)
about 0.02-0.05 s.
- **Check per crop on HERO: about 0.3-0.5 s (estimate).**
- **Describe per crop on HERO: about 0.6-1.0 s (estimate).**
- Measure this on HERO2 with `llm_measure.py` (skill `llm-model-server`, step 6) before deciding anything.

### 1. Batching: one request for all people in a view

#### 1a. Numbered marks on the whole image (Set-of-Mark)

- Set-of-Mark (SoM) draws numbers, boxes or masks on regions so the model can refer to them. It was shown with GPT-4V
  ([arXiv 2310.11441, abstract](https://arxiv.org/abs/2310.11441)).
- The same paper tried open models: LLaVA-1.5 and MiniGPT-v2 "can hardly interpret the marks and ground themselves on
  those marks" (qualitative, §6). Marks overlap "especially for images with dense objects" (§2.3). GPT-4V gave a
  backpack's mark to a person's upper body (§4.4) ([HTML v2](https://arxiv.org/html/2310.11441v2)).
- "List items one by one": LLaVA-1.5 "cannot follow the SoM instruction" before fine-tuning. GPT-4V's zero-shot
  listing is "noisy and biased" (§3.1, §4.3). Fewer tags work better at inference (§A.1). No accuracy-vs-number-of-tags
  table ([arXiv 2404.16375](https://arxiv.org/html/2404.16375v2)).
- Newer small models do see marks. VP-Bench, stage 1 perception (Table 4): Qwen2.5-VL-3B 87.2 % on tags and 85.4 % on
  boxes. Qwen2.5-VL-7B 90.4 % / 91.2 %. InternVL3-1B 75.0 % on tags. Counting the marks: 73-83 %
  ([arXiv 2511.11438](https://arxiv.org/html/2511.11438v1)). Seeing a mark is not yet binding the right attributes to it.
- Marker style alone moves accuracy by up to 21 %, and by up to about 13 % for Qwen2.5-VL-7B. Text size and label
  position matter most (§1, §5, Fig. 1) ([Visually Prompted Benchmarks Are Surprisingly Fragile, arXiv 2512.17875](https://arxiv.org/html/2512.17875v2)).
- Binding attributes to the right instance gets harder with more objects. Conjunctive visual search is about 90 % at
  5 objects and then "dropped substantially". Counting is "very high" for 1-5 objects and drops at 6 or more. Scene
  description errors rise with the number of objects (§2-4; GPT-4o, Claude 3.5 Sonnet, Gemini)
  ([Binding problem, arXiv 2411.00238](https://arxiv.org/html/2411.00238v2)).
- In multi-instance scenes, attribute binding is weak even for 8-32B models: Qwen3-VL-8B 42.4 %, Qwen2.5-VL-7B 35.5 %,
  against a majority-guess baseline of 34.3 % and humans 89.3 % (MIMO-Bench, Table 2)
  ([arXiv 2610.38957](https://arxiv.org/html/2610.38957)).
- Our own data: one marked subject per image costs 0.01 (check) to 0.08 (describe) against the crop. Several marked
  people in one image were not measured.
- llama.cpp warns that Qwen-VL "require at minimum 1024 image tokens to function correctly on grounding tasks"
  (`tools/mtmd/mtmd-model.cpp`, Qwen-VL branch; [issue 16842](https://github.com/ggml-org/llama.cpp/issues/16842)).
  A 640 x 480 frame is 300 tokens. So "which number is it" leans on a skill the server itself flags at this size.

#### 1b. Several crops as several images in one request

- MIMIC (multi-image benchmark): accuracy falls for every model as images are added (2 to 35). Distractors hurt:
  LLaVA-OV, one query image, 79.0 % to 66.5 % from 1 to 34 distractors. Spreading the instances over 1-7 images drives
  accuracy towards zero. Models tested include Qwen2-VL, Qwen2.5-VL and Qwen3-VL-8B (§3.2, Fig. 1, Table 4)
  ([arXiv 2601.07812](https://arxiv.org/html/2601.07812v1)).
- Cross-image leakage: Qwen2.5-VL-3B mixes features across images. It picks the option that combines objects from both
  images ([Park et al., arXiv 2508.13744](https://arxiv.org/abs/2508.13744v1); AACL 2026 version
  [aclanthology 2026.aacl-short.42](https://aclanthology.org/2026.aacl-short.42/)). For us this is exactly "the red
  jacket of person 1 and the waving of person 2".
- No paper measured person attributes over several crops in one request.

#### 1c. A grid or mosaic of crops in one image

- MIMIC Table 6: stitching the images into one composite gave "similar or slightly better" results than separate
  images (Appendix A.1) ([arXiv 2601.07812](https://arxiv.org/html/2601.07812v1)). It does not remove the binding
  problem of 1a.
- CropVLM's ablation: crops without the full image did worse than crops with it
  ([CVPRW 2026 supplement](https://openaccess.thecvf.com/content/CVPR2026W/GRAIL-V/supplemental/Carvalho_CropVLM_Learning_to_CVPRW_2026_supplemental.pdf)).
- We found no study of attribute accuracy against grid size.

#### 1d. Latency: one request with N images against N requests

- In llama-server each image chunk is encoded inside its own slot's prompt processing (`process_mtmd_chunk`,
  [server-context.cpp](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/tools/server/server-context.cpp), read in
  the local build tree). One request with 3 images encodes 3 images. Batching saves the repeated instruction prefill,
  but that prefill is cached anyway (section 4).
- The output grows with the number of people. A batched describe of 3 people writes about 3 times the tokens of one.
  Generation dominates (section 0), so one long answer is not much shorter than three parallel short ones.
- Only "answer with the number of the matching person" shortens the output. That is the SoM variant with the highest
  accuracy risk.

#### What this means for HERO

Estimates for one look with 3 people, from the section 0 model:
- Today, describe per crop, one after another: about 2-3 s on HERO (3 x 0.6-1.0 s). On the development laptop this is
  about 28 s (3 x 9.5 s, measured per request).
- One marked image, "which number matches, or none", short answer: about 0.4-0.6 s. Highest accuracy risk: more marks,
  small model, mark style sensitivity, binding. Not measured by us with more than one person.
- Three crops in one request, a yes/no per person: about 0.6-1.0 s. Cross-image leakage risk. Little gain over parallel
  slots (section 4).
- Grid of 3 crops, a yes/no per person: about the same as three crops. Same binding risk.
- Batching saves less on HERO than on the development laptop. On HERO the GPU makes prefill cheap, so the number of
  requests matters less than the number of output tokens.

### 2. Cascades: a cheap filter first, the VLM only for candidates

#### 2a. Pedestrian attribute recognition (PAR) models

Which of our attributes the PAR label sets cover:

| Dataset | Attributes | Colour | Garment | Pose / gesture |
|---|---|---|---|---|
| PA-100K | 26: Hat, Glasses, ShortSleeve, LongSleeve, UpperStride, UpperLogo, UpperPlaid, UpperSplice, LowerStripe, LowerPattern, LongCoat, Trousers, Shorts, Skirt&Dress, boots, bags, HoldObjectsInFront, age, Female, Front/Side/Back ([PaddleDetection PP-Human doc](https://huggingface.co/SUM010/model_fall/blob/main/PaddleDetection-release-2.6/docs/advanced_tutorials/customization/pphuman_attribute_en.md)) | no ("The PA100K dataset does not provide color annotation", UPAR §3) | only long coat, sleeve length | no |
| UPAR (PA-100K, PETA, RAPv2, Market-1501 relabelled) | 40 binary over 12 categories, incl. upper-body clothing length and colour | 11 colours plus other / mixture | no garment type | no |
| RAP | upper-body style and colour, actions (telephoning, talking, pushing, carrying, holding, gathering), as summarised by a secondary source ([arXiv 2004.01110](https://arxiv.org/pdf/2004.01110)) | yes (secondary source) | partly | no gestures, no sitting / lying |

UPAR source: [Specker et al., WACV 2023, §3](https://arxiv.org/pdf/2209.02522) and
[supplement Table 3](https://openaccess.thecvf.com/content/WACV2023/supplemental/Specker_UPAR_Unified_Pedestrian_WACV_2023_supplemental.pdf).
Our 12 colours overlap UPAR's 11 colours. None of these sets has blouse / coat / jacket / shirt / sweater / t-shirt as
we use them, nor waving, pointing or lying.

Accuracy and speed:
- In-domain numbers are high. ResNet50 baseline: PA-100K mA 79.4, PETA 85.1; 23.6 M parameters, 4.05 GMACs
  ([Rethinking PAR, arXiv 2005.11909, Tables 2-3](https://arxiv.org/pdf/2005.11909)). PromptPAR (CLIP ViT-L/14):
  PA-100K mA 87.5, PETA 88.8; speed not reported, "slower than VTB" (§IV-H)
  ([arXiv 2312.10692, Tables I, IX](https://arxiv.org/html/2312.10692v2)).
- They drop on unseen people. With no identity shared between train and test, the PETA baseline falls from mA 85.1 to
  71.8 (Rethinking PAR, Table 2). PromptPAR on PETA-ZS: 80.1.
- They drop on unseen cameras. UPAR cross-domain mA is 64-71 when training on one dataset and 72-75 with several
  (Tables 2-3). Our robot camera indoors is a new domain for all of them.
- Speed is claimed, not measured by us: PP-Human attribute models 0.54-1.54 ms per person on a V100 with TensorRT FP16,
  mA 94.5-95.4 on a mix of PA-100K, RAPv2, PETA and business data. Source is a fork of PaddleDetection, not upstream
  ([PP-Human attribute doc](https://github.hscsec.cn/ghostxsl/PaddleDetection/blob/develop/deploy/pipeline/docs/tutorials/pphuman_attribute_en.md)).
- Licences: UPAR annotations CC BY-NC-SA 3.0. PETA research only ([upar_dataset](https://github.com/speckean/upar_dataset)).
  OpenPAR code (PromptPAR, LLM-PAR, others) is MIT ([OpenPAR](https://github.com/Event-AHU/OpenPAR)).

#### 2b. CLIP / SigLIP zero-shot on crops

- CLIP binds attributes poorly. ARO VG-Attribution ("the crouched cat and the open door" vs swapped): CLIP 62 %, chance
  50 %; BLIP 88 %, X-VLM 87 % (§2.3) ([ARO, arXiv 2210.01936](https://arxiv.org/pdf/2210.01936)). "Red jacket, blue
  trousers" against "blue jacket, red trousers" is this test.
- Text-to-person retrieval on CUHK-PEDES: frozen zero-shot CLIP reaches Rank-1 12.6 %. Fine-tuned CLIP reaches
  66.8 % ([arXiv 2412.20646](https://arxiv.org/pdf/2412.20646)). IRRA (CLIP ViT-B/16, fine-tuned) reports Rank-1
  73.4 % ([IRRA repository](https://github.com/anosorae/IRRA)). These galleries hold thousands of people. Picking 1 of 3
  is much easier, but no paper measured that.
- Speed: SigLIP 2 B and DINOv3 ViT-B have 86 M parameters. RoBorregos embeds 8 crops in 209 ms with TensorRT on a Jetson
  Orin (code comment, cited in `challenge_gpsr/doc/vlm-or-llm.md` §6, [home2](https://github.com/RoBorregos/home2)).
  **Estimate:** a few ms per crop on the 4090 Laptop.
- A SigLIP 2 based PAR model exists (VLM-PAR), but it is trained, not zero-shot
  ([arXiv 2512.22217](https://arxiv.org/abs/2512.22217)).

#### 2c. Keypoint geometry for gesture and pose

- The people pipeline already has YOLOv8-pose keypoints and `PeopleRecognizer3D` rules. Our evaluation: pose 0.50,
  gesture 0.00 (4 photos). The waving rule needs the wrist 0.2 m above the shoulder; in the photos it was about 8 px
  above (`vlm-evaluation.md`, "VLMs against today's networks").
- The same evaluation: the Qwen models answer left/right from the viewer's side; the 4B called the waving person
  raising_right_arm in 2 of 4 photos. Keypoints are labelled per body side (COCO keypoint names such as `left_wrist`,
  [COCO format](https://cocodataset.org/#format-data)). So "raising the left arm" is a fixed rule on keypoints.
- A World Robot Challenge 2020 team used wrist-vs-elbow keypoints for waving: 10 of 10 trials, about 0.43 s
  ([arXiv 2207.10106](https://arxiv.org/pdf/2207.10106)). That is 10 trials; weak evidence.
- Keypoints cannot tell colour or garment. Waving is motion; one frame shows a raised hand.

#### 2d. A smaller VLM as the filter

- Measured on the development laptop: Qwen3.5-0.8B check 0.5 s, balanced accuracy 0.87 (crop). The 4B: 4.3 s, 0.95.
- A 0.87 filter misses about 1 in 8 true people (if the errors are balanced; estimate). Those people never reach the
  4B.

#### What this means for HERO

Estimates for one look with 3 people:
- PAR model as a filter: 3 x 1-2 ms plus the VLM on the survivors. It covers colour (UPAR-style models only) and
  sleeve length. It does not cover our garments, gestures or sitting / lying. Domain shift costs 10-20 mA points.
  Not worth adding a network for our vocabulary.
- CLIP / SigLIP ranking of the crops: about 10-30 ms in total. Use it only to order who is checked first, never to
  reject. Binding is near chance.
- Keypoints for pose, raised arm and pointing: under 1 ms on keypoints we already have. They can order or pre-answer
  the gesture part. The rule must be fixed and measured first: today it scored 0 of 4 on waving.
- 0.8B check on all 3, then 4B check on the yes ones: **estimate** 0.1 s x 3 + 0.4 s = about 0.7 s on HERO. Not faster
  than 3 parallel 4B checks (section 4), and it loses about 1 in 8 true matches.

### 3. Asking only what discriminates

#### 3a. Check instead of describe

- Measured (development laptop): check is 2.2 times faster than describe (4.3 s vs 9.5 s) and more accurate
  (0.95 vs 0.83 on crops).
- A find needs "is this the person in the red jacket who is waving?", not a full description. One check per person
  carries the whole description in one question.
- Check scores are balanced accuracy over true and false statements. A specificity near 0.95 means a false "yes" about
  1 time in 20 (estimate from the balanced score).

#### 3b. Early stop, nearest first

- **Estimate:** with 3 people and the wanted person present at a random rank, checks in order of distance stop after
  2 requests on average (1, 2 or 3). If the person is absent, all 3 are asked.
- The risk is a false "yes" on a nearer person. With 2 others before or after, about 1 - 0.95^2 = 10 % of looks contain
  a false yes somewhere (estimate). Stopping at the first yes picks it when it comes first.
- A safer form: ask all candidates in parallel (section 4). Accept a single yes. Ask a tie-break only when two say
  yes. This costs one extra request in about 10 % of looks (estimate).
- With parallel slots, early stop saves GPU work, not wall time.

#### 3c. Ask only the remaining unknown attributes

- Answers from earlier looks can be kept per tracked person. A person already known to wear a blue sweater cannot be
  the one in the red jacket. That costs no request.
- Keypoints can pre-answer pose and arm position (2c) once the rule is measured.
- The fixed instructions and the image can be reused for a second question about the same crop (section 4,
  prompt cache). Only the new question and the answer are new work.

#### 3d. Shorter answers

- Output tokens dominate the time (section 0). The "seen" sentence before the answer is most of a check's output.
- Reasoning before the answer helps on benchmarks. Qwen3.5-2B thinking vs non-thinking: MMStar 71.7 vs 68.0,
  HallusionBench 58.0 vs 51.3 ([Qwen3.5-2B card](https://huggingface.co/Qwen/Qwen3.5-2B)). Dropping "seen" may cost
  accuracy. We have no measurement for our task.

#### What this means for HERO

Estimates for one look with 3 people:
- Describe each crop, sequential: about 2-3 s.
- Check each crop, sequential: about 1.0-1.5 s (3 x 0.3-0.5 s).
- Check, nearest first, stop at first yes: about 0.6-1.0 s when the person is present (2 requests on average). Adds the
  false-yes risk.
- Check with the answer only (no "seen"): about 0.15-0.25 s per crop, so 0.5-0.8 s sequential. Accuracy unknown:
  measure with `vlm_photo_eval.py`.

### 4. Serving speed in llama.cpp (and vLLM)

Facts below come from the llama.cpp source and docs at release v1.1.0, the version `llama_server_ros` builds. Read in
the local build tree (`build/llama_server_ros/EP_llama_server_ros-prefix/src/EP_llama_server_ros`); links point to
the same files upstream.

| Lever | What the source says | Expected effect for us |
|---|---|---|
| Image tokens vs resolution | One token per 32 x 32 px for Qwen3.5 (patch 16, merge 2; our `mmproj.gguf`). llama.cpp's Qwen-VL default is 8 to 4096 tokens per image unless the GGUF sets pixels (`mtmd-model.cpp`, `set_limit_image_tokens(8, 4096)`); our GGUF sets none. The HF reference processor uses `shortest_edge` 65,536 px (= 64 tokens) and `longest_edge` 16,777,216 px ([Qwen3.5-4B preprocessor_config.json](https://huggingface.co/Qwen/Qwen3.5-4B/blob/main/preprocessor_config.json)). Flags `--image-min-tokens` / `--image-max-tokens` ([server README](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/tools/server/README.md)) | Crops are already small (about 84 tokens). Fewer tokens save little time. More tokens may help small details: MLLM accuracy is "very sensitive to the size of the visual subject" ([arXiv 2502.17422](https://arxiv.org/abs/2502.17422)). Consider `--image-min-tokens 64` to match the reference processor; measure |
| Parallel slots, continuous batching | `-np, --parallel N`; `-cb` on by default; unified KV by default when slots are auto (README). Sample in the batched-bench README (LLaMA 7B, hardware not stated): generation 41.6 tok/s at 1 sequence, 74.4 tok/s in total at 4 ([batched-bench README](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/tools/batched-bench/README.md)) | 3 checks at once take about 1.3-1.8 times one check, not 3 times (estimate from that table). HERO has `parallel: 2`, shared with the planner (`llm_model_server.yaml`). Raise it to 4 and keep enough context per slot. Answers stay the same |
| Prompt caching of the fixed part | `--cache-prompt` on by default. Prefix matching compares images by chunk id, so the same image after the same text is reused (`server_tokens::get_common_prefix`, [server-common.cpp](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/tools/server/server-common.cpp)). `--cache-reuse` (KV shifting) "is not supported by multimodal" and is switched off ([server-context.cpp](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/tools/server/server-context.cpp)). Qwen3.5 is hybrid (recurrent layers: `qwen35.ssm.*`, full attention every 4th layer, our GGUF). It relies on context checkpoints, `--ctx-checkpoints` default 32 per slot; reported unreliable before ([issue 24714](https://github.com/ggml-org/llama.cpp/issues/24714)). Measured by us (0.8B, RTX 3050): planner prompt 651 ms first, 50 ms cached (`vlm-or-llm.md` §6.2) | Keep instructions byte-identical and first, then the image, then the question. A second question on the same crop then pays only for its own tokens |
| Image embedding cache | No separate encoder cache in llama-server. An image is reused only through the prompt cache above; HERO bounds the RAM cache at `cache_ram: 1024` MiB. vLLM puts an image hash into each prefix-cache block key ([vLLM prefix caching design](https://docs.vllm.ai/en/latest/design/prefix_caching.html)) | Same effect as above. No reason to switch engines for this |
| Projector quantization | The projector is F16, 0.67 GB (`mmproj.gguf`, `general.file_type = 1`). It runs on the GPU by default (`--mmproj-offload`, [multimodal.md](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/docs/multimodal.md)). We found no measurement of a quantized projector's speed or accuracy | Encoding a crop is a small share of the time (section 0, CIVIC: 48 ms of 3.5 s). Little to gain (estimate) |
| Speculative decoding | llama-server supports a draft model, EAGLE-3, MTP and n-gram drafting (`--spec-type`, README; [speculative.md](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/docs/speculative.md)). Image chunks are passed to the drafter too (`process_mtmd_chunk` callback in server-context.cpp). Our Qwen3.5-4B GGUF has no MTP layers (no `nextn` key in its metadata) | Answers are 20-100 tokens, so the gain is small (estimate). n-gram drafting may skip some fixed JSON keys. Low priority |
| Constrained JSON | Measured on Llama-3.1-8B Q8 on an A100 (JSONSchemaBench, Table 2, Jan 2025 versions): unconstrained 15.4 ms per output token, llama.cpp grammar 30.0 ms, Guidance (llguidance) 6.4 ms ([arXiv 2501.10868](https://arxiv.org/html/2501.10868)). llama.cpp can be built with LLGuidance (`-DLLAMA_LLGUIDANCE=ON`, needs Rust; [llguidance.md](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/docs/llguidance.md)). The grammar README warns of "performance gotchas" ([grammars/README.md](https://github.com/ggml-org/llama.cpp/blob/v1.1.0/grammars/README.md)). Qwen3.5's vocabulary is 248,320 tokens (our GGUF) | Could be a large share on a fast GPU: with 30 output tokens, 15 ms extra per token is 0.45 s. Unknown for our build. Measure tokens per second with and without `json_schema` on HERO |
| Thinking | Qwen3.5 "operate[s] in thinking mode by default" ([Qwen3.5-4B card](https://huggingface.co/Qwen/Qwen3.5-4B)); HERO runs `reasoning: off` | Already done |

#### What this means for HERO

Estimates for one look with 3 people:
- 3 checks sent at once to 3 free slots: about 0.5-0.8 s. Same answers as sequential checks.
- 3 describes sent at once: about 1.0-1.5 s.
- If the grammar overhead is as in JSONSchemaBench, removing it saves about 0.3-0.5 s per check-sized answer. To be
  measured.
- Larger images (`--image-min-tokens`) add tens of ms. They may raise accuracy. To be measured.

### 5. Smaller or faster VLMs

No model card reports person-attribute accuracy. The general numbers below are vendor-reported (claimed).

| Model | Size | Vendor numbers (MMStar / RealWorldQA / HallusionBench) | For us |
|---|---|---|---|
| Qwen3.5-4B (ours) | 4B | 78.3 / 79.5 / 65.0; mode not labelled ([card](https://huggingface.co/Qwen/Qwen3.5-4B)) | measured: check 0.95, describe 0.83 |
| Qwen3.5-9B | 9B | 79.7 / 80.3 / 69.3 (same card) | measured: describe 0.88, about twice as slow |
| Qwen3.5-2B | 2B | 68.0 / 71.2 / 51.3 non-thinking ([card](https://huggingface.co/Qwen/Qwen3.5-2B)) | not tested. Same family and prompts. Estimate about 1.5-2x faster generation than the 4B |
| Qwen3.5-0.8B | 0.8B | 55.9 / 61.6 / 46.7 non-thinking (2B card) | measured: check 0.87 at 0.5 s; describe 0.63 |
| Qwen3-VL-2B | 2B | 68.1 / 69.5 / 54.9 (2B card) | not tested |
| Qwen3-VL-4B | 4B | 73.2 / 73.2 / 64.1 (2B card) | measured: describe 0.76 at 5.8 s; whole-photo check 0.99 |
| SmolVLM2-2.2B | 2.2B | MMStar 46 ([card](https://huggingface.co/HuggingFaceTB/SmolVLM2-2.2B-Instruct)); family paper [arXiv 2504.05299](https://arxiv.org/abs/2504.05299) | weaker than Qwen3.5-2B on MMStar |
| LFM2-VL-1.6B | 1.6B | MMStar 49.9, RealWorldQA 65.8; claims "2x faster inference speed on GPUs", no hardware named ([card](https://huggingface.co/LiquidAI/LFM2-VL-1.6B)) | weaker on MMStar; speed claim unverified |
| Florence-2 | 0.23B / 0.77B | caption, detection, grounding, OCR prompts; no free-form VQA task ([card](https://huggingface.co/microsoft/Florence-2-large)) | cannot answer our questions directly |
| Moondream 3 preview | 9B MoE, 2B active | only "PBench 50.5"; Business Source License 1.1 ([card](https://huggingface.co/moondream/moondream3-preview)) | licence limits; no numbers to compare |
| InternVL3.5-1B / 2B | 1B / 2B | in chart images only ([card](https://huggingface.co/OpenGVLab/InternVL3_5-2B)); 256 tokens per 448 px tile | not readable; tiles add image tokens |

#### What this means for HERO

Estimates for one look with 3 people, parallel checks:
- Qwen3.5-4B: about 0.5-0.8 s.
- Qwen3.5-2B: about 0.3-0.5 s. Accuracy unknown. Benchmarks are 10 points under the 4B. Same prompts and same
  `llama_server_ros` path, so it is cheap to test with `vlm_photo_eval.py`.
- Qwen3.5-0.8B: about 0.2-0.3 s. Measured 0.87 on check: too weak alone.
- The other small models are no better on the vendor benchmarks and need new prompts and checks.

### 6. Options ranked by expected speed gain against accuracy risk

All times are **estimates** for one look with 3 people on HERO. Today's way (describe per crop, one after another) is
about 2-3 s.

1. **Check instead of describe.** About 1.0-1.5 s. Measured more accurate (0.95 vs 0.83). Lowest risk, largest proven
   gain.
2. **Send the 3 checks at once (raise `parallel` from 2 to 4).** About 0.5-0.8 s. Same answers. Config only. Keep
   context per slot large enough for the planner.
3. **Keep the prompt cache-friendly.** Instructions byte-identical and first, image next, question last. No accuracy
   change. Saves the instruction prefill and makes a second question on the same crop cheap.
4. **Measure and cut grammar overhead.** Possibly 0.3-0.5 s per check if JSONSchemaBench holds for our build. No
   accuracy change. Try an LLGuidance build if it is large.
5. **Reuse what is known per tracked person and ask only the rest.** Saves whole requests in later looks. Low risk if
   tracking is right.
6. **Keypoints for pose and arm position, as ordering or pre-answer.** Under 1 ms. Fixes the VLM's left/right
   weakness. Risk: today's waving rule scored 0 of 4; fix and measure first.
7. **Early stop, nearest first.** About 2 requests instead of 3 when sequential. Adds a false-yes risk (about 10 % of
   looks have one). No wall-time gain with parallel slots.
8. **Answer-only check (drop "seen").** About 2x less generation. Unknown accuracy loss. Measure on photos first.
9. **Qwen3.5-2B as the checker.** About 1.5-2x faster. Unknown accuracy; vendor benchmarks 10 points lower. Measure.
10. **0.8B filter, 4B confirm.** Not faster than item 2 on HERO. Loses about 1 in 8 true matches.
11. **Several crops or a grid in one request.** Little gain over item 2. Cross-image leakage risk.
12. **One marked image, "which number".** About 0.4-0.6 s, the fastest single request. Highest risk: binding with more
    people, mark-style sensitivity, small model. Only as a cloud-model option or after a dedicated test.
13. **CLIP / SigLIP or a PAR network as a filter.** Fast, but near-chance binding (CLIP) and the wrong label set
    (PAR). Use for ordering at most.
14. **Speculative decoding, projector quantization.** Negligible for answers this short.

### Not readable

- Springer "zero-shot PAR with VQA models" (SN Computer Science, [10.1007/s42979-024-02985-0](https://link.springer.com/article/10.1007/s42979-024-02985-0)):
  login redirect. Its model list and numbers are unknown.
- FOCUS full paper PDF ([aclanthology 2026.aacl-short.42](https://aclanthology.org/2026.aacl-short.42.pdf)): too large
  to fetch. Its claims above come from the arXiv abstract and search snippets.
- InternVL3.5-1B/2B scores: only in chart images on the model card.
- SoM-LLaVA tag-listing accuracy (arXiv 2404.16375, Figure 3) and the binding-problem scene-description errors (arXiv
  2411.00238, Figure 3): numbers only in figures.
- PP-Human attribute speeds: read from a fork of PaddleDetection, not the upstream repository.
- llama.cpp CUDA scoreboard: the last 10,000 characters were not read; no 4090 Laptop entry in the part read.
- MIMO-Bench (arXiv 2610.38957): the second half was not read; no per-instance-count binding split in the first half.
- ViP-Bench (arXiv 2312.00784): only the abstract was read.
- The batched-bench README sample does not name its hardware.
- No measured Qwen3.5-4B tokens per second on any RTX 4090 was found. HERO2 must be measured.
- Known only from search-result snippets, not from reading the page: the 4090 Laptop bandwidth (TechSpot,
  Notebookcheck), the World Robot Challenge waving result (arXiv 2207.10106), the CropVLM ablation, the zero-shot CLIP
  CUHK-PEDES number (arXiv 2412.20646), the cross-image leakage result (arXiv 2508.13744) and the RAP label summary
  (arXiv 2004.01110). Check these before quoting them in a paper.

## Part 3: remembering people across looks, and the time budget
Date: 2026-12-11. Read-only research. Workspace root: `the workspace` (paths below are relative to it unless absolute).

Question. FindPeople (`tue_robocup/robot_smach_states/src/robot_smach_states/human_interaction/find_people_in_room.py`) should:
(1) give the nearest person who might fit over the whole sweep,
(2) ask the VLM at most once per person per search,
(3) end with an honest "not found" inside its time budget.

---

### In our workspace

#### How FindPeople works today

- Defaults: `search_timeout=60`, `look_steps=8`, `attempts=1` (find_people_in_room.py:140).
- The time is checked only in the `while` condition, between looks (find_people_in_room.py:263). A preempt is checked there too (264-265). On preempt it returns `failed` and writes no search report (265).
- Each look detects people **twice** (find_people_in_room.py:300-310). Each `detect_people` call removes the unknown people of the call before. So the ids of the first call no longer resolve; `get_entity` gives None and they are dropped (313-316). The work of the first call is thrown away. The comment "the odd case ED sees the same people twice" (312) is out of date.
- Each person of a look is judged at once (`_judged`, 348-368). `judge_attributes` makes one VLM request per person (`util/attribute_sources.py:155-192`, `VlmSource.judge` at 124-134). No timeout is passed to `robot.vlm.describe` (attribute_sources.py:126); `describe` accepts one (`robot_skills/vlm_part.py:74`, "default the job's").
- The first look with a confirmed person ends the search (find_people_in_room.py:274-275). So "nearest" is only nearest within that look (`_found`, 370-386), not over the sweep.
- If nobody was confirmed, the robot looks again at the last look with a partly checked person (280-285). The comment says why: those people are gone from ED. This re-look detects new entities and asks the VLM again about the same people.
- FindPersonInRoom does not pass `search_timeout` (find_person_in_room.py:235-238), so the search gets 60 s after the navigation, whatever the navigation used.

#### Table

| What | Where | Reusable for FindPeople? |
|---|---|---|
| ED people plugin: removes all `unknown_person` entities, then adds the new detection with new ids | `ed_people_recognition/ed_people_recognition/src/people_recognition_plugin.cpp:134`; `src/people_in_world.cpp:10-26`; header `include/ed_people_recognition/people_in_world.h:11-36` | No association. It is the reason earlier looks are lost. Must stay: see "why" below. |
| Why it removes: commit a572b01 (2026-12-06). Old code set `unknown_person` then overwrote it with `person`, so nobody was ever removed. "Every look added copies of the same people, each now holding a camera image (about 2 MB), and the VLM was asked about each copy." | `git show a572b01` in `ed_people_recognition`; original code `people_recognition_plugin.cpp` before a572b01, lines 170-206 | Explains the constraint: the memory must not live in ED as growing entities with images. A memory in the state (positions + verdicts, no images) does not bring the leak back. |
| Each person keeps the whole camera image as an ED measurement; ED keeps at most 5 measurements per entity | plugin.cpp:128-132, 163-168; `ed/include/ed/entity.h:34, 244` (circular buffer, size 5) | The VLM needs the entity while it is in ED. So the judgement must happen before the next `detect_people`. That is already the case. |
| `robot.ed.detect_people` docstring: "Someone not recognised by name lives until the next detection ... Use the entities of a detection before detecting again." | `tue_robocup/robot_skills/src/robot_skills/world_model_ed.py:605-630` | The contract the memory must respect. |
| **Face recognition gives every face a stable label, also strangers.** With `distance_threshold > 0` an unmatched face is stored under a new UUID label (auto-enrolment). HERO sets `distance_threshold: 1.125`. `unknown_probability` is always 0, so any face gets its best label. people_recognition_2d uses that label as the person's `name`; people_recognition_3d passes it on; the ED plugin then uses the name as the entity id and does **not** mark it unknown. | `image_recognition/image_recognition_face_recognition/src/image_recognition_face_recognition/face_recognizer.py:92-96, 136-170`; `scripts/face_recognition_node:166-170, 235`; `hero_bringup/parameters/world_modeling/face_recognition.yaml:1`; `people_recognition/people_recognition_2d/src/people_recognition_2d/people_recognizer_2d.py:178-200, 288, 322`; `people_recognition_3d/.../people_recognizer_3d.py:357`; `ed_people_recognition/.../people_in_world.cpp:12-16` | **Partly, and it matters.** On the real robot a person whose face is seen gets the same ED id at look 3 and look 5 (FaceNet InceptionResnetV1 embedding, L2 gate 1.125). That is appearance re-ID that already runs. Limits: only when a face is found; strangers' labels pile up in the face DB for the whole run; these entities are never removed as "unknown". In simulation names are empty (`people_recognition_3d/.../sim_people.py:15`), so sim and robot behave differently. To verify on a robot bag: I read the code, I did not see it run. |
| ED kinect association: clusters to entities by 2D map distance (z only if hulls do not overlap), gate 0.2 m, score `1/(1+100 d²)` | `ed_sensor_integration/ed_sensor_integration/src/kinect/association.cpp:19-150` (gate at 57-61) | The idea yes (position gate in the map frame). The code no: it takes `EntityUpdate` clusters with convex hulls, writes an `UpdateRequest`, and is C++ inside ED. |
| ED association matrix: best-first assignment with backtracking over sorted probabilities; one entity per measurement; "no assignment" dummy | `ed_sensor_integration/ed_sensor_integration/include/ed_sensor_integration/association_matrix.h:12-42`; `src/association_matrix.cpp:44-119`; exported as library `ed_association` (`CMakeLists.txt:44-48, 75-77`) | Only from C++. It is not Hungarian; it is a greedy search that steps the row with the smallest probability ratio. Usable if the memory goes into the ED people plugin. From Python, `scipy.optimize.linear_sum_assignment` is already installed (scipy 1.10.1). |
| ED laser plugin: laser segments to entities, gate grows with time since the entity was seen: `max(0.2, min(0.5, dt*10))` m; ids end in `-laser` | `ed_sensor_integration/ed_sensor_integration/src/laser/updater.cpp:217-256, 374` | Not on HERO in GPSR: HERO's base world model has no laser plugin (`hero_bringup/parameters/world_modeling/world_model_base.yaml:1-14`). Only carry_my_luggage adds the head laser and the clearer (`world_model_challenge_carry_my_luggage.yaml:5-6`, `world_model_plugin_laser_clearer.yaml`, timeout 10 s). The time-dependent gate is a useful pattern. |
| `get_closest_laser_entity` and follow_operator tracking: the operator is an ED laser entity; its id stays while ED's laser association keeps it | `world_model_ed.py:183-215`; `robot_smach_states/navigation/follow_operator.py:208, 236, 290, 319-377` | No: depends on the laser plugin, picks one person, no attributes. |
| find_my_mates LocatePeople: sweeps 8 head angles, calls `perception.detect_person_3d` directly (no ED entities), keeps every detection with its map position and image in a list across looks | `tue_robocup/challenge_find_my_mates/src/challenge_find_my_mates/locate_people.py:31-94` | Yes as a pattern: memory in the state, positions in `map`. It stores whole images per detection (heavy) and has no VLM. |
| `cluster_people`: KMeans with a fixed number of clusters (4) on map x,y; keeps per cluster the detection nearest the centroid | `challenge_find_my_mates/src/challenge_find_my_mates/cluster.py:10-47`; near copy `challenge_final/src/challenge_final/clustering.py:13-62` ("ToDo: replace with better algorithm") | No: needs the number of people in advance, runs after the sweep, and is duplicated already. Shows the team has used position-only grouping of people across looks. |
| challenge_final FindPeople: same sweep + KMeans pattern (n=6) | `challenge_final/src/challenge_final/find_people.py:59-124` | No (same limits). |
| Grab `associate`: nearest entity within 5 cm | `robot_smach_states/manipulation/grab.py:286-310` | No (objects, one entity, too tight a gate for people). |
| Object find: sorts by "the id named first, then distance"; relies on ED's association for "same object" | `robot_smach_states/navigation/find.py:56-61` | Pattern only. |
| action_server anchors: stable short names per world-model id; "Whether a later look sees the same object is decided by the world model's association, not here." | `action_server/action_server/src/action_server/llm/anchors.py:1-39` | No. Anchors need stable ids; unknown people do not have them. |
| Visited/processed sets kept in `VariableDesignator`s | `robot_smach_states/util/designators/tests.py:13-45`; `util/designators/core.py:154` | Pattern for "judged already" sets, but the key must be a person, not an entity id. |
| ultralytics 8.4.14 in the workspace venv: ByteTrack, BoT-SORT, Kalman filter, `linear_assignment` (lap or scipy) | `~/ros/noetic/.env/venv/lib/python3.8/site-packages/ultralytics/trackers/byte_tracker.py`, `bot_sort.py`, `utils/matching.py:20`, `utils/kalman_filter.py` | No: image-plane box trackers for video at a frame rate. Our looks are seconds apart with a moving head. `lap` is not installed. Also not workspace code. |
| `yolo_pose_wrapper.py` comment "we might want to use track" | `image_recognition/image_recognition_pose_estimation/src/image_recognition_pose_estimation/yolo_pose_wrapper.py:56` | No: not used. |
| ed_perception human contour matcher | `ed_perception/ed_perception/plugins/human_contour_matcher.h` | No: legacy classifier, not association. |
| /opt/ros/noetic | `ls /opt/ros/noetic/share`: no people_tracker, leg_detector, leg_tracker or spencer packages. `hsrb_point_tracker` is "Point tracker by head camera." | No. |
| Python libs | scipy 1.10.1 (has `linear_sum_assignment`), scikit-learn 1.3.2. Not installed: filterpy, lap, torchreid. | scipy is enough for an assignment. |
| Person position in ED: the Neck joint (median depth in its ROI), else the mean of the joints; transformed to `map` with TF at the image stamp | `people_recognition_3d/.../people_recognizer_3d.py:330-345, 455-471`; plugin.cpp:142-159 | This is the position a memory would compare across looks. |

#### What this means for HERO

- Nothing in the workspace associates **unknown** people across looks. ED's object and laser association are the closest, in C++, with 0.2-0.5 m gates.
- The memory cannot live in ED as unknown entities (the 2 MB leak). It can live in FindPeople: per person a map position, the last entity, the verdict and unchecked attributes. No image.
- On the real robot, face labels already give stable ids for people whose face is seen. Use that id as a strong "same person" cue when present. Do not rely on it: sim has no names, and backs and side views have no face.
- The double `detect_people` per look throws away the first detection. Fix or drop it before adding memory.
- For an assignment in Python, scipy's `linear_sum_assignment` is installed; nothing new is needed. Do not copy `cluster_people`.

---

### Association across looks

#### Options

| Option | Evidence | Cost for HERO |
|---|---|---|
| A. Position gate, nearest neighbour, in `map` | ED uses this for objects (0.2 m, association.cpp:57-61) and laser (0.2-0.5 m, updater.cpp:244-248). A crowded-airport study found "the simple NN approaches often generate the best MOTA score"; detector quality mattered more than the tracker: "detector performance is the single, most important factor" (Linder et al., ICRA 2016, https://www.vision.rwth-aachen.de/media/papers/linderICRA16.pdf). Its evaluation counted a match "within a radius of 0.3m". SPENCER's public tracker is "nearest-neighbor data association" with IMM motion models (https://github.com/spencer-project/spencer_people_tracking). leg_tracker uses "a global nearest neighbour tracking method" (https://github.com/angusleigh/leg_tracker). | Microseconds. No new dependency. |
| B. Same as A with one-to-one assignment (Hungarian) | `scipy.optimize.linear_sum_assignment` solves rectangular assignment with a "modified Jonker-Volgenant algorithm" (https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.linear_sum_assignment.html). ByteTrack and BoT-SORT match with the Hungarian algorithm (https://ar5iv.labs.arxiv.org/html/2110.06864, https://ar5iv.labs.arxiv.org/html/2206.14651). | Negligible for fewer than 10 people. Avoids two detections taking one memory entry. |
| C. Kalman / motion model | ByteTrack predicts with a Kalman filter and keeps lost tracks 30 frames (https://ar5iv.labs.arxiv.org/html/2110.06864). OC-SORT says Kalman errors build up during occlusion; it is "700+ FPS on a single CPU" (https://arxiv.org/abs/2203.14360). | Not needed. Looks are 5-10 s apart, people are mostly static. A static model with a gate that grows with time (ED laser does this) is enough. |
| D. Image-plane trackers (ByteTrack, BoT-SORT, StrongSORT, OC-SORT) | Built for video at ~30 FPS with IoU of boxes. BoT-SORT adds camera-motion compensation because with a moving camera "the bounding box location in the image plane can shift dramatically" (https://ar5iv.labs.arxiv.org/html/2206.14651). MOT17 test: ByteTrack 80.3 MOTA, 77.3 IDF1, 63.1 HOTA, 30 FPS on a V100 (https://arxiv.org/abs/2110.06864); BoT-SORT 80.5 MOTA, 80.2 IDF1, 65.0 HOTA (https://arxiv.org/abs/2206.14651). StrongSORT adds AFLink and GSI for 1.7 ms and 7.1 ms per image (https://arxiv.org/abs/2202.13514). | Wrong fit: our looks do not overlap in the image and are seconds apart. Their key idea (association in a common frame after motion compensation) is what `map` already gives us. |
| E. Appearance re-ID embedding | BoT-SORT-ReID uses FastReID SBS (ResNeSt50); speed falls from 6.6 to 4.5 FPS on MOT17 (RTX 3060) (https://ar5iv.labs.arxiv.org/html/2206.14651). ByteTrack: "Re-ID features of the low score detection boxes are not reliable" (https://ar5iv.labs.arxiv.org/html/2110.06864). OSNet x1.0: 2.2 M parameters, 0.98 GFLOPs, input 256x128, Market1501 rank-1 94.2, mAP 82.6; x0.25: 0.2 M, 0.08 GFLOPs, 91.2 / 75.0 (https://kaiyangzhou.github.io/deep-person-reid/MODEL_ZOO). Cross-domain is much worse: osnet_ain trained on Duke, tested on Market: 61.0 rank-1, 30.6 mAP (same page). | New dependency (torchreid not installed), GPU time per crop, domain gap. Only worth it if position fails. The face embedding we already run (row above) covers the frontal case. |
| F. Persistent person layer (ROS4HRI, REP 155) | Face/body/voice ids are transient; a person id is persistent; anonymous persons' "ID is not guaranteed to be permanent"; a person manager links them via `/humans/candidate_matches` with a confidence; `/humans/match_threshold` default 0.5 (https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0155.rst). | Too large for this change. The split (transient detections, a persistent person that collects them) is the right vocabulary. |
| G. People memory with attributes for later queries | ReMEmbR stores "the caption embedding, position, and time vectors into a vector database" and queries by text, position and time (https://arxiv.org/html/2409.13682). 3D Dynamic Scene Graphs keep each human as a node with a pose graph; a detection joins a human only if joint motion is under 3 m per 1 s; torso error 0.61-1.20 m (https://ar5iv.labs.arxiv.org/html/2002.06289). Hibikino-Musashi@Home estimate attributes (clothing, gender) to pick out people in a room (https://arxiv.org/pdf/2310.12650). | Shows the shape: per person, position + time + what was judged. One search needs only an in-memory list, not a database. |

#### How good is position alone here?

- No source measures our exact case (static people, head-camera looks seconds apart). This must be measured.
- Error sources we have: depth noise of the head camera (an Xtion, `/opt/ros/noetic/share/hsrb_description/urdf/head_v1/head.urdf.xacro`). PrimeSense-type depth error grows with the square of distance, to about 4 cm at 5 m (Khoshelham and Oude Elberink 2012, https://www.mdpi.com/1424-8220/12/2/1437). Larger errors come from the keypoint: Neck depth or the mean of joints (people_recognizer_3d.py:330-345). A person cut by the image edge gets a different centre. Robot localisation and TF timing add a few cm.
- Two different people are rarely closer than about 0.5 m. A person who moves between looks breaks a tight gate.
- So a gate of roughly 0.5-0.8 m, growing with time since the person was last seen, is a reasonable start. Tune it from sim ground truth and robot bags (sim-validation skill).
- Overlapping looks help: neighbouring look angles of 8 steps over 180 degrees overlap, so a person is often seen in two looks in a row. That gives the data to measure the error.

#### What this means for HERO

- Recommended: a small in-state memory in FindPeople. Per remembered person: map position, time last seen, latest ED entity (while valid), face label if any, judgement (fits / unchecked / does not fit).
- Match each new detection to memory with a position gate (option A) and a one-to-one assignment (option B, scipy). A matching face label overrides position; a different face label vetoes the match.
- A matched person is not sent to the VLM again (requirement 2). Only new people are judged.
- At the end, choose over the whole memory: confirmed before partly checked, then nearest (requirement 1). This removes the need for the re-look at find_people_in_room.py:280-285, as long as the chosen person's entity is still valid. If it is not, the re-look must match by position and reuse the stored verdict instead of asking again.
- Image re-ID (option E) only if measurements show position fails. No ByteTrack/BoT-SORT: wrong frame and frame rate.
- Where the code goes: decide with the tue-ros-dev rules. A pure helper (match detections to remembered people) is testable without a robot. Check first that nothing in `robot_smach_states/util` already does this (I found nothing).

---

### Time budget

#### What the action server does

- `find` has 120 s (`action_server/action_server/src/action_server/step_limits.py:12-14`); default 120 s (32); a stopped step gets 15 s to end (`STOP_GRACE_PERIOD`, 36). Limits are ROS time (8) and can be overridden by `~step_time_limits` (`action_server/scripts/main.py:27-28`).
- Enforcement: `_run_step` runs the step in a thread, computes `deadline` as a local variable, polls every 0.1 s, and calls `_stop(TIMEOUT)` when it passes (`action_server/action_server/src/action_server/server.py:134-171`, deadline at 159). The outcome is then `timeout`, "whatever the step returned then" (server.py:36).
- Stop path: `TaskManager.request_preempt` (`action_server/action_server/src/action_server/task_manager.py:197-204`) calls the action's `cancel` (`actions/action.py:176-189`). The find action preempts its state machines (`actions/find.py:446-449`). FindPeople sees `preempt_requested()` only at the top of each look (find_people_in_room.py:264).
- If the step does not end within 15 s of the stop, the server stays busy and refuses new tasks (server.py:169-173, 184-192).
- **A running state cannot know its remaining time.** The deadline is local to `_run_step` and is not passed to the task manager or the action. The only signal is the preempt, which comes too late to report "not found".

#### Why the budget overflows today

- Inside the 120 s: navigation to the room, then a 60 s search (not reduced by the navigation time), then the find action may ask the partly checked person (find.py, AskYesNo).
- The 60 s is checked only between looks. A look is head motion + 2 detections + one VLM request per person.
- The VLM job timeout is 30 s on the local server and 60 s on cloud (`hero_bringup/parameters/llm/llm_client.yaml:18, 27`); a cloud job falls back to local (line 6). One slow request can be longer than the 15 s grace period.
- The re-look at the end (find_people_in_room.py:280-285) starts after the 60 s check, so it always adds time.

#### Outside approaches

- Anytime (interruptible) algorithms return "the best result found so far" when stopped; contract algorithms "must declare a time in advance" (https://en.wikipedia.org/wiki/Anytime_algorithm). Zilberstein: they "trade deliberation time for quality of results"; a performance profile maps allotted time to expected quality (AI Magazine 17(3) 1996, https://www.doi.org/10.1609/AIMAG.V17I3.1232).
- Deadlines, not only timeouts: gRPC converts a timeout into a deadline, propagates the remaining time to downstream calls, and asks long-running work to "periodically check" for cancellation; it recommends always setting a deadline (https://grpc.io/docs/guides/deadlines/).
- Applied to a search: give the state a deadline, check it before each costly call (head move, detection, each VLM request), give each VLM request `min(job timeout, time left - reserve)`, and judge the most valuable candidates first (nearest new person first, since the goal is the nearest).

#### What this means for HERO

- Give FindPeople a deadline (absolute ROS time), not only `search_timeout`. The action knows its step started; the server knows the limit. Today neither is passed down; that is a design choice to make (e.g. the server writes the step deadline where the action can read it, or the action computes it from `step_time_limit("find")` at its start).
- Check the deadline inside the look: before each detection and before each VLM request. Keep a reserve for the report, `head.close()` and the find action's follow-up (ask, say).
- Pass `timeout=` to `robot.vlm.describe` from VlmSource (the parameter exists: vlm_part.py:74, attribute_sources.py:126). Bound it by the time left.
- Judge new people nearest first. Then the first confirmed person is also the best one in that look, and a cut-off loses only farther people.
- When time runs out, write the search report with what the memory holds (confirmed, partly checked, or nobody) and return `failed` as "not found". Do not wait for the preempt: a preempted FindPeople writes no report today (find_people_in_room.py:265).
- Keep the 15 s grace period in mind: no single blocking call (VLM, navigation) should be able to run past deadline + 15 s.

---

### Not readable

- REP 155 at https://www.ros.org/reps/rep-0155.html: blocked by a bot check ("Access Denied"). Read from the raw source on GitHub instead (cited above).
- Linder et al. ICRA 2016 PDF: WebFetch could not read it; I extracted the text locally with `pdftotext` and quoted from that.
- arXiv abstract pages for ByteTrack, BoT-SORT, StrongSORT, OC-SORT, OSNet, 3D DSG gave no method details; method details came from the ar5iv HTML versions, OSNet numbers from the torchreid model zoo. The OC-SORT ORU/OCM/OCR details and its benchmark numbers were not on the abstract page and were not fetched.
- The 3D DSG torso errors (0.61-1.20 m) are from that paper's own SMPL pipeline, not from our detector.
- Not run: I did not run the robot, sim or a bag. The face-label behaviour on HERO, the per-look timing (5-10 s per person) and the position error are from code and config reading and from the task description, not measured.

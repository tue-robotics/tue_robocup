# HERO general-purpose service robot

The language of HERO doing what a person asks: the commands it hears, the plans it makes, what it knows about the arena and what it perceives. Shared by GPSR, the task planner, the action server and the world model.

## Commands and plans

**Command**:
What a person asks HERO to do, in their own words, spoken or typed.
_Avoid_: instruction, order, sentence

**Plan**:
The ordered steps HERO makes from one command.
_Avoid_: recipe, task, semantics

**Step**:
One action of a plan with its roles (object, person, source, destination, sentence).
_Avoid_: task, subtask

**Parser**:
What turns a command into a plan: the language model (the task planner), or the NER model as its fallback. Every parser writes the same plan.
_Avoid_: planner (when the NER model is meant too), interpreter

**Action**:
What one step does, from the fixed set HERO offers the planner.
Example: find, pick-up, place, hand-over, say, guide.
_Avoid_: skill (when a plain action is meant), command, behaviour

**Skill**:
An action that runs a whole tested routine of an existing challenge inside it.
Example: "open the dishwasher" from Clean the Table, "pour cereal" from Serve Breakfast.
_Avoid_: macro, state machine (when the planner's view is meant)

**Sub-goal**:
One part of a long task that the planner plans and checks on its own, stated as the situation to reach.
Example: for loading the dishwasher, "the dishwasher is open", then "all cups are in the rack".
_Avoid_: subtask, phase, milestone

**Description**:
What a step says about the object or person it needs, without naming one entity. HERO picks the entity that fits when it sees what is there.
Example: "grab a fruit from the dinner table" has the description {category: fruit}; "guide the waving person in the kitchen" has {gesture: waving} in the kitchen.
_Avoid_: descriptor, filter, query

**Attribute**:
One property in a description, with a value from a fixed list taken from the rulebook. Whether a person or object has it is judged by the attribute's source.
Example: category = fruit, gesture = waving, pose = sitting, clothing colour = red, garment = jacket.
_Avoid_: descriptor, property, tag

**Question**:
What HERO asks a person about what they want, so that it can plan the command; the answer changes the plan.
Example: "Which table?", "What would you like to eat?"
_Avoid_: help request, clarification (in what HERO says)

**HMI**:
The channels through which a person and HERO exchange words and signs: speech recognition, speech, the head display, the web interface. It carries a command to the parser and HERO's questions and reports back; it does not plan.
_Avoid_: HMI for the planner, the action server or the whole general-purpose robot (say "task planning" or "from language to action")

**Help request**:
A step in which HERO asks a person to do something in the world that HERO cannot do itself, and waits until they say it is done.
Example: "Could you open the dishwasher for me?"
_Avoid_: question, ask (alone)

## Running a plan

**Outcome**:
What came of one step: whether it succeeded, the reason when it did not, and what HERO found or holds afterwards.
Example: pick-up of {category: fruit} failed, reason grasp failed, found apple-3 on the dinner table, holds nothing.
_Avoid_: result, status

**Reason**:
Why a step did not succeed, from a fixed list: not found, perception failed (it could not look: a perception module reported its own failure), unreachable, grasp failed, place failed, gripper full, person lost, no answer, not possible, timeout, cancelled, crashed.
_Avoid_: error, error code, failure mode

**Replan**:
Plan the rest of a command again after a step failed, from the outcomes so far and what HERO holds.
_Avoid_: retry (running the same step again), recovery

**Assessment**:
The planner's one sentence on what went wrong and what it tries now, written before it plans the rest of a command again.
Example: "The apple was not on the kitchen cabinet; apples are also kept in the closet."
_Avoid_: reasoning, explanation, thought

**Memory**:
What HERO keeps of the last few commands of a session (the command, its reply, the outcomes, what it held at the end), so that a new command can refer to them.
Example: after "bring me an apple from the dinner table" failed, "a banana then?" means a banana from the dinner table.
_Avoid_: history, context

**Anchor**:
The short name HERO gives an object it has handled, so that a later plan or command can refer to that very object.
Example: the apple HERO took from the dinner table and placed on the closet is apple-1; "put it back" then refers to apple-1.
_Avoid_: handle, alias, nickname, id (the world model's id is not an anchor)

**Fact**:
One statement about the world that HERO can check: what an arm holds, where HERO is, whether an entity that fits a description exists, whether a piece of furniture is open.
Example: holding(left arm, apple-3); at(dinner_table); open(fridge), checked by asking the VLM "is the fridge open?".
_Avoid_: condition, state, predicate (outside planner code)

**Effect**:
The facts that must hold after an action succeeded. HERO checks them to judge the step, whatever the skill itself says.
Example: pick-up of the apple has the effect "holding the apple"; say has none.
_Avoid_: postcondition, expected result

## Arena knowledge

**Object list**:
The objects, categories, furniture, rooms and person names of an arena, as announced on the setup days. It is the truth for every name HERO uses.
_Avoid_: vocabulary, knowledge, ontology

**Object**:
A kind of thing in the object list that HERO can handle, with one name and one category ("coke", a drink).
_Avoid_: item, class

**Category**:
A group of objects in the object list ("drink", "fruit").
_Avoid_: class, kind

**Furniture**:
A fixed thing in a room on or in which objects are found or placed ("dinner_table").
_Avoid_: placement location, location (when furniture is meant)

**Alias**:
Another word for an object, a category or a piece of furniture, such as a detector's word for it ("dining table" for dinner_table).
_Avoid_: synonym

## Perception

**VLM**:
The job of answering a question about an image in words: what a person wears, whether a door is open. One of perception's sources, never the only judge of a step.
_Avoid_: LLM (that is the planning job, even when one model does both), "the model"

**Model server**:
The process on the robot that runs a model and answers the planner and perception.
_Avoid_: "the LLM" (for the process), backend (the client's adapter to a server or service)

**Describe**:
Asking the VLM for the attributes of one person or object in an image. Each attribute gets a value from its fixed list; other, with a few words saying what it is, when the image shows a value the list does not have; or unknown when the image does not show it.
Example: a picture of a seated person waving -> garment = sweater, clothing colour = blue, pose = sitting, gesture = waving; a picture of pliers -> type = other ("red pliers").
_Avoid_: caption, recognise

**Check**:
Asking the VLM one closed question about an image: a question answered yes or no. The answer is yes, no or unknown (the image does not show it), with what it saw.
Example: "is the cabinet open?" -> no ("both doors are shut").
_Avoid_: statement, verify; "question" alone (a Question is what HERO asks a person)

**Attribute source**:
Who judges whether a seen person or object has an attribute value of a description: the people pipeline or the VLM, one per attribute, named by each robot. A source that cannot tell leaves the attribute unchecked: the person still fits, but after anyone of whom everything was told, and the robot says what it could not check.
Example: HERO judges the garment with the VLM; with only the people pipeline the garment is unchecked.
_Avoid_: backend, checker

**Detector**:
The model that finds things in a camera image and names each with a detector label.
_Avoid_: classifier, YOLO (when the role is meant, not the model)

**Detector label**:
The detector's own word for what it found ("bottle", "dining table").
_Avoid_: class, class name, type

**Label map**:
What each detector label means in the object list: an object, a category, drop, or nothing. It depends on the object list only, never on the detector.
_Avoid_: label mapping, translation table

**Drop**:
What a detector label means when the thing is not to be kept: a person or furniture.
_Avoid_: ignore, filter

**Undetectable object**:
An object that no detector label names; HERO can at most find it through its category.

**Entity**:
One thing in HERO's world model: an object, a piece of furniture, a room or a person.
_Avoid_: instance, segment, cluster

**Entity type**:
The object or category an entity is known as; empty when the detector could not tell.
_Avoid_: label, class, etype

**Vote**:
The choice of an entity's type over all its detections, so that one wrong detection does not change it.

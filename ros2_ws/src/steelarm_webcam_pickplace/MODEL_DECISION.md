# Model decision

## Selected general-purpose VLA: Project-IRA Pi0.5 V7 Full V2

This is the best fit for the later, multi-task version of this SO-101 project. Project-IRA identifies checkpoint `008000` of `Project-IRA/TPSoSe2026_Pi05_LeRobot_SO101_Finetuning_V7_Full_V2` as its strongest model, trained across desk cleanup, Lego sorting, dice throwing and fetch. That makes it a stronger general policy choice than the Project-IRA SmolVLA checkpoints, which their model card rates lower.

## Why it is not enabled in the webcam node

The released policy expects two image observations (`desk_view` and `wrist_left`) and the six SO-101 joint positions. This repository currently has only a laptop USB webcam and does not contain the `arm_pointer`/hardware driver named in its root README. Sending an unadapted VLA action vector to the physical arm would therefore be unsafe and technically invalid.

The implemented `webcam_pickplace` node deliberately uses the model already available in this project (YOLO) for the immediate task: detect, click-select, and publish a paced Cartesian pick/place plan. Once this loop is validated, use its camera/action records to make a LeRobot dataset. A one-webcam version should initially be fine-tuned with SmolVLA, which supports OpenCV camera input; Pi0.5 becomes the preferred broad-task policy after adding the wrist view and joint-state driver.

## Model and data licensing

Project-IRA lists its checkpoints and datasets as CC BY-SA 4.0. Do not copy the weights or training data into this MIT repository without preserving attribution and meeting the share-alike terms.

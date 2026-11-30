# Webcam YOLO pick-and-place

This package is the non-Quest path: the USB webcam remains connected to the laptop, detects objects with the existing Ultralytics YOLO model, and the operator selects a detected object by clicking it. A second click on an empty region sets the drop location. Press `G` to publish a pick-and-place sequence.

When ROS runs inside WSL, attach the physical USB webcam to WSL with `usbipd-win` first. It will appear as `/dev/videoN`; use that number as `camera_index`. The node selects the V4L2 backend under Linux/WSL and DirectShow under native Windows.

It does not claim to estimate depth from one RGB camera. The object and drop XY values are calculated from the explicitly configured tabletop-plane scale and origin; `table_z_m` is a measured fixed height. That keeps the provisional vision setup honest and makes it easy to replace later with proper calibration or depth sensing.

## Install and start

Run in the ROS 2 Python environment that has both `ultralytics` and OpenCV installed:

```bash
cd ~/CSP-300-steel-arm/ros2_ws
colcon build --packages-select steelarm_webcam_pickplace
source install/setup.bash
ros2 launch steelarm_webcam_pickplace webcam_pickplace.launch.py
```

Edit `config/webcam_pickplace.yaml` first: select the webcam index, YOLO weights and the preliminary tabletop pixel-to-metre mapping. Keep `dry_run: true` until the arm-side adapter has been tested.

## ROS arm adapter contract

This repository has no `arm_pointer` package or SO-101 hardware driver. The node therefore publishes standard, hardware-neutral messages:

- `geometry_msgs/PoseStamped` on `/arm_pick_place/target_pose`, expressed in `base_link`.
- `std_msgs/Bool` on `/arm_pick_place/gripper_close` (`true` closes the gripper).
- JSON progress messages on `/arm_pick_place/command` for debugging.

Connect these to the existing arm controller (or a small adapter) before setting `dry_run:=false`. The sequence is open → above pick → pick → close → lift → above drop → drop → open → retreat. It deliberately publishes one step at a time with a configurable delay, rather than sending a burst of unsupervised motor commands.

## VLA choice for the next stage

The recommended general-purpose policy is **Project-IRA Pi0.5 V7 Full V2**, rather than SmolVLA or GraspMolmo. Project-IRA reports it as the strongest of its released SO-101 policies across desk cleanup, Lego sorting, dice and fetch, whereas its SmolVLA models are rated lower. GraspMolmo is useful for selecting a task-appropriate grasp, but it is not an end-to-end SO-101 pick-and-place controller.

Do not run that checkpoint directly in this setup yet: it was trained with two camera streams plus the arm's six-dimensional joint state, while this installation currently has one laptop webcam and no in-repository arm driver. Its checkpoint/data are CC BY-SA 4.0, so also review that share-alike obligation before distributing a derivative. This package is the safe first stage: record the same webcam frames and arm actions during the manually validated runs, then either fine-tune SmolVLA for the single-camera setup or adapt Pi0.5 after adding a wrist camera and the arm-state interface.
# Webcam YOLO pick/place with SO-101 adapter

The launch file starts two nodes:

- `webcam_pickplace`: webcam window, YOLO selection, and the high-level
  `above → down → close → lift → move → release` sequence.
- `pickplace_arm_adapter`: converts each pose to pan plus 3-joint planar IK
  and sends safe raw goals to the Feetech bus.

Both default to dry-run. Build and source first:

```bash
cd /mnt/c/Users/ASUS/Desktop/github\ repos/CSP-300-steel-arm/ros2_ws
colcon build --packages-select steelarm_webcam_pickplace
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

First run the webcam sequence with the arm adapter still dry. Click a YOLO
detection, optionally click an empty-table drop point, then press `G`. The
adapter terminal must accept every pose and show no `outside safe raw limits`
message.

```bash
ros2 launch steelarm_webcam_pickplace webcam_pickplace.launch.py \
  webcam_dry_run:=false adapter_dry_run:=true
```

Only after that succeeds and the arm is clear, change **both** to `false` for
a slow physical test. Keep a hand on the power switch. The current monocular
camera mapping assumes a flat table; tune `pixel_origin`,
`metres_per_pixel`, `base_origin_xy_m`, and `table_z_m` before attempting a
real pickup.

```bash
ros2 launch steelarm_webcam_pickplace webcam_pickplace.launch.py \
  webcam_dry_run:=false adapter_dry_run:=false
```

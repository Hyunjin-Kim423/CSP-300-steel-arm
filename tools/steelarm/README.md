# tools/steelarm: launcher, dashboard and arm tools

Start everything with **`CSP-SteelArm/start_steelarm.bat`** (double-click). First-time setup: [`README_allSetup.md`](../../README_allSetup.md).

## What runs

```
start_steelarm.bat (Windows)
  ├─ preflight.ps1 (same window): WSL, arm USB (registers it with usbipd if needed), headset (adb)
  └─ one Windows Terminal tab: tools/steelarm/steelarm.sh (WSL)
       └─ ros_env.sh (sources ROS)  →  dashboard.py
            ├─ endpoint      ros_tcp_endpoint            (Quest app <-> ROS, port 10000)
            ├─ yolo          yolo_bringup yolo.launch.py (segmentation for the app)
            ├─ head_target   steelarm_calibration head_target.launch.py alignment:=tag_once  (AprilTag LOCK)
            ├─ object_target object_target.py            (modes 2/4: selected object -> /object_target_point)
            └─ arm           arm_pointer pointer_node    (after [Y], or at once in dry-run modes)
       background: usbipd attach (arm USB), adb reverse + keep the headset awake,
                   first-run arm calibration (record_ranges.py --from-limits, read-only)
                   motor ping while the arm program is off (motor_check.py, read-only)
       at start:   offers to stop programs left over by an earlier session (window closed); closing the
                   window now also stops everything properly (arm first)
       publishes:  /steelarm/status  (std_msgs/String, JSON, 2 Hz) -> the app's Debug HUD
```

Every program logs to `local/logs/session_<date>/<name>.log`. When one fails, its row shows `file : line`.

## Files

| File | What |
|---|---|
| `dashboard.py` | Launcher + status table + status topic for the app |
| `steelarm.sh`, `ros_env.sh` | WSL entry point; ROS environment shared by all tools |
| `object_target.py` | Selected object (app) -> robot frame -> `/object_target_point` |
| `record_ranges.py` | Arm calibration from the motors, read-only (`--from-limits`; the dashboard runs it on first use) |
| `manual_arm.py` | Modes 5 / 6: the app's arm node, instead of arm_pointer: object menu actions (motions, point) and the manual panel |
| `grab/` | DY's camera grab (find / pick up a bottle). Dashboard modes 7 / 8 run `grab/grab_listener.py` (see `grab/README.md`) |
| `motions/` | Motions the object menu plays (`<action id>.json`, key poses in raw values); `record_motion.py <id>` saves here |
| `motor_check.py` | Do the motors answer? Read-only ping of IDs 1..6 (the dashboard's Motors row, while the arm program is off) |
| `record_pose.py` | Records a ready pose by hand, read-only (`--shared` writes the team file) |
| `pose_snapshot.py` | Read-only: raw values + model part directions at each Enter, to check joint zero values against side photos |
| `capture_frames.py/.sh` | Camera check for the AprilTag: saves frames, tests them for the tag |
| `setup_wsl.sh` | Installs/builds everything in WSL |
| `build_repo.sh` | Builds this repo's ROS packages in the style ros2_ws already uses (the launcher runs it when sources changed) |
| `preflight.ps1` | Windows checks before the dashboard (run by `start_steelarm.bat`; `nocheck` skips it) |

## Arm settings

The dashboard starts `arm_pointer` with these files, in this order (**a later file wins**; each holds only what it changes):

| # | File | Committed | Used in |
|---|---|---|---|
| 1 | `ros2_ws/src/arm_pointer/config/params.yaml` | yes | every mode (the head modes use only this) |
| 2 | `ros2_ws/src/arm_pointer/config/params_object.yaml` | yes | object modes: desk-side ready pose, `target_side: 1` |
| 3 | `local/arm_object.yaml` | no | object modes, this PC only (`record_pose.py` without `--shared`) |
| 4 | `local/arm_local.yaml` | no | every mode, this PC only: try a value here first |
| - | command line (dashboard) | - | `port`, `dry_run`, `vertical_ik`, `calibration_file`, topic remap |

The source files are read directly, so editing them needs no rebuild. The arm calibration
(`local/calibration/my_follower_arm.json`) is per PC and is read from the motors on first use.

## Building

`steelarm.sh` runs `build_repo.sh --if-changed` before the dashboard: it rebuilds `steelarm_calibration` and
`arm_pointer` only when a source file changed, **in the style ros2_ws already uses** (with or without
`--symlink-install`), so it does not clash with your own `colcon build`. Guidelines:

- Build however you like; the launcher follows your style. Do not mix styles yourself: if you switch,
  delete `ros2_ws/build` and `ros2_ws/install` first (they are generated, nothing is lost).
- If the automatic build fails (for example your change is half done), the dashboard still starts with the
  previous build and says so. `local/logs/colcon_build.log` has the error.
- Do not run your own endpoint / LOCK / arm nodes in other terminals while the dashboard runs: they would start twice.

## Adding things

**A status row** (also shown in the app HUD automatically): add a tuple in `Dashboard.rows()`:
`R.append(("My part", "OK" | "FAIL" | "TODO" | "WAIT" | "--", "short note"))`. The HUD shows whatever the rows say.

**A ROS program started with the rest:** in `Dashboard.start_programs()`:
`self.add("my_node", ["ros2", "run", "my_pkg", "my_node"], parse=self.parse_my_node)`.
It gets its own log and an automatic FAIL row with the error line if you add `R.append(self.proc_row("My node", "my_node", "running"))`.
`parse` receives every new log line, for progress text.

**A mode:** add an entry to `MODES` (key, target kind, dry run, title). Today the target kind decides
which programs start (`start_programs`), the arm options (`arm_cmd`) and the target row (`target_state`).
A planned "free mode" (the app's object menu chooses an action: point, grab, wave, ...) will replace this
`if kind == ...` logic with one action dispatcher; the current modes stay as debug modes.

**Something the app should show:** put it in a row (above), or add a field to the JSON in `Dashboard.send_status()`
and read it in `CSP-SteelArm/Assets/Scripts/Settings/DebugHud.cs` (class `Status`).

## Rules we learned the hard way

- Never run `lerobot-calibrate` on the shared arm: it rewrites the motors' offsets and the hand-measured values in
  `arm_pointer/config/params.yaml` stop matching. Use `record_ranges.py --from-limits` (read-only).
- Keep cables away from the AprilTag's white border: a partly covered tag is not detected at all.
- If the app restarts or the headset recenters after LOCK, the lock is wrong: quit and start again.


## Adding a motion to the object menu

1. Record it: `python3 tools/steelarm/record_motion.py <id>` (pose by hand, Enter per key pose) -> `tools/steelarm/motions/<id>.json`.
   Try it alone first: `python3 tools/steelarm/play_motion.py <id> --slow` (dashboard off).
2. Add it to the app: `CSP-SteelArm/Assets/Resources/robot_actions.json`:
   `"actions"` gets `{ "id": "<id>", "label": "<menu text>", "kind": "motion" }`, and `"common"` (every object)
   or an object's `"actions"` gets `"<id>"`. This file is inside the app: rebuild it.
   (Re-recording a motion that is already in the menu needs no rebuild.)
3. Dashboard mode 5: select an object, pick the action. The arm turns toward the object (shoulder_pan),
   plays the key poses, and goes back to where it was.
   The turn moves every pose's pan by (object pan - first pose's pan). If the motion was recorded facing another
   way, set `"facing_pan_raw"` in its file (the pan at which it faces forward), or `"turn": false`.

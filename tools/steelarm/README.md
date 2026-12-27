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
| `../dev/manual_control/` | Archived manual-panel experiment; not loaded by the production launcher |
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
| 1 | `ros2_ws/src/arm_pointer/config/params.yaml` | yes | every runtime mode |
| 2 | `ros2_ws/src/arm_pointer/config/params_object.yaml` | yes | object modes: desk-side ready pose, `target_side: 1` |
| 3 | `local/arm_object.yaml` | no | object modes, this PC only (`record_pose.py` without `--shared`) |
| 4 | `local/arm_local.yaml` | no | every mode, this PC only: try a value here first |
| - | command line (dashboard) | - | `port`, `dry_run`, `vertical_ik`, `calibration_file`, topic remap |

The source files are read directly, so editing them needs no rebuild. The arm calibration
(`local/calibration/my_follower_arm.json`) is per PC and is read from the motors on first use.

## Quest over Wi-Fi

The existing Quest app can use the same `127.0.0.1:10000` connection over wireless ADB;
it does not need a Unity rebuild. The Quest and Windows PC must be on the same trusted network.
The robot arm still needs its own USB connection.

With the Quest connected by USB and USB debugging authorized, run in Windows PowerShell:

```powershell
adb devices -l
adb -s <USB_SERIAL> shell ip -4 addr show wlan0
adb -s <USB_SERIAL> tcpip 5555
adb connect <QUEST_WIFI_IP>:5555
adb devices -l
adb -s <QUEST_WIFI_IP>:5555 reverse tcp:10000 tcp:10000
```

Replace `<USB_SERIAL>` with the serial shown by `adb devices -l` and `<QUEST_WIFI_IP>`
with the `inet` address for Quest's `wlan0`, without the `/...` suffix. If prompted,
put on the headset and authorize USB debugging. Confirm that the Wi-Fi address is listed
as `device`, not `unauthorized`, before disconnecting the Quest USB cable.

Start `CSP-SteelArm/start_steelarm.bat` as usual and choose DRY RUN first. Check that
`Headset (adb)` shows the Wi-Fi address and `App stream` shows a nonzero camera rate.
A running stream does not itself prove YOLO detection or robot motion. The dashboard
sets up `adb reverse` while connected.

To reconnect after a dropped connection, run `adb connect <QUEST_WIFI_IP>:5555` and
check `adb devices -l` again. The IP can change, and a Quest restart can disable TCP ADB;
if reconnecting fails, use USB and repeat the setup. Legacy TCP ADB opens a debugging port
on the local network; use it only on a trusted network. To return to USB-only debugging,
connect USB and run `adb -s <USB_SERIAL> usb`, then `adb disconnect <QUEST_WIFI_IP>:5555`.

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

**A mode:** add an entry to `MODES` (key, target kind, dry run, title). The production launcher intentionally
keeps only object pointing and its dry-run counterpart; add an experimental mode only when it directly supports
the pick workflow.

**Something the app should show:** put it in a row (above), or add a field to the JSON in `Dashboard.send_status()`
and read it in `CSP-SteelArm/Assets/Scripts/Settings/DebugHud.cs` (class `Status`).

## Rules we learned the hard way

- Never run `lerobot-calibrate` on the shared arm: it rewrites the motors' offsets and the hand-measured values in
  `arm_pointer/config/params.yaml` stop matching. Use `record_ranges.py --from-limits` (read-only).
- Keep cables away from the AprilTag's white border: a partly covered tag is not detected at all.
- If the app restarts or the headset recenters after LOCK, the lock is wrong: quit and start again.



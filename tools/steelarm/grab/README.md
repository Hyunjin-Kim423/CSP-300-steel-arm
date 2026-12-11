# grab: find a bottle and pick it up, using the camera on the arm

Two commands (arm folded, torque off):
1. `python3 find_bottle.py`: YOLO finds the bottle, gives its direction and distance (`found.json`).
2. `python3 grab_cap.py found`: goes there, closes and lifts, then puts it back.

From the headset: `bash run.sh` (or `run.sh near`, `run.sh dry`). The app's Grab on a bottle runs the two
commands. Only one bottle on the desk: the headset position is not used yet. (Only simulated, 2026-12-04.)
The old cap color way is still `grab_cap.py` without `found`.

| File | What |
|---|---|
| `start_grab.bat` | double click: attaches USB, sets the headset port, runs `run.sh` (default dry) |
| `run.sh` | starts the endpoint, YOLO and the listener |
| `grab_listener.py` | waits for Grab on a bottle, runs `find_bottle.py` then `grab_cap.py found` |
| `grab_cap.py` | camera aim + straight approach + pick. Options are at the top of the file |
| `cap_find.py` | finds the cap in a picture |
| `teach_pose.py` | teach the two poses by hand (no torque) |
| `taught_bottle_*.json`, `cap_distance.json` | numbers for OUR arm and camera. Teach again if the camera moves |
| `check_motors.py` | motor settings = calibration file? Read only. Run before torque-on |
| `yolo_view.py` | what YOLO sees in the arm camera. Does not open the arm port |
| `target_check.py`, `target_logic.py` | where the selected object is for the arm. Prints only |
| `test_target_logic.py` | `python3 -m pytest test_target_logic.py` |
| `find_bottle.py` | goes to the observe pose (`taught_observe.json`), turns the pan, finds a bottle with YOLO. **Moves the arm** |
| `bottle_distance.json` | distance formula for ONE bottle. `find_bottle.py` then `grab_cap.py found` picks it up (`short=4`: only go near) |

## Needs
- webcam and arm both attached to WSL (`usbipd attach`), user in the `video` group
- arm at the folded rest pose, torque off
- no other program using the arm (pointer_node, manual_arm, dashboard)

## Setup after the camera or the arm changed
1. `python3 teach_pose.py bottle_grab`, then `python3 teach_pose.py bottle_back`
2. `python3 grab_cap.py measure`
3. `python3 grab_cap.py empty` without the bottle, to check the height (`high=`)

## Limits
find + found (worked on the arm 2026-12-04): ONE bottle (the distance formula is for its width), 11 to 14 inch
from the base, the cap height is the taught one. The bottle is put back on the table, not handed to the user yet.
cap camera way: about 7 cm nearer to 3.5 cm farther than the taught place, about 26 deg left or right.
`grab_cap.py step` is only simulated.

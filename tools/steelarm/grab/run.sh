#!/usr/bin/env bash
# Start the ROS endpoint and YOLO for the headset, then wait for Grab. THIS CAN MOVE THE ARM.
#   bash run.sh near     find, go 4 cm before the bottle, no closing
#   bash run.sh          find and pick up
#   bash run.sh dry      print only, the arm is never touched
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source ~/dev_ws/install/setup.bash
# in WSL mirrored networking the programs do not find each other without this
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA PYTHONUNBUFFERED=1

LOGS=/tmp/steelarm_grab
mkdir -p $LOGS
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=0.0.0.0 > $LOGS/endpoint.log 2>&1 &
# the model file path is relative, so YOLO starts in the Unity folder
(cd "$REPO/CSP-SteelArm" && exec ros2 launch yolo_bringup yolo.launch.py model:=yolov8n-seg.pt retina_masks:=True \
    input_image_topic:=/quest/camera/image_raw threshold:=0.3 use_debug:=False > $LOGS/yolo.log 2>&1) &
# stop both when this script ends
trap 'kill $(jobs -p) 2>/dev/null' EXIT
echo "endpoint and YOLO started. logs: $LOGS"
python3 "$HERE/grab_listener.py" "$@"

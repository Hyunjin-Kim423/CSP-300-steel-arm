#!/usr/bin/env bash
# SteelArm launcher (WSL side). Usually started by CSP-SteelArm/start_steelarm.bat.
# Direct use, from the repo folder:  bash tools/steelarm/steelarm.sh [1-4]   (no number = choose on screen)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if source "$HERE/ros_env.sh"; then
    # Rebuild this repo's ROS packages if their source changed (after a pull or a fix), in the style ros2_ws uses.
    if bash "$HERE/build_repo.sh" --if-changed; then
        source "$REPO/ros2_ws/install/setup.bash"
    else
        echo "    Starting with the previous build. Your latest change is NOT in this run."
        sleep 4
    fi
    python3 "$HERE/dashboard.py" "$@"
fi
echo; read -r -p "Press Enter to close this window." _

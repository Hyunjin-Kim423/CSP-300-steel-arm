#!/usr/bin/env bash
# Builds this repo's ROS packages (steelarm_calibration, arm_pointer) in ros2_ws.
# It keeps the build style that ros2_ws already uses (symlink or copy), so it never fights a teammate's own
# `colcon build`. A fresh ros2_ws gets --symlink-install (Python edits count without rebuilding).
#   bash tools/steelarm/build_repo.sh               build now
#   bash tools/steelarm/build_repo.sh --if-changed  build only if a source file is newer than the last build
# Needs ROS sourced first (tools/steelarm/ros_env.sh, or setup_wsl.sh does it).
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
WS="$REPO/ros2_ws"
PKGS="steelarm_calibration arm_pointer"
STAMP="$WS/install/.steelarm_build_stamp"
mkdir -p "$REPO/local/logs"
BUILD_LOG="$REPO/local/logs/colcon_build.log"

if [ "$1" = "--if-changed" ] && [ -f "$STAMP" ] && \
   [ -z "$(find "$WS/src" -newer "$STAMP" -type f \( -name '*.py' -o -name '*.yaml' -o -name '*.xml' -o -name 'setup.cfg' \) -print -quit)" ]; then
    exit 0
fi

# Which style is ros2_ws built with now? symlink builds leave symbolic links in build/ or install/.
if [ ! -d "$WS/install/arm_pointer" ]; then
    STYLE="--symlink-install"; WHY="new build"
elif [ -n "$(find "$WS/build/arm_pointer" "$WS/install/arm_pointer" -type l -print -quit 2>/dev/null)" ]; then
    STYLE="--symlink-install"; WHY="ros2_ws is built with --symlink-install"
else
    STYLE=""; WHY="ros2_ws is built without --symlink-install"
fi
echo "Building $PKGS ($WHY) ..."
if (cd "$WS" && colcon build $STYLE --packages-select $PKGS) > "$BUILD_LOG" 2>&1; then
    touch "$STAMP"
    echo "  done (log: local/logs/colcon_build.log)"
else
    echo "!!! build failed: see local/logs/colcon_build.log"
    exit 1
fi

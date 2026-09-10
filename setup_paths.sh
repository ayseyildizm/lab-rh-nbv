#!/bin/bash
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Find the path currently baked into the world files.
CURRENT=$(grep -rhoE "file://[^<\"]*/src/simulation_environment/meshes" \
            "$REPO/ros2_ws" 2>/dev/null | head -1 \
          | sed 's|file://||; s|/src/simulation_environment/meshes||')

if [ -z "$CURRENT" ]; then
    echo "[setup_paths] no mesh paths found - nothing to do"
    exit 0
fi

if [ "$CURRENT" = "$REPO" ]; then
    echo "[setup_paths] paths already point at $REPO"
    exit 0
fi

FILES=$(grep -rl "$CURRENT" "$REPO" --exclude-dir=.git \
        --exclude="$(basename "${BASH_SOURCE[0]}")" 2>/dev/null || true)

if [ -z "$FILES" ]; then
    echo "[setup_paths] nothing to rewrite"
    exit 0
fi

echo "$FILES" | xargs sed -i "s|$CURRENT|$REPO|g"
echo "[setup_paths] $CURRENT"
echo "[setup_paths]   -> $REPO"
echo "[setup_paths] rewrote $(echo "$FILES" | wc -l) files"
echo
echo "Now copy the robot packages into your ROS 2 workspace and build:"
echo "  mkdir -p ~/ros2_ws/src && cp -r $REPO/ros2_ws/* ~/ros2_ws/src/"
echo "  cd ~/ros2_ws && colcon build"
